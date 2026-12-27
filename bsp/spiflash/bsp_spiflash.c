/* LAN9252 SPI PDI transport. SPI3 is configured in MX_SPI3_Init(). */
#include "bsp_spiflash.h"
#include "bsp_GeneralTIM.h"
#include <stdio.h>
#include <string.h>

#define PRAM_READ_FIFO_REG      0x0000U
#define PRAM_WRITE_FIFO_REG     0x0020U
#define PRAM_READ_ADDR_LEN_REG  0x0308U
#define PRAM_READ_CMD_REG       0x030CU
#define PRAM_WRITE_ADDR_LEN_REG 0x0310U
#define PRAM_WRITE_CMD_REG      0x0314U
#define PRAM_BUSY               (1UL << 31)
#define PRAM_ABORT              (1UL << 30)
#define PRAM_AVAILABLE          1U
#define PRAM_AVAILABLE_COUNT    (0x1FU << 8)
#define ESC_POLL_TIMEOUT_TICKS  (BSP_ECAT_TIMER_TICKS_PER_MS / 5U) /* 200 us */
/* Each FIFO offers eight consecutive dword aliases for SPI burst access. */
#define PRAM_BURST_BYTES        32U

extern SPI_HandleTypeDef hspi3;

typedef enum
{
    SPI_FAULT_NONE = 0,
    SPI_FAULT_DMA_RX, SPI_FAULT_DMA_TX, SPI_FAULT_OVR, SPI_FAULT_MODF,
    SPI_FAULT_FRAME_TIMEOUT, SPI_FAULT_CSR_TIMEOUT, SPI_FAULT_PRAM_TIMEOUT,
    SPI_FAULT_PRAM_RANGE, SPI_FAULT_PRAM_EMPTY, SPI_FAULT_CSR_SIZE
} SpiFaultReason;

typedef struct
{
    uint32_t timeMs;      /* HAL uptime at detection, wraps after ~49.7 days */
    uint32_t timerTicks;  /* TIM2, 0.5 us per tick */
    SpiFaultReason reason;
    uint32_t address;     /* SPI register, or invalid ESC address */
    uint32_t operation;   /* 1 write, 2 read, 0 command/argument check */
    uint32_t spiSR;
    uint32_t dmaISR;
    uint32_t detail;      /* frame length, command value or invalid size */
} SpiFaultRecord;

#define SPI_RESET_ZERO_FRAMES  10U
#define SPI_RESET_MAX_GAP_MS    2U

volatile struct
{
    uint32_t spiOperation;
    uint32_t spiWrites;
    uint32_t spiReads;
    uint32_t spiErrors;
    uint32_t lastError;
    uint32_t pramStage;
    uint32_t pramAddress;
    uint32_t pramLength;
    uint32_t pramCommand;
    uint32_t pramPolls;
    uint32_t pramReadsDone;
    uint32_t faultActive;
    SpiFaultRecord firstFault; /* first since boot */
    SpiFaultRecord lastFault;
    uint32_t resetCount;
    uint32_t lastResetMs;
    uint32_t zeroFrames;
    uint32_t lastOutputMs;
    uint32_t resetEdge;
} escReadTrace;

void BSP_EcatSpiInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    SET_BIT(hspi3.Instance->CR2, SPI_CR2_FRXTH);

    /* DMA2 channels 1/2 use DMAMUX1 channels 8/9. USART DMA uses DMA1. */
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    DMA2_Channel1->CCR = DMA_CCR_MINC | DMA_PRIORITY_HIGH;
    DMA2_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_PRIORITY_MEDIUM;
    DMA2_Channel1->CPAR = (uintptr_t)&hspi3.Instance->DR;
    DMA2_Channel2->CPAR = (uintptr_t)&hspi3.Instance->DR;
    DMAMUX1_Channel8->CCR = DMA_REQUEST_SPI3_RX;
    DMAMUX1_Channel9->CCR = DMA_REQUEST_SPI3_TX;
    DMA2->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
}

uint8_t BSP_EcatSpiHasFault(void)
{
    return escReadTrace.faultActive != 0U;
}

uint32_t BSP_EcatSpiErrorCount(void)
{
    return escReadTrace.spiErrors;
}

static uint8_t SpiDeadlineExpired(uint32_t start)
{
    return (uint32_t)(BSP_EcatTimerNow() - start) >= ESC_POLL_TIMEOUT_TICKS;
}

/* Only freshly mapped, disabled RxPDOs qualify a manual reset. */
void BSP_EcatSpiObserveOutput(uint8_t valid, uint16_t control)
{
    uint32_t now;
    if (!escReadTrace.faultActive)
        return;
    now = HAL_GetTick();
    if (!valid || (now - escReadTrace.lastOutputMs) > SPI_RESET_MAX_GAP_MS)
        escReadTrace.zeroFrames = 0U;
    escReadTrace.lastOutputMs = now;
    escReadTrace.resetEdge = valid && control == 0x0080U &&
                             escReadTrace.zeroFrames >= SPI_RESET_ZERO_FRAMES;
    if (!valid || control != 0U)
        escReadTrace.zeroFrames = 0U;
    else if (escReadTrace.zeroFrames < SPI_RESET_ZERO_FRAMES)
        escReadTrace.zeroFrames++;
}

/* Called from the fault state only. Never erase diagnostic history. */
uint8_t BSP_EcatSpiTryReset(void)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t accepted;
    __disable_irq();
    accepted = escReadTrace.faultActive && escReadTrace.resetEdge &&
               (HAL_GetTick() - escReadTrace.lastOutputMs) <= SPI_RESET_MAX_GAP_MS;
    escReadTrace.resetEdge = 0U;
    if (accepted)
    {
        escReadTrace.lastResetMs = HAL_GetTick();
        escReadTrace.resetCount++;
        escReadTrace.faultActive = 0U;
    }
    __set_PRIMASK(mask);
    return accepted;
}

static uint8_t SpiFault(SpiFaultReason reason, uint32_t error, uint16_t address,
                        uint32_t detail, uint32_t sr, uint32_t dma)
{
    SpiFaultRecord event;
    event.timeMs = HAL_GetTick();
    event.timerTicks = BSP_EcatTimerNow();
    event.reason = reason;
    event.address = address;
    event.operation = escReadTrace.spiOperation;
    event.spiSR = sr;
    event.dmaISR = dma;
    event.detail = detail;
    escReadTrace.faultActive = 1U;
    escReadTrace.zeroFrames = 0U;
    escReadTrace.resetEdge = 0U;
    if (escReadTrace.firstFault.reason == SPI_FAULT_NONE)
        escReadTrace.firstFault = event;
    escReadTrace.lastFault = event;
    escReadTrace.spiErrors++;
    escReadTrace.lastError = error;
    return 0U;
}

static uint8_t SpiTransfer(uint8_t *frame, uint16_t size, uint8_t read)
{
    SPI_TypeDef *spi = hspi3.Instance;
    uint8_t received[4U + PRAM_BURST_BYTES];
    const uint32_t complete = DMA_ISR_TCIF1 | DMA_ISR_TCIF2;
    const uint32_t dmaError = DMA_ISR_TEIF1 | DMA_ISR_TEIF2;
    const uint32_t spiError = SPI_SR_OVR | SPI_SR_MODF;
    const uint32_t cr1 = spi->CR1 & ~SPI_CR1_SPE;
    const uint32_t cr2 = spi->CR2;
    uint32_t start = BSP_EcatTimerNow();
    uint32_t error = 0U;
    uint32_t dmaStatus, spiStatus;
    SpiFaultReason reason = SPI_FAULT_NONE;

    escReadTrace.spiOperation = read ? 2U : 1U;
    if (read)
        escReadTrace.spiReads++;
    else
        escReadTrace.spiWrites++;

    DMA2->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    DMA2_Channel1->CMAR = (uintptr_t)received;
    DMA2_Channel1->CNDTR = size;
    DMA2_Channel2->CMAR = (uintptr_t)frame;
    DMA2_Channel2->CNDTR = size;

    /* RX also drains the SPI FIFO during writes. Arm it before clocking TX. */
    __DMB();
    SET_BIT(DMA2_Channel1->CCR, DMA_CCR_EN);
    SET_BIT(spi->CR2, SPI_CR2_RXDMAEN);
    SET_BIT(spi->CR1, SPI_CR1_SPE);
    CSLOW();
    SET_BIT(DMA2_Channel2->CCR, DMA_CCR_EN);
    SET_BIT(spi->CR2, SPI_CR2_TXDMAEN);

    /* SSC needs the frame before returning. DMA runs through ADC preemption. */
    for (;;)
    {
        dmaStatus = DMA2->ISR;
        spiStatus = spi->SR;

        if ((dmaStatus & dmaError) != 0U)
        {
            reason = (dmaStatus & DMA_ISR_TEIF1) ? SPI_FAULT_DMA_RX : SPI_FAULT_DMA_TX;
            error = HAL_SPI_ERROR_DMA;
            break;
        }
        if ((spiStatus & spiError) != 0U)
        {
            reason = (spiStatus & SPI_SR_OVR) ? SPI_FAULT_OVR : SPI_FAULT_MODF;
            error = HAL_SPI_ERROR_FLAG;
            break;
        }
        if ((dmaStatus & complete) == complete &&
            (spiStatus & (SPI_SR_FTLVL | SPI_SR_BSY)) == 0U)
            break;
        if (SpiDeadlineExpired(start))
        {
            reason = SPI_FAULT_FRAME_TIMEOUT;
            error = HAL_SPI_ERROR_FLAG;
            break;
        }
    }

    if (error != 0U)
        SpiFault(reason, error, (uint16_t)((frame[1] << 8) | frame[2]),
                 size, spiStatus, dmaStatus);

    CLEAR_BIT(spi->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    CLEAR_BIT(DMA2_Channel2->CCR, DMA_CCR_EN);
    CLEAR_BIT(DMA2_Channel1->CCR, DMA_CCR_EN);
    __DSB();
    CSHIGH();
    DMA2->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    escReadTrace.spiOperation = 0U;

    if (error != 0U)
    {
        /* Discard a partial frame and recover both SPI FIFOs before retry. */
        __HAL_RCC_SPI3_FORCE_RESET();
        __HAL_RCC_SPI3_RELEASE_RESET();
        spi->CR1 = cr1;
        spi->CR2 = cr2;
        return 0U;
    }

    if (read)
        memcpy(frame, received, size);
    return 1U;
}

static uint8_t ReadFrame(uint16_t address, uint8_t *payload, uint16_t size)
{
    uint8_t frame[4U + PRAM_BURST_BYTES] = {
        CMD_FAST_READ, (uint8_t)(address >> 8), (uint8_t)address, CMD_FAST_READ_DUMMY
    };
    if (!SpiTransfer(frame, 4U + size, 1U))
        return 0U;
    memcpy(payload, &frame[4], size);
    return 1U;
}

static uint8_t WriteFrame(uint16_t address, const uint8_t *payload, uint16_t size)
{
    uint8_t frame[3U + PRAM_BURST_BYTES] = {
        CMD_SERIAL_WRITE, (uint8_t)(address >> 8), (uint8_t)address
    };
    memcpy(&frame[3], payload, size);
    return SpiTransfer(frame, 3U + size, 0U);
}

static uint8_t ReadDWord(uint16_t address, uint32_t *value)
{
    return ReadFrame(address, (uint8_t *)value, sizeof(*value));
}

static uint8_t WriteDWord(uint16_t address, uint32_t value)
{
    return WriteFrame(address, (const uint8_t *)&value, sizeof(value));
}

uint32_t SPIReadDWord(uint16_t address)
{
    uint32_t value = 0U;
    (void)ReadDWord(address, &value);
    return value;
}

void SPIWriteDWord(uint16_t address, uint32_t value)
{
    (void)WriteDWord(address, value);
}

static uint8_t WaitCommand(uint16_t address, uint32_t mask, uint32_t expected,
                           uint32_t *command, uint8_t tracePramRead)
{
    uint32_t start = BSP_EcatTimerNow();
    do
    {
        if (!ReadDWord(address, command))
            return 0U;
        if (tracePramRead)
        {
            escReadTrace.pramCommand = *command;
            escReadTrace.pramPolls++;
        }
        if ((*command & mask) == expected)
            return 1U;
    } while (!SpiDeadlineExpired(start));

    /* Keep the register address visible to the debugger on a command timeout. */
    return SpiFault(address == ESC_CSR_CMD_REG ? SPI_FAULT_CSR_TIMEOUT : SPI_FAULT_PRAM_TIMEOUT,
                    address, address, *command, hspi3.Instance->SR, DMA2->ISR);
}

static uint8_t StartCsr(uint16_t address, uint8_t size, uint8_t operation)
{
    uint32_t command = address | ((uint32_t)size << 16) | ((uint32_t)operation << 24);
    return WriteDWord(ESC_CSR_CMD_REG, command) &&
           WaitCommand(ESC_CSR_CMD_REG, PRAM_BUSY, 0U, &command, 0U);
}

static uint8_t TransferPram(uint8_t *buffer, const uint8_t *source,
                            uint16_t address, uint16_t size)
{
    uint8_t read = buffer != NULL;
    uint16_t commandRegister = read ? PRAM_READ_CMD_REG : PRAM_WRITE_CMD_REG;
    uint16_t addressRegister = read ? PRAM_READ_ADDR_LEN_REG : PRAM_WRITE_ADDR_LEN_REG;
    uint16_t offset = address & 3U;
    uint32_t command;

    if ((uint32_t)address + size > 0x2000U)
        return SpiFault(SPI_FAULT_PRAM_RANGE, address, address, size, 0U, 0U);
    if (!WriteDWord(commandRegister, PRAM_ABORT) ||
        !WaitCommand(commandRegister, PRAM_BUSY, 0U, &command, read) ||
        !WriteDWord(addressRegister, address | ((uint32_t)size << 16)) ||
        !WriteDWord(commandRegister, PRAM_BUSY))
        return 0U;

    while (size != 0U)
    {
        uint8_t burst[PRAM_BURST_BYTES] = {0};
        uint16_t bytes, alignedBytes, payloadBytes;

        if (!WaitCommand(commandRegister, PRAM_AVAILABLE, PRAM_AVAILABLE, &command, read))
            return 0U;

        bytes = (uint16_t)(((command & PRAM_AVAILABLE_COUNT) >> 8) * 4U);
        if (bytes == 0U)
            return SpiFault(SPI_FAULT_PRAM_EMPTY, commandRegister, commandRegister, command, 0U, 0U);
        if (bytes > PRAM_BURST_BYTES)
            bytes = PRAM_BURST_BYTES;
        payloadBytes = size < (bytes - offset) ? size : (bytes - offset);
        alignedBytes = (offset + payloadBytes + 3U) & ~3U;
        if (read)
        {
            if (!ReadFrame(PRAM_READ_FIFO_REG, burst, alignedBytes))
                return 0U;
            memcpy(buffer, &burst[offset], payloadBytes);
            buffer += payloadBytes;
        }
        else
        {
            memcpy(&burst[offset], source, payloadBytes);
            if (!WriteFrame(PRAM_WRITE_FIFO_REG, burst, alignedBytes))
                return 0U;
            source += payloadBytes;
        }
        size -= payloadBytes;
        offset = 0U;
    }
    return WaitCommand(commandRegister, PRAM_BUSY, 0U, &command, read);
}

void SPIReadDRegister(uint8_t *buffer, uint16_t address, uint16_t size)
{
    uint32_t value;
    if (size == 0U)
        return;
    if (address >= 0x1000U)
    {
        escReadTrace.pramStage = 1U;
        escReadTrace.pramAddress = address;
        escReadTrace.pramLength = size;
        escReadTrace.pramPolls = 0U;
        if (TransferPram(buffer, NULL, address, size))
        {
            escReadTrace.pramStage = 0U;
            escReadTrace.pramReadsDone++;
            return;
        }
    }
    else if (size <= sizeof(value) &&
             StartCsr(address, (uint8_t)size, ESC_READ_BYTE) &&
             ReadDWord(ESC_CSR_DATA_REG, &value))
    {
        memcpy(buffer, &value, size);
        return;
    }
    else if (size > sizeof(value))
    {
        (void)SpiFault(SPI_FAULT_CSR_SIZE, address, address, size, 0U, 0U);
    }

    memset(buffer, 0, size);
}

void SPIWriteRegister(uint8_t *buffer, uint16_t address, uint16_t size)
{
    uint32_t value = 0U;
    if (size == 0U)
        return;
    if (address >= 0x1000U)
        (void)TransferPram(NULL, buffer, address, size);
    else if (size <= sizeof(value))
    {
        memcpy(&value, buffer, size);
        if (WriteDWord(ESC_CSR_DATA_REG, value))
            (void)StartCsr(address, (uint8_t)size, ESC_WRITE_BYTE);
    }
    else
        (void)SpiFault(SPI_FAULT_CSR_SIZE, address, address, size, 0U, 0U);
}

unsigned long SPIReadDWord_test(unsigned short Address)
{
    return SPIReadDWord(Address);
}

unsigned long LAN9252_ReadID(void)
{
	uint8_t Temp[10] = {0,0,0,0,0,0,0,0,0,0};
	SPIReadDRegister(Temp, 0x0e02, 2);
	return (Temp[0] | ((uint32_t)Temp[1] << 8) |
		((uint32_t)Temp[2] << 16) | ((uint32_t)Temp[3] << 24));
	
}   
/*
 * 描    述：mem_test
 * 功    能：测试PDI接口
 * 入口参数：无
 * 出口参数：无
 */
void mem_test(void)
{
	unsigned long i;	
	unsigned long temp = 0;

	//------------------------------------读物理地址64H=87654321
	temp = SPIReadDWord_test(0x64);
	//printf("temp =  %x ", (int)temp);
	temp = SPIReadDWord_test(0x64);
	
	printf("temp =  %x ", (int)temp);
    
	if(temp != 0x87654321)
	{
		printf("stop();");
		while(1);
	}
	
	//------------------------------------读虚拟地址0e02H=9252
	temp = LAN9252_ReadID();
	printf(temp == 0x9252 ? "   ID = %x\n\r":"\n\r  test:FAILED! ID = %x\n\r", (int)temp);
	
	if(temp != 0x9252)
	{
//		printf("stop();");
		while(1);
	}
}


   


