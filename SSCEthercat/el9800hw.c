/**
\file    el9800hw.c
\author EthercatSSC@beckhoff.com
\brief Implementation
Hardware access implementation for EL9800 onboard PIC18/PIC24 connected via SPI to ESC

\version 5.11

<br>Changes to version V5.10:<br>
V5.11 ECAT10: change PROTO handling to prevent compiler errors<br>
V5.11 EL9800 2: change PDI access test to 32Bit ESC access and reset AL Event mask after test even if AL Event is not enabled<br>
<br>Changes to version V5.01:<br>
V5.10 ESC5: Add missing swapping<br>
V5.10 HW3: Sync1 Isr added<br>
V5.10 HW4: Add volatile directive for direct ESC DWORD/WORD/BYTE access<br>
           Add missing swapping in mcihw.c<br>
           Add "volatile" directive vor dummy variables in enable and disable SyncManger functions<br>
           Add missing swapping in EL9800hw files<br>
<br>Changes to version V5.0:<br>
V5.01 HW1: Invalid ESC access function was used<br>
<br>Changes to version V4.40:<br>
V5.0 ESC4: Save SM disable/Enable. Operation may be pending due to frame handling.<br>
<br>Changes to version V4.30:<br>
V4.40 : File renamed from spihw.c to el9800hw.c<br>
<br>Changes to version V4.20:<br>
V4.30 ESM: if mailbox Syncmanger is disabled and bMbxRunning is true the SyncManger settings need to be revalidate<br>
V4.30 EL9800: EL9800_x hardware initialization is moved to el9800.c<br>
V4.30 SYNC: change synchronisation control function. Add usage of 0x1C32:12 [SM missed counter].<br>
Calculate bus cycle time (0x1C32:02 ; 0x1C33:02) CalcSMCycleTime()<br>
V4.30 PDO: rename PDO specific functions (COE_xxMapping -> PDO_xxMapping and COE_Application -> ECAT_Application)<br>
V4.30 ESC: change requested address in GetInterruptRegister() to prevent acknowledge events.<br>
(e.g. reading an SM config register acknowledge SM change event)<br>
GENERIC: renamed several variables to identify used SPI if multiple interfaces are available<br>
V4.20 MBX 1: Add Mailbox queue support<br>
V4.20 SPI 1: include SPI RxBuffer dummy read<br>
V4.20 DC 1: Add Sync0 Handling<br>
V4.20 PIC24: Add EL9800_4 (PIC24) required source code<br>
V4.08 ECAT 3: The AlStatusCode is changed as parameter of the function AL_ControlInd<br>
<br>Changes to version V4.02:<br>
V4.03 SPI 1: In ISR_GetInterruptRegister the NOP-command should be used.<br>
<br>Changes to version V4.01:<br>
V4.02 SPI 1: In HW_OutputMapping the variable u16OldTimer shall not be set,<br>
             otherwise the watchdog might exceed too early.<br>
<br>Changes to version V4.00:<br>
V4.01 SPI 1: DI and DO were changed (DI is now an input for the uC, DO is now an output for the uC)<br>
V4.01 SPI 2: The SPI has to operate with Late-Sample = FALSE on the Eva-Board<br>
<br>Changes to version V3.20:<br>
V4.00 ECAT 1: The handling of the Sync Manager Parameter was included according to<br>
              the EtherCAT Guidelines and Protocol Enhancements Specification<br>
V4.00 APPL 1: The watchdog checking should be done by a microcontroller<br>
                 timer because the watchdog trigger of the ESC will be reset too<br>
                 if only a part of the sync manager data is written<br>
V4.00 APPL 4: The EEPROM access through the ESC is added

*/


/*--------------------------------------------------------------------------------------
------
------    Includes
------
--------------------------------------------------------------------------------------*/
#include "ecat_def.h"

#if EL9800_HW
#include "bsp_spiflash.h"
#include "bsp_gpio.h"
#include "bsp_GeneralTIM.h"
#include "main.h"
#include "ecatslv.h"

#define   _EL9800HW_ 1
#include "el9800hw.h"
#undef    _EL9800HW_
/* ECATCHANGE_START(V5.11) ECAT10*/
/*remove definition of _EL9800HW_ (#ifdef is used in el9800hw.h)*/
/* ECATCHANGE_END(V5.11) ECAT10*/

#include "ecatappl.h"

/*--------------------------------------------------------------------------------------
------
------    internal Types and Defines
------
--------------------------------------------------------------------------------------*/

typedef union
{
    unsigned short    Word;
    unsigned char    Byte[2];
} UBYTETOWORD;

typedef union 
{
    UINT8           Byte[2];
    UINT16          Word;
}
UALEVENT;

/*-----------------------------------------------------------------------------------------
------
------    SPI defines/macros
------
-----------------------------------------------------------------------------------------*/
/* Serialize SPI3 with the ESC/SYNC handlers while allowing the current loop to run. */
static uint32_t EscSpiLock(void)
{
    uint32_t wasEnabled = NVIC_GetEnableIRQ(EXTI9_5_IRQn);
    NVIC_DisableIRQ(EXTI9_5_IRQn);
    return wasEnabled;
}

static void EscSpiUnlock(uint32_t wasEnabled)
{
    if (wasEnabled != 0U)
    {
        NVIC_EnableIRQ(EXTI9_5_IRQn);
    }
}


/*--------------------------------------------------------------------------------------
------
------    internal functions
------
--------------------------------------------------------------------------------------*/
#define BYTE_TEST_ADDR   0x0064U
#define BYTE_TEST_VALUE  0x87654321UL
#define BYTE_TEST_COUNT  1000U

volatile uint32_t byte_test_value = 0;
volatile uint32_t byte_test_first_error = 0;
volatile uint32_t byte_test_completed = 0;
volatile uint32_t byte_test_errors = 0;
volatile HAL_StatusTypeDef byte_test_status = HAL_BUSY;

HAL_StatusTypeDef LAN9252_ByteTest(void)
{
    uint32_t value;

   
    byte_test_first_error = 0U;
    byte_test_completed = 0U;
    byte_test_errors = 0U;
    byte_test_status = HAL_BUSY;

    for (uint32_t i = 0U; i < BYTE_TEST_COUNT; i++)
    {
        value = SPIReadDWord(BYTE_TEST_ADDR);
        byte_test_value = value;

        if (value != BYTE_TEST_VALUE)
        {
            if (byte_test_errors == 0U)
            {
                byte_test_first_error = value;
            }

            byte_test_errors++;
        }

        byte_test_completed++;
    }

    byte_test_status =
        (byte_test_errors == 0U) ? HAL_OK : HAL_ERROR;

    return byte_test_status;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief  The function operates a SPI access without addressing.

        The first two bytes of an access to the EtherCAT ASIC always deliver the AL_Event register (0x220).
        It will be saved in the global "EscALEvent"
*////////////////////////////////////////////////////////////////////////////////////////
UINT8 HW_Init(void)
{
    UINT32 mask = 0x0093U;

    if (BSP_EcatTimerStart() != HAL_OK)
    {
        return 1U;
    }

    /* main.c already initializes SPI3 and releases the LAN9252 reset. */
    if (SPIReadDWord(BYTE_TEST_ADDR) != BYTE_TEST_VALUE)
    {
        return 1U;
    }

    HW_EscWriteDWord(mask, ESC_AL_EVENTMASK_OFFSET);
    mask = 0U;
    HW_EscReadDWord(mask, ESC_AL_EVENTMASK_OFFSET);
    if (mask != 0x0093U)
    {
        return 1U;
    }

    mask = 0U;
    HW_EscWriteDWord(mask, ESC_AL_EVENTMASK_OFFSET);

#if AL_EVENT_ENABLED
    EXTI8_Configuration();
    SPIWriteDWord(0x54U, 0x00000101U);
    SPIWriteDWord(0x5CU, 0x00000001U);
    (void)SPIReadDWord(0x58U);
#endif
#if DC_SUPPORTED
    EXTI6_Configuration();
    EXTI7_Configuration();
#endif
#if AL_EVENT_ENABLED || DC_SUPPORTED
    ENABLE_ESC_INT();
#endif

    return 0U;
}



/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    This function shall be implemented if hardware resources need to be release
        when the sample application stops
*////////////////////////////////////////////////////////////////////////////////////////
void HW_Release(void)
{

}

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    first two Bytes of ALEvent register (0x220)

 \brief  This function gets the current content of ALEvent register
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 HW_GetALEventRegister(void)
{
    UINT16 event = 0U;
    HW_EscReadWord(event, 0x0220U);
    return event;
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    first two Bytes of ALEvent register (0x220)

 \brief  The SPI PDI requires an extra ESC read access functions from interrupts service routines.
        The behaviour is equal to "HW_GetALEventRegister()"
*////////////////////////////////////////////////////////////////////////////////////////
#if _STM32_IO4  && AL_EVENT_ENABLED
/* the pragma interrupt_level is used to tell the compiler that these functions will not
   be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1
#endif
UINT16 HW_GetALEventRegister_Isr(void)
{
    UINT16 event = 0U;
    HW_EscReadWordIsr(event, 0x0220U);
    return event;
}
#endif


#if UC_SET_ECAT_LED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param RunLed            desired EtherCAT Run led state
 \param ErrLed            desired EtherCAT Error led state

  \brief    This function updates the EtherCAT run and error led
*////////////////////////////////////////////////////////////////////////////////////////
void HW_SetLed(UINT8 RunLed,UINT8 ErrLed)
{
#if _STM32_IO8
 //     LED_ECATGREEN = RunLed;
//      LED_ECATRED   = ErrLed;
#endif
}
#endif //#if UC_SET_ECAT_LED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData          Pointer to a byte array which holds data to write or saves read data.
 \param Address        EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

 \brief  This function operates the SPI read access to the EtherCAT ASIC.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscRead( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{
    /* Split CSR transfers into aligned 1-, 2- or 4-byte operations. */
	
    UINT16 i;
    UINT8 *pTmpData = (UINT8 *)pData;

    /* loop for all bytes to be read */
    while ( Len > 0 )
    {
        if (Address >= 0x1000)
        {
            i = Len;
        }
        else
        {
            i= (Len > 4) ? 4 : Len;

            if(Address & 01)
            {
               i=1;
            }
            else if (Address & 02)
            {
               i= (i&1) ? 1:2;
            }
            else if (i == 03)
            {
                i=1;
            }
        }

        uint32_t irqWasEnabled = EscSpiLock();
        SPIReadDRegister(pTmpData, Address, i);
        EscSpiUnlock(irqWasEnabled);
        Len -= i;
        pTmpData += i;
        Address += i;
    }
}

#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves read data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

\brief  The SPI PDI requires an extra ESC read access functions from interrupts service routines.
        The behaviour is equal to "HW_EscRead()"
*////////////////////////////////////////////////////////////////////////////////////////
#if _STM32_IO4  && AL_EVENT_ENABLED
/* the pragma interrupt_level is used to tell the compiler that these functions will not
   be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1
#endif
void HW_EscReadIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{

   UINT16 i;
   UINT8 *pTmpData = (UINT8 *)pData;
   /* send the address and command to the ESC */
   /* loop for all bytes to be read */
   while ( Len > 0 )
   {
        if (Address >= 0x1000)
        {
            i = Len;
        }
        else
        {
            i= (Len > 4) ? 4 : Len;

            if(Address & 01)
            {
               i=1;
            }
            else if (Address & 02)
            {
               i= (i&1) ? 1:2;
            }
            else if (i == 03)
            {
                i=1;
            }
        }

        SPIReadDRegister(pTmpData, Address,i);
        Len -= i;
        pTmpData += i;
        Address += i;
    }
   
}

#endif //#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves write data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

  \brief  This function operates the SPI write access to the EtherCAT ASIC.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscWrite( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{

    UINT16 i;
    UINT8 *pTmpData = (UINT8 *)pData;

    /* loop for all bytes to be written */
    while ( Len )
    {

        if (Address >= 0x1000)
        {
            i = Len;
        }
        else
        {
            i= (Len > 4) ? 4 : Len;

            if(Address & 01)
            {
               i=1;
            }
            else if (Address & 02)
            {
               i= (i&1) ? 1:2;
            }
            else if (i == 03)
            {
                i=1;
            }
        }

        uint32_t irqWasEnabled = EscSpiLock();
        SPIWriteRegister(pTmpData, Address, i);
        EscSpiUnlock(irqWasEnabled);
        /* next address */
        Len -= i;
        pTmpData += i;
        Address += i;
    }
}

#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves write data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

 \brief  The SPI PDI requires an extra ESC write access functions from interrupts service routines.
        The behaviour is equal to "HW_EscWrite()"
*////////////////////////////////////////////////////////////////////////////////////////
#if _STM32_IO4  && AL_EVENT_ENABLED
/* the pragma interrupt_level is used to tell the compiler that these functions will not
   be called at the same time from the main function and the interrupt routine */
//#pragma interrupt_level 1
#endif
void HW_EscWriteIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{

    UINT16 i ;
    UINT8 *pTmpData = (UINT8 *)pData;
    /* loop for all bytes to be written */
    while ( Len )
    {

        if (Address >= 0x1000)
        {
            i = Len;
        }
        else
        {
            i= (Len > 4) ? 4 : Len;

            if(Address & 01)
            {
               i=1;
            }
            else if (Address & 02)
            {
               i= (i&1) ? 1:2;
            }
            else if (i == 03)
            {
                i=1;
            }
        }
        
       /* start transmission */
       SPIWriteRegister(pTmpData, Address, i);       
       /* next address */
        Len -= i;
        pTmpData += i;
        Address += i;
    }

}

#endif

#if INTERRUPTS_SUPPORTED
volatile uint32_t escPdiEntries;
volatile uint32_t escPdiExits;
#if DC_SUPPORTED
volatile uint32_t escSync0MaxCycles;
#endif
#if AL_EVENT_ENABLED
volatile uint32_t escPdiIrqMaxCycles;
#endif

void EXTI9_5_IRQHandler(void)
{
#if AL_EVENT_ENABLED
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_8);
#endif
#if DC_SUPPORTED
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_6);
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_7);
#endif
}

/* A held-low IRQ may have pending ESC work even without a new falling edge. */
void HW_EscServicePdi(void)
{
#if AL_EVENT_ENABLED
    if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_8) == GPIO_PIN_SET)
        return;

    uint32_t irqWasEnabled = EscSpiLock();

    /* Recheck the pin after masking EXTI. Let a pending edge run in the ISR. */
    if ((irqWasEnabled == 0U || __HAL_GPIO_EXTI_GET_IT(GPIO_PIN_8) == 0U) &&
        HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_8) == GPIO_PIN_RESET)
    {
        PDI_Isr();
        escPdiExits++;
    }
    EscSpiUnlock(irqWasEnabled);
#endif
}

void HW_EscExtiCallback(UINT16 gpioPin)
{
#if AL_EVENT_ENABLED
    if (gpioPin == GPIO_PIN_8)
    {
        uint32_t start = DWT->CYCCNT;
        escPdiEntries++;
        PDI_Isr();
        escPdiExits++;
        uint32_t elapsed = DWT->CYCCNT - start;
        if (elapsed > escPdiIrqMaxCycles)
            escPdiIrqMaxCycles = elapsed;
        return;
    }
#endif
#if DC_SUPPORTED
    if (gpioPin == GPIO_PIN_6)
    {
        uint32_t start = DWT->CYCCNT;
        Sync0_Isr();
        uint32_t elapsed = DWT->CYCCNT - start;
        if (elapsed > escSync0MaxCycles)
            escSync0MaxCycles = elapsed;
        return;
    }

    if (gpioPin == GPIO_PIN_7)
    {
        Sync1_Isr();
    }
#endif
    (void)gpioPin;
}
#endif

#endif /* EL9800_HW */
