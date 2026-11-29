#ifndef BSP_GENERALTIM_H
#define BSP_GENERALTIM_H

#include "stm32g4xx_hal.h"

#define BSP_ECAT_TIMER_TICKS_PER_MS 2000U

#define BSP_EcatTimerNow() (TIM2->CNT)

HAL_StatusTypeDef BSP_EcatTimerStart(void);
uint32_t BSP_EcatTimerElapsed(void);
void BSP_EcatTimerClearElapsed(void);

#endif
