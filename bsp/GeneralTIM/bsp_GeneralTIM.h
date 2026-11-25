#ifndef BSP_GENERALTIM_H
#define BSP_GENERALTIM_H

#include "stm32g4xx_hal.h"

#define BSP_ECAT_TIMER_TICKS_PER_MS 2000U

HAL_StatusTypeDef BSP_EcatTimerStart(void);

#endif
