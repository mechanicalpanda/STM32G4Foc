#include "bsp_GeneralTIM.h"

HAL_StatusTypeDef BSP_EcatTimerStart(void)
{
    static TIM_HandleTypeDef timer;
    HAL_StatusTypeDef status;

    __HAL_RCC_TIM2_CLK_ENABLE();

    /* APB1 and TIM2 run at 160 MHz. Divide by 80 for 2000 ticks/ms. */
    timer.Instance = TIM2;
    timer.Init.Prescaler = 79U;
    timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    timer.Init.Period = UINT32_MAX;
    timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    status = HAL_TIM_Base_Init(&timer);
    if (status != HAL_OK)
    {
        return status;
    }

    __HAL_TIM_DISABLE_IT(&timer, TIM_IT_UPDATE);
    __HAL_TIM_SET_COUNTER(&timer, 0U);
    return HAL_TIM_Base_Start(&timer);
}
