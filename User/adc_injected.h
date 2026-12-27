#ifndef ADC_INJECTED_H
#define ADC_INJECTED_H

#include "stm32g4xx_hal.h"
#include "FOC.h"
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

/* 0: TIM1 TRGO hardware trigger; 1: one software-triggered sequence. */
#ifndef ADC_TEST_SOFTWARE_TRIGGER
#define ADC_TEST_SOFTWARE_TRIGGER 0U
#endif

typedef struct
{
    float x1;
    float x2;
    float y1;
    float y2;
} LPF2_t;

extern volatile uint32_t count_test;
extern volatile uint16_t adc_raw[3];
extern volatile uint32_t adc_test_stage;
extern volatile HAL_StatusTypeDef adc_test_status;
extern volatile uint32_t adc_test_error;
extern LPF2_t speed_filter;
extern volatile bool isCurrCalib;
extern volatile bool motor_control_active;
extern volatile float motor_speed_reference;
extern volatile int32_t motor_actual_speed_rpm;
extern volatile int32_t position_count;
extern volatile uint32_t motor_encoder_zero;
bool MotorAngleIsReady(void);
void MotorStop(void);

typedef struct
{
    int8_t mode;
    int32_t target_position;
    int32_t accel_mrpm_s; /* 0x2007:00 */
    int32_t velocity_ff_mrpm; /* Signed CSP feedforward, 0.001 RPM per unit. */
} MotorLoopCommand;

MotorLoopCommand MotorGetLoopCommand(void);

/* Call once after MX_ADC1_Init() and MX_TIM1_Init(), before starting either.
 * Requires TIM1 input clock = 160 MHz. Configures TIM1 base, CH4 and TRGO.
 * Uses CubeMX handles hadc1/htim1 and the existing ADC1_2_IRQHandler.
 * adc_raw[0..2] correspond to ADC1 channels 7/8/9.
 */
HAL_StatusTypeDef ADC_TestStart(void);

/* Three-phase PWM API (same TIM1 as ADC triggering). */
#define TIM1_PWM_PERIOD_TICKS  5000U
#define TIM1_PWM_DEADTIME_DTG  96U /* 600 ns at TIM1=160MHz, CKD=DIV1 */
extern volatile uint32_t tim1_pwm_running;

/* Invoked inside ADC_TestStart(), while TIM1 is stopped.
 * Does not reinitialize the timer base, CH4 or TRGO.
 * CH1/2/3: PA8/PA9/PA10 AF6; CH1N/2N: PB13/PB14 AF6;
 * CH3N: PB15 AF4. Both driver inputs are active HIGH.
 * Initialization leaves all six pins driven LOW, phase outputs disabled.
 */
HAL_StatusTypeDef TIM1_ThreePhase_Init(void);
/* Call from main after ADC_TestStart succeeds. No automatic power enable. */
HAL_StatusTypeDef TIM1_ThreePhase_Start(void);
/* Disables phase outputs and drives pins LOW; CH4/ADC keep running.
 * This is a software stop, not a hardware overcurrent protection function.
 */
void TIM1_ThreePhase_Stop(void);
/* Call SetCompare only from the ADC ISR; no global interrupt masking is used.
 * Raw compare counts 0..5000, transferred together on a natural update.
 * Do not call HAL_TIM_PWM_Start/Stop on CH1-3 separately from this module.
 */
HAL_StatusTypeDef TIM1_ThreePhase_SetCompare(uint16_t u, uint16_t v, uint16_t w);

/* Live register snapshots for Watch. Capture while the program is running. */
typedef struct
{
    uint32_t cr1, cr2, ccer, ccmr1, ccmr2, bdtr;
    uint32_t cnt, arr, ccr1, ccr2, ccr3, ccr4;
    uint32_t gpioa_moder, gpioa_afrh, gpiob_moder, gpiob_afrh;
} TIM1_PWM_Debug_t;
extern volatile TIM1_PWM_Debug_t tim1_pwm_debug;
extern volatile HAL_StatusTypeDef pwm_compare_status;
extern volatile HAL_StatusTypeDef pwm_start_status;
void TIM1_ThreePhase_DebugRead(void);

#define ENCODER_COUNT 2500
#define POLEPAIR      5
#define ELEC_COUNT (ENCODER_COUNT * 4)
#define MOTOR_MAX_SPEED_RPM 3800
#define CURRLOOPFREQ 1000
#define SPEED_LOOP_COUNT (3800 * ELEC_COUNT / 60 / CURRLOOPFREQ)

#define MOTOR_R 0.235f
#define MOTOR_L 0.00027f
#define CUR_LOOP_BW_Hz 600
#define KP_cur (MOTOR_L * CUR_LOOP_BW_Hz * 2 * 3.1415926f)
#define KI_cur (MOTOR_R * CUR_LOOP_BW_Hz * 2 * 3.1415926f)
#define Ts_Cur     0.0000625f

extern void LPF2_Init(LPF2_t *f, float initial_value);

typedef struct {
    float Kp;
    float Ki;
    float Ts;
    float integral;
    float integral_limit;
    float output_limit;
    float output;
} PI_Controller;

typedef struct {
    float Kp;
    float Ki;
    float Ts;
    float integral;
    float integral_limit;
    float output_limit;
    float output;
	  int32_t StratPos;
	  int32_t TargetPos;
	  int32_t CurrPos;
} Pos_Controller;

typedef struct
{
    float vd;
    float vq;
} VoltageLPF_t;

void VoltageLPF_Init(VoltageLPF_t *f,float vd_initial,float vq_initial);
extern VoltageLPF_t voltage_filter;
#define VoltRatio 0.95f

#define Umax (VoltRatio * Udc / sqrt3)

#define VOLTAGE_LPF_SAMPLE_HZ     16000.0f
#define VOLTAGE_LPF_BW_HZ         2000.0f

#define VOLTAGE_LPF_TWO_PI        6.28318530718f

#define VOLTAGE_LPF_OMEGA_TS \
    (VOLTAGE_LPF_TWO_PI * VOLTAGE_LPF_BW_HZ / VOLTAGE_LPF_SAMPLE_HZ)

#define VOLTAGE_LPF_ALPHA \
    (VOLTAGE_LPF_OMEGA_TS / (1.0f + VOLTAGE_LPF_OMEGA_TS))

#ifdef __cplusplus
}
#endif

#endif
