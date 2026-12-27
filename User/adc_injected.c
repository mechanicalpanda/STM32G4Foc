#include "adc_injected.h"
#include "main.h"
#include <stdbool.h>
#include "FOC.h"
#include <math.h>
#include "PLL.h"
#include <stdint.h>
#include "stm32g4xx_ll_cordic.h"
#include "cia402appl.h"

#include "servo_gains.h"

volatile ServoGains servo_gains = GAIN_INITIALIZER;
#define CSP_FF_MAX_MRPM       600000L /* Signed 0x60FF in milli-RPM, CSP only. */
#define CSP_MAX_RPM      600.0f  /* Set a bench limit when CSP commissioning begins. */

/* Defined by CubeMX in main.c (or adc.c/tim.c in split-file projects). */
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;

volatile uint32_t count_test = 0U;
volatile uint16_t adc_raw_res[3] = {0U};

volatile uint16_t adc_raw_0[3] = {1493U};
volatile uint16_t adc_raw_1[3] = {1490U};
volatile uint16_t adc_raw_2[3] = {1493U};


/*
 * 调试阶段：
 * 0 = 尚未开始
 * 1 = 正在配置
 * 2 = 校准完成
 * 3 = ADC启动成功
 * 4 = 定时器启动成功/软件触发启动完成
 */
volatile uint32_t adc_test_stage = 0U;

/* 0=HAL_OK，1=HAL_ERROR，2=HAL_BUSY，3=HAL_TIMEOUT */
volatile HAL_StatusTypeDef adc_test_status = HAL_OK;
volatile uint32_t adc_test_error = 0U;

extern uint8_t sector_sample;
extern bool isReSampleAdc;

uint16_t curr_offset_a = 1493U;
uint16_t curr_offset_b = 1490U;
uint16_t curr_offset_c = 1493U;

ThreePhase_t current = {0.0};
ThreePhase_t current_1 = {0.0};
ThreePhase_t current_2 = {0.0};
float testang = 0.0;

#define DYN_ADC_SAMPL
Clarke_t Clarke_out;
Park_t   Park_out;
float Angle = 0.0;
extern TIM_HandleTypeDef htim3;

const int speed_Div = 16; //speed loop 1K
int speed_Div_count = 0;
int enc = 0;
int enc_last = 0;
int speed_count = 0;
float speed_count_last = 0;
float speed_count_last_last = 0;
float speed_filter_para = 0.2;

PI_Controller PI_Cur_d  = {
    .Kp = KP_cur,
    .Ki = KI_cur,
    .Ts = Ts_Cur,
    .integral = 0.0,
    .integral_limit = 5.0,
    .output_limit = 5.0,
    .output = 0.0
};

PI_Controller PI_Cur_q  = {
    .Kp = KP_cur,
    .Ki = KI_cur,
    .Ts = Ts_Cur,
    .integral = 0.0,
    .integral_limit = 5.0,
    .output_limit = 5.0,
    .output = 0.0
};

PI_Controller current_speed_pid = {
	  .Kp = 0.1,
    .Ki = 1.00,
    .Ts = 0.0005,
    .integral = 0.0,
    .integral_limit = 3.0,
    .output_limit = 3.0,
    .output = 0.0
	
//	  .Kp = 0.05,
//    .Ki = 16.54,
//    .Ts = 0.001,
//    .integral = 0.0,
//    .integral_limit = 3.0,
//    .output_limit = 3.0,
//    .output = 0.0
};


static void CurrentLoopSinCos(int32_t angle_q31,
                              float *sin_theta, float *cos_theta)
{
    const float q31_to_float = 1.0f / 2147483648.0f;

    LL_CORDIC_WriteData(CORDIC, (uint32_t)angle_q31);
    LL_CORDIC_WriteData(CORDIC, (uint32_t)INT32_MAX);

    const int32_t cos_q31 = (int32_t)LL_CORDIC_ReadData(CORDIC);
    const int32_t sin_q31 = (int32_t)LL_CORDIC_ReadData(CORDIC);

    *cos_theta = (float)cos_q31 * q31_to_float;
    *sin_theta = (float)sin_q31 * q31_to_float;
}
/*
 * 初始化为某个稳态输入值。
 * 传入首次采样值，可避免启动时从零上升的过渡过程。
 */
void LPF2_Init(LPF2_t *f, float initial_value)
{
    f->x1 = initial_value;
    f->x2 = initial_value;
    f->y1 = initial_value;
    f->y2 = initial_value;
}

/*
 * Fs = 1000 Hz
 * Fc = 200 Hz
 * 阻尼比 = 0.707
 * 必须每 1 ms 调用一次
 */
static inline float LPF2_Update(LPF2_t *f, float input)
{
	const float b0 =  0.0674582648f; //200Hz
	const float b1 =  0.1349165295f;
	const float b2 =  0.0674582648f;
	const float a1 = -1.1430311809f;
	const float a2 =  0.4128642400f;

    float output = b0 * input
                 + b1 * f->x1
                 + b2 * f->x2
                 - a1 * f->y1
                 - a2 * f->y2;

    f->x2 = f->x1;
    f->x1 = input;

    f->y2 = f->y1;
    f->y1 = output;

    return output;
}

LPF2_t speed_filter;

float PI_Update(PI_Controller *pi, float ref, float feedback) 
{
    float error = ref - feedback;
	
    pi->integral += pi->Ki * error * pi->Ts;
	
    if (pi->integral > pi->integral_limit)
		{
        pi->integral = pi->integral_limit;
		}
    else if (pi->integral < -pi->integral_limit)
		{
        pi->integral = -pi->integral_limit;
		}
		
    pi->output = pi->Kp * error + pi->integral;
		
    if (pi->output > pi->output_limit)
        pi->output = pi->output_limit;
    else if (pi->output < -pi->output_limit)
        pi->output = -pi->output_limit;
    return pi->output;
}

float PI_Update_Speed(PI_Controller *pi, float ref, float feedback, float feedback_last, float feedback_last_last, float Kd, float feedback_raw, float iq_ff) 
{
    float error = ref - feedback;
	  float error_raw = ref - feedback_raw;
    const float integral_before = pi->integral;
	
    pi->integral += pi->Ki * error_raw * pi->Ts;
	
    if (pi->integral > pi->integral_limit)
		{
        pi->integral = pi->integral_limit;
		}
    else if (pi->integral < -pi->integral_limit)
		{
        pi->integral = -pi->integral_limit;
		}
		
    //pi->output = pi->Kp * error + pi->integral + Kd * (feedback - 2 * feedback_last + feedback_last_last);
		pi->output = pi->Kp * error + pi->integral + Kd * (feedback - feedback_last) + iq_ff;
    /* Avoid winding up against the combined current limit. */
    if (iq_ff != 0.0f &&
        ((pi->output > pi->output_limit && error_raw > 0.0f) ||
         (pi->output < -pi->output_limit && error_raw < 0.0f)))
        pi->integral = integral_before;
		
    if (pi->output > pi->output_limit)
        pi->output = pi->output_limit;
    else if (pi->output < -pi->output_limit)
        pi->output = -pi->output_limit;
		
    return pi->output;
}

float PI_Update_AntiWindup(PI_Controller *pi, float ref, float feedback) 
{
    float error = ref - feedback;
    float output_unclamped = pi->Kp * error + pi->integral;
    
    if (output_unclamped > -pi->output_limit && output_unclamped < pi->output_limit) 
		{
        pi->integral += pi->Ki * error * pi->Ts;
    }
    
    pi->output = pi->Kp * error + pi->integral;
    
    if (pi->output > pi->output_limit)
        pi->output = pi->output_limit;
    else if (pi->output < -pi->output_limit)
        pi->output = -pi->output_limit;
    
    return pi->output;
}

float vd = 0.0;
float vq = 0.0;

float vd_pi = 0.0;
float vq_pi = 0.0;

//#define OPENLOOP

float Id_trg = 0.0;	
float Iq_trg = 0.0f;
float speed_after_filter = 0.0;
/* Speed feedback difference gain is now active[G_KD]. */
volatile bool isCurrCalib = true;
int adccount = 0;
int adc0sum = 0;
int adc1sum = 0;
int adc2sum = 0;
const int ADCSUMCOUNT = 1000;

VoltageLPF_t voltage_filter;
float speed_count_tick;
volatile int32_t motor_actual_speed_rpm;
inline void VoltageLPF_Init(VoltageLPF_t *f,
                                   float vd_initial,
                                   float vq_initial)
{
    f->vd = vd_initial;
    f->vq = vq_initial;
}

volatile int32_t position_count = 0;

/* 电流环频率：16 kHz，每 62.5 us 调用一次 */
void VoltageLPF_Update(VoltageLPF_t *f,
                                     float *vd,
                                     float *vq)
{
    const float alpha = VOLTAGE_LPF_ALPHA;

    f->vd += alpha * (*vd - f->vd);
    f->vq += alpha * (*vq - f->vq);

    *vd = f->vd;
    *vq = f->vq;
}

/* 电机参数：相电阻、相电感 */
#define FOC_PHASE_R_OHM          0.235f
#define FOC_LD_H                 0.00027f
#define FOC_LQ_H                 0.00027f
#define FOC_POLE_PAIRS           5.0f
#define FOC_ENCODER_CPR          10000.0f

/*
 * Kt必须对应 Te = Kt * iq 中的iq定义。
 * 这里沿用FOCTEST的默认值。
 */
#define FOC_KT_NM_A              0.05f
#define FOC_FLUX_WB  (FOC_KT_NM_A / (1.5f * FOC_POLE_PAIRS))

/* 各项补偿开关 */
#define FOC_R_COMP_ENABLE        0
#define FOC_CROSS_COMP_ENABLE    0
#define FOC_EMF_COMP_ENABLE      1

/* 反电动势补偿比例：沿用FOCTEST的20% */
#define FOC_EMF_COMP_GAIN        0.20f

/*
 * vd_pi、vq_pi：电流PI输出，V
 * id、iq：实际dq电流，A
 * speed_count_s：机械速度，编码器count/s，带方向符号
 * vd_out、vq_out：叠加前馈后的电压，V
 */
 
float vd_ff = 0.0f;
float vq_ff = 0.0f; 

void FOC_ApplyFeedforward(float vd_pi,
                         float vq_pi,
                         float id,
                         float iq,
                         float speed_count_s,
                         float *vd_out,
                         float *vq_out)
{
    const float omega_e = speed_count_s * (6.28318530718f * FOC_POLE_PAIRS / FOC_ENCODER_CPR);

//    float vd_ff = 0.0f;
//    float vq_ff = 0.0f;

#if FOC_R_COMP_ENABLE
    /* 电阻压降 */
    vd_ff += FOC_PHASE_R_OHM * id;
    vq_ff += FOC_PHASE_R_OHM * iq;
#endif

#if FOC_CROSS_COMP_ENABLE
    /* dq交叉耦合 */
    vd_ff -= omega_e * FOC_LQ_H * iq;
    vq_ff += omega_e * FOC_LD_H * id;
#endif

#if FOC_EMF_COMP_ENABLE
    /* q轴反电动势 */
//    vq_ff = FOC_EMF_COMP_GAIN * omega_e * FOC_FLUX_WB;
#endif

    *vd_out = vd_pi + vd_ff;
    *vq_out = vq_pi + vq_ff;
		
//		 *vd_out = vd_pi;
//     *vq_out = vq_pi;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
			
			 //HAL_GPIO_TogglePin(LED0_GPIO_Port,LED0_Pin);
			 adc_raw_res[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
			 adc_raw_res[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
			 adc_raw_res[2] = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_3);
			 
      const bool speedSampleDue = (++speed_Div_count >= 8);
			
			if (speedSampleDue)
			{
					speed_Div_count = 0;
//					enc = (int)__HAL_TIM_GET_COUNTER(&htim3);
//					speed_count = enc - enc_last;
				
//					if (speed_count > 0 && __HAL_TIM_IS_TIM_COUNTING_DOWN(&htim3))
//							speed_count -= ELEC_COUNT;
//					if (speed_count < 0 && !__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim3))
//							speed_count += ELEC_COUNT;
									//获得位置
//					position_count = position_count + speed_count;
//					
//					enc_last = enc;
				
				
				
				enc = (int)__HAL_TIM_GET_COUNTER(&htim3);
				speed_count = enc - enc_last;

				if (speed_count > ELEC_COUNT / 2)
						speed_count -= ELEC_COUNT;
				else if (speed_count < -(ELEC_COUNT / 2))
						speed_count += ELEC_COUNT;

				enc_last = enc;
				position_count += speed_count;
					
		
					
					EncoderPLL_Update(&encoder_pll, enc);
					speed_count_tick = EncoderPLL_GetCountPerTick(&encoder_pll);
					speed_after_filter = speed_count_tick;
				
					motor_actual_speed_rpm = (int32_t)(encoder_pll.speed * (60.0f / ENC_PLL_CPR));
                    GainTick(&servo_gains, motor_control_active);
			}

			if(isCurrCalib == false)
			{
				 if(adccount == ADCSUMCOUNT)
				 {
					 isCurrCalib = true;
					 curr_offset_a = adc0sum / ADCSUMCOUNT;
					 curr_offset_b = adc1sum / ADCSUMCOUNT;
					 curr_offset_c = adc2sum / ADCSUMCOUNT;				 
				 }
				 adc0sum +=  adc_raw_res[0];
				 adc1sum +=  adc_raw_res[1];
				 adc2sum +=  adc_raw_res[2];
				 adccount = adccount + 1;
			}
			else
			{
			
				if (!motor_control_active)
				{
						Iq_trg = 0.0f;
						current_speed_pid.integral = 0.0f;
						current_speed_pid.output = 0.0f;
						PI_Cur_d.integral = 0.0f;
						PI_Cur_d.output = 0.0f;
						PI_Cur_q.integral = 0.0f;
						PI_Cur_q.output = 0.0f;
						speed_count_last = speed_after_filter;
						speed_count_last_last = speed_after_filter;
						return;
				}

			count_test++;	
			//Angle = _normalizeAngle(((int32_t)__HAL_TIM_GET_COUNTER(&htim3) - (int32_t)motor_encoder_zero) * (POLEPAIR * _2PI / ELEC_COUNT));
			enum {
					ELEC_PERIOD_COUNTS = ELEC_COUNT / POLEPAIR,
					ELEC_HALF_PERIOD_COUNTS = ELEC_PERIOD_COUNTS / 2
			};

			const int32_t relative_count =
					(int32_t)__HAL_TIM_GET_COUNTER(&htim3) - (int32_t)motor_encoder_zero;

			int32_t phase_count = relative_count % ELEC_PERIOD_COUNTS;
			if (phase_count < 0)
			{
					phase_count += ELEC_PERIOD_COUNTS;
			}

			Angle = (float)phase_count * (_2PI / ELEC_PERIOD_COUNTS);

			int32_t signed_phase = phase_count;
			if (signed_phase >= ELEC_HALF_PERIOD_COUNTS)
			{
					signed_phase -= ELEC_PERIOD_COUNTS;
			}

			const int32_t angle_q31 =(signed_phase == -ELEC_HALF_PERIOD_COUNTS)? INT32_MIN: (int32_t)((float)signed_phase *(2147483648.0f / ELEC_HALF_PERIOD_COUNTS));

			float sin_theta;
			float cos_theta;
			CurrentLoopSinCos(angle_q31, &sin_theta, &cos_theta);
			 
#ifdef 		DYN_ADC_SAMPL	
			if(AdcInjectSel == ADCINVALDE)
			{
				;//无效的ADC采样值，使用上一次的采样值
			}
			else if(AdcInjectSel == THREESAMPLE)
		  {
				current.a = -(adc_raw_res[0] - curr_offset_a) * ADCbitCurrent;
				current.b = -(adc_raw_res[1] - curr_offset_b) * ADCbitCurrent;
				current.c = -(adc_raw_res[2] - curr_offset_c) * ADCbitCurrent;
			}
      else if(AdcInjectSel == TWOSAMPLE)		
			{		
				
				current.a = -(adc_raw_res[0] - curr_offset_a) * ADCbitCurrent;
				current.b = -(adc_raw_res[1] - curr_offset_b) * ADCbitCurrent;
				current.c = -(adc_raw_res[2] - curr_offset_c) * ADCbitCurrent;
        
			 switch (sector_sample)
			 {					
				case SECTOR_1: // 扇区1 重构A
			  case SECTOR_6: // 扇区6
				current.a = -(current.b+current.c);	
					break;
				case SECTOR_2: // 扇区2 重构B
				case SECTOR_3: // 扇区3
			  current.b = -(current.a+current.c);	
					
					break;
				case SECTOR_4: // 扇区4 重构C
				case SECTOR_5: // 扇区5
				current.c = -(current.a+current.b);		
					break;				
				default:				
					break;
			  }
			}
#else
       current.a = (adc_raw_res[0] - curr_offset_a) * ADCbitCurrent;
		   current.b = (adc_raw_res[1] - curr_offset_b) * ADCbitCurrent;
	     current.c = (adc_raw_res[2] - curr_offset_c) * ADCbitCurrent;
#endif			
		
		  
		Clarke_out = Clarke_Transform(current);
		
#ifdef OPENLOOP		 
    Park_out = Park_Transform(Clarke_out, _normalizeAngle(testang)); 		
    testang = testang + 0.005;		 
#else
    //Park_out = Park_Transform(Clarke_out, Angle); 		 
			Park_out = Park_Transform_PreCal(Clarke_out,sin_theta,cos_theta);
#endif		 
	
		if (speedSampleDue)
		{
            /* Snapshot the command published by MotorService(). */
            const MotorLoopCommand cmd = MotorGetLoopCommand();
            float speed_ref = 0.0f;
            float iq_ff = 0.0f;
            const int ff_valid = cmd.mode == CYCLIC_SYNC_POSITION_MODE &&
                cmd.velocity_ff_mrpm >= -CSP_FF_MAX_MRPM &&
                cmd.velocity_ff_mrpm <= CSP_FF_MAX_MRPM;
            if (ff_valid)
                iq_ff = AccelCurrentA(cmd.accel_mrpm_s, servo_gains.active[G_ACC]);
            int quiet = speed_count == 0 && fabsf(speed_after_filter) < 0.04f;

            if (cmd.mode == CYCLIC_SYNC_POSITION_MODE)
            {
                const int64_t error_counts = (int64_t)cmd.target_position - (int64_t)position_count;
                const float speed_limit = CSP_MAX_RPM * (ENC_PLL_CPR * ENC_PLL_TS / 60.0f);

                /* Convert position error to encoder counts per speed sample. */
                speed_ref = (float)error_counts * (servo_gains.active[G_POS] * ENC_PLL_TS);
                quiet = quiet && cmd.velocity_ff_mrpm == 0 && cmd.accel_mrpm_s == 0 &&
                        error_counts >= -4 && error_counts <= 4;

                /* Signed milli-RPM -> counts/sample, before the common clamp. */
                if (ff_valid)
                    speed_ref += (float)cmd.velocity_ff_mrpm *
                        (servo_gains.active[G_FF] * ENC_PLL_CPR * ENC_PLL_TS / 60000.0f);

                if (speed_ref > speed_limit)
                    speed_ref = speed_limit;
                else if (speed_ref < -speed_limit)
                    speed_ref = -speed_limit;
            }
            else if (cmd.mode == CYCLIC_SYNC_VELOCITY_MODE)
            {
                speed_ref = motor_speed_reference;
                quiet = quiet && speed_ref == 0.0f;
            }
            else quiet = 0;
            GainCheckHold(&servo_gains, cmd.mode, cmd.target_position, quiet);
            current_speed_pid.Kp = servo_gains.active[G_KP];
            current_speed_pid.Ki = servo_gains.active[G_KI];

            Iq_trg = PI_Update_Speed(&current_speed_pid, speed_ref,
                                     speed_after_filter, speed_count_last,
                                     speed_count_last_last, servo_gains.active[G_KD],
                                     speed_after_filter, iq_ff);
				speed_count_last_last = speed_count_last;
				speed_count_last = speed_after_filter;	
		}
		
		vd_pi = PI_Update(&PI_Cur_d, Id_trg, Park_out.d);
		vq_pi = PI_Update(&PI_Cur_q, Iq_trg, Park_out.q);
		
		/* 2. 叠加前馈：encoder_pll.speed的单位必须是count/s */
		FOC_ApplyFeedforward(vd_pi,
												 vq_pi,
												 Park_out.d,
												 Park_out.q,
												 encoder_pll.speed ,
												 &vd,
												 &vq);
		
		/* 有解耦前馈时，先叠加前馈，再滤波 */
    VoltageLPF_Update(&voltage_filter, &vd, &vq);
		
		//电压限幅
		
		float UmaxTemp = (vd*vd + vq*vq);
		
		if(UmaxTemp > (Umax * Umax))
		{
			 float k = Umax / sqrtf(UmaxTemp);
			 vd = k * vd;
			 vq = k * vq;
		}
		
		
#ifdef OPENLOOP		 		
		setPhaseVoltage(0.0, 0.8, testang);
#else
		//setPhaseVoltage(vq, vd, Angle); //normal
		setPhaseVoltagePrecal(vq, vd,sin_theta,cos_theta);
#endif
	   }
    }
}



HAL_StatusTypeDef ADC_TestStart(void)
{
    ADC_InjectionConfTypeDef injected = {0};
    TIM_OC_InitTypeDef oc = {0};
    TIM_MasterConfigTypeDef master = {0};
    HAL_StatusTypeDef status;
    uint32_t i;

    const uint32_t channels[3] =
    {
        ADC_CHANNEL_7,
        ADC_CHANNEL_8,
        ADC_CHANNEL_9
    };

    const uint32_t ranks[3] =
    {
        ADC_INJECTED_RANK_1,
        ADC_INJECTED_RANK_2,
        ADC_INJECTED_RANK_3
    };

    adc_test_stage = 1U;

    /*
     * 前提：在 MX_ADC1_Init()、MX_TIM1_Init() 之后调用，
     * 此前不要启动 ADC 或 TIM1。
     */
    __HAL_TIM_DISABLE(&htim1);

    /* 一个完整中心对齐周期为62.5us，即16kHz。 */
    htim1.Init.Prescaler         = 0U;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
    htim1.Init.Period            = 5000U;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0U;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    status = HAL_TIM_PWM_Init(&htim1);
    if (status != HAL_OK)
    {
        return status;
    }

    /*
     * PWM2：
     * 上数经过CCR4时，OC4REF产生上升沿；
     * 下数经过CCR4时，OC4REF产生下降沿。
     * ADC只选择上升沿，每完整PWM周期触发一次。
     */
    oc.OCMode       = TIM_OCMODE_PWM2;
    oc.Pulse        = 4800U;
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    status = HAL_TIM_PWM_ConfigChannel(
        &htim1, &oc, TIM_CHANNEL_4);

    if (status != HAL_OK)
    {
        return status;
    }

    /* TRGO跟随OC4REF，不使用更新事件触发ADC。 */
    master.MasterOutputTrigger  = TIM_TRGO_OC4REF;
    master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    master.MasterSlaveMode      = TIM_MASTERSLAVEMODE_DISABLE;

    status = HAL_TIMEx_MasterConfigSynchronization(
        &htim1, &master);

    if (status != HAL_OK)
    {
        return status;
    }

    /* Configure phases while TIM1 is stopped; keep all six outputs LOW. */
    status = TIM1_ThreePhase_Init();
    if (status != HAL_OK) return status;

    /* 三路注入序列全部完成后产生一次中断。 */
    hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;

    status = HAL_ADC_Init(&hadc1);
    if (status != HAL_OK)
    {
        return status;
    }

    injected.InjectedNbrOfConversion = 3U;
    injected.InjectedSamplingTime   = ADC_SAMPLETIME_47CYCLES_5;
    injected.InjectedSingleDiff     = ADC_SINGLE_ENDED;
    injected.InjectedOffsetNumber   = ADC_OFFSET_NONE;
    injected.InjectedOffset         = 0U;

    injected.InjectedDiscontinuousConvMode = DISABLE;
    injected.AutoInjectedConv             = DISABLE;
    injected.QueueInjectedContext         = DISABLE;
    injected.InjecOversamplingMode        = DISABLE;

#if ADC_TEST_SOFTWARE_TRIGGER
    injected.ExternalTrigInjecConv =
        ADC_INJECTED_SOFTWARE_START;

    injected.ExternalTrigInjecConvEdge =
        ADC_EXTERNALTRIGINJECCONV_EDGE_NONE;
#else
    injected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
    injected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
#endif

    for (i = 0U; i < 3U; i++)
    {
        injected.InjectedChannel = channels[i];
        injected.InjectedRank    = ranks[i];

        status = HAL_ADCEx_InjectedConfigChannel(
            &hadc1, &injected);

        if (status != HAL_OK)
        {
            return status;
        }
    }

    status = HAL_ADCEx_Calibration_Start(
        &hadc1, ADC_SINGLE_ENDED);

    if (status != HAL_OK)
    {
        return status;
    }

    adc_test_stage = 2U;

    count_test = 0U;
    adc_test_error = 0U;

    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    __HAL_TIM_CLEAR_FLAG(
        &htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC4);

    HAL_NVIC_SetPriority(ADC1_2_IRQn, 1U, 0U);
    HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

    /* 先启动ADC，让它等待定时器触发。 */
    status = HAL_ADCEx_InjectedStart_IT(&hadc1);

    if (status != HAL_OK)
    {
        return status;
    }

    adc_test_stage = 3U;

#if !ADC_TEST_SOFTWARE_TRIGGER
    status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    if (status != HAL_OK)
    {
        (void)HAL_ADCEx_InjectedStop_IT(&hadc1);
        return status;
    }
#endif

    adc_test_stage = 4U;
    return HAL_OK;
}

/* TIM1 three-phase complementary PWM, sharing the ADC trigger timer. */
#define PHASE_ENABLE_MASK (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                           TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                           TIM_CCER_CC3E | TIM_CCER_CC3NE)
static uint8_t s_initialized = 0U;
volatile uint32_t tim1_pwm_running = 0U;

static void PhasePinsLow(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &gpio);
}

static void PhasePinsAF(void)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF6_TIM1;
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14;
    HAL_GPIO_Init(GPIOB, &gpio);
    /* STM32G474 PB15 uses AF4, unlike PB13/PB14. */
    gpio.Alternate = GPIO_AF4_TIM1;
    gpio.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &gpio);
}

HAL_StatusTypeDef TIM1_ThreePhase_Init(void)
{
    TIM_OC_InitTypeDef oc = {0};
    TIM_BreakDeadTimeConfigTypeDef bd = {0};
    const uint32_t channels[3] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3};
    uint32_t i;
    HAL_StatusTypeDef status;

    if ((htim1.Instance != TIM1) ||
        (HAL_RCC_GetPCLK2Freq() != 160000000UL) ||
        (HAL_RCC_GetHCLKFreq() != 160000000UL) ||
        (TIM1->PSC != 0U) || (TIM1->ARR != TIM1_PWM_PERIOD_TICKS) ||
        ((TIM1->CR1 & TIM_CR1_CKD) != 0U) ||
        ((TIM1->CR1 & TIM_CR1_CMS) != TIM_COUNTERMODE_CENTERALIGNED1) ||
        ((TIM1->CR1 & TIM_CR1_CEN) != 0U) ||
        ((TIM1->BDTR & TIM_BDTR_LOCK) != 0U))
    {
        return HAL_ERROR;
    }

    PhasePinsLow();
    CLEAR_BIT(TIM1->CCER, PHASE_ENABLE_MASK);
    /* Use direct CCER enables, not commutation-event preloading. */
    CLEAR_BIT(TIM1->CR2, TIM_CR2_CCPC);
    s_initialized = 0U;
    tim1_pwm_running = 0U;

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = TIM1_PWM_PERIOD_TICKS / 2U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    for (i = 0U; i < 3U; i++)
    {
        status = HAL_TIM_PWM_ConfigChannel(&htim1, &oc, channels[i]);
        if (status != HAL_OK) return status;
            __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, channels[i]);
    }

    bd.OffStateRunMode = TIM_OSSR_ENABLE;
    bd.OffStateIDLEMode = TIM_OSSI_ENABLE;
    bd.LockLevel = TIM_LOCKLEVEL_OFF;
    bd.DeadTime = TIM1_PWM_DEADTIME_DTG;
    bd.BreakState = TIM_BREAK_DISABLE;
    bd.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    bd.BreakFilter = 0U;
    bd.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
    bd.Break2State = TIM_BREAK2_DISABLE;
    bd.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
    bd.Break2Filter = 0U;
    bd.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
    bd.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    status = HAL_TIMEx_ConfigBreakDeadTime(&htim1, &bd);
    if (status != HAL_OK) return status;

    /* Load initial compares before ADC is armed. Never issue UG at runtime. */
    TIM1->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 |
                       TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4);
    s_initialized = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef TIM1_ThreePhase_Start(void)
{
    if ((s_initialized == 0U) || ((TIM1->CR1 & TIM_CR1_CEN) == 0U) ||
        ((TIM1->CCER & TIM_CCER_CC4E) == 0U)) return HAL_ERROR;
    if (tim1_pwm_running != 0U) return HAL_OK;

    /* All three complementary pairs enabled by one register write.
     * Keep CH4, the timer counter and the ADC trigger running.
     */
    SET_BIT(TIM1->CCER, PHASE_ENABLE_MASK);
    __HAL_TIM_MOE_ENABLE(&htim1);
    PhasePinsAF();
    tim1_pwm_running = 1U;
    return HAL_OK;
}

void TIM1_ThreePhase_Stop(void)
{
    if (htim1.Instance == TIM1)
    {
        CLEAR_BIT(TIM1->CCER, PHASE_ENABLE_MASK);
        PhasePinsLow();
    }
    tim1_pwm_running = 0U;
}

HAL_StatusTypeDef TIM1_ThreePhase_SetCompare(uint16_t u, uint16_t v, uint16_t w)
{
    uint32_t saved_udis;
    if ((s_initialized == 0U) || (u > TIM1_PWM_PERIOD_TICKS) ||
        (v > TIM1_PWM_PERIOD_TICKS) || (w > TIM1_PWM_PERIOD_TICKS)) return HAL_ERROR;
    saved_udis = TIM1->CR1 & TIM_CR1_UDIS;
    /* Prevent an update from loading only part of this three-phase command. */
    SET_BIT(TIM1->CR1, TIM_CR1_UDIS);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, v);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, w);
    if (saved_udis == 0U) CLEAR_BIT(TIM1->CR1, TIM_CR1_UDIS);
    return HAL_OK;
}

volatile TIM1_PWM_Debug_t tim1_pwm_debug;
volatile HAL_StatusTypeDef pwm_compare_status = (HAL_StatusTypeDef)0xFF;
volatile HAL_StatusTypeDef pwm_start_status = (HAL_StatusTypeDef)0xFF;

void TIM1_ThreePhase_DebugRead(void)
{
    tim1_pwm_debug.cr1 = TIM1->CR1;
    tim1_pwm_debug.cr2 = TIM1->CR2;
    tim1_pwm_debug.ccer = TIM1->CCER;
    tim1_pwm_debug.ccmr1 = TIM1->CCMR1;
    tim1_pwm_debug.ccmr2 = TIM1->CCMR2;
    tim1_pwm_debug.bdtr = TIM1->BDTR;
    tim1_pwm_debug.cnt = TIM1->CNT;
    tim1_pwm_debug.arr = TIM1->ARR;
    tim1_pwm_debug.ccr1 = TIM1->CCR1;
    tim1_pwm_debug.ccr2 = TIM1->CCR2;
    tim1_pwm_debug.ccr3 = TIM1->CCR3;
    tim1_pwm_debug.ccr4 = TIM1->CCR4;
    tim1_pwm_debug.gpioa_moder = GPIOA->MODER;
    tim1_pwm_debug.gpioa_afrh = GPIOA->AFR[1];
    tim1_pwm_debug.gpiob_moder = GPIOB->MODER;
    tim1_pwm_debug.gpiob_afrh = GPIOB->AFR[1];
}
