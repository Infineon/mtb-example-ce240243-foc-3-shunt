/******************************************************************************
* File Name:   MCU.c
*
* Description: This file implements the PSOC Control C3 peripheral configuration
* used for 3 shunt foc algorithm.
*
* Related Document: See README.md
*
*
*******************************************************************************
* (c) 2024-2026, Infineon Technologies AG, or an affiliate of Infineon
* Technologies AG. All rights reserved.
* This software, associated documentation and materials ("Software") is
* owned by Infineon Technologies AG or one of its affiliates ("Infineon")
* and is protected by and subject to worldwide patent protection, worldwide
* copyright laws, and international treaty provisions. Therefore, you may use
* this Software only as provided in the license agreement accompanying the
* software package from which you obtained this Software. If no license
* agreement applies, then any use, reproduction, modification, translation, or
* compilation of this Software is prohibited without the express written
* permission of Infineon.
*
* Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
* IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
* INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
* THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
* SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
* Infineon reserves the right to make changes to the Software without notice.
* You are responsible for properly designing, programming, and testing the
* functionality and safety of your intended application of the Software, as
* well as complying with any legal requirements related to its use. Infineon
* does not guarantee that the Software will be free from intrusion, data theft
* or loss, or other breaches ("Security Breaches"), and Infineon shall have
* no liability arising out of any Security Breaches. Unless otherwise
* explicitly approved by Infineon, the Software may not be used in any
* application where a failure of the Product or any consequences of the use
* thereof can reasonably be expected to result in personal injury.
*******************************************************************************/
#include "HardwareIface.h"
#include "MCU.h"
#include "ParamConfig.h"
#include "mtb_oscilloscope.h"
#include "mtb_oscilloscope_cfg.h"
#include "PgOut.h"

// ADC Configuration Constants
#define ADC_RESOLUTION_BITS       (12U)                          // HPPASS SAR ADC resolution
#define ADC_MAX_VALUE             (1U << ADC_RESOLUTION_BITS)    // 4096 ticks
#define ADC_VOLTAGE_PER_TICK_V    ((CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (float)ADC_MAX_VALUE)
#define CURR_ADC_HALF_POINT_TICKS (0x1<<11)

// Current sensing offset detection
#define CURR_OFF_FAULT_PHASE_U    (0x01U)
#define CURR_OFF_FAULT_PHASE_V    (0x02U)
#define CURR_OFF_FAULT_PHASE_W    (0x04U)
#define CURR_OFF_ALL_FAULT_PHASE  (0x07U)

#if defined(N_DIR_PUSHBTN_ENABLED)
static bool user_btn_prev[MOTOR_CTRL_NO_OF_MOTOR];
static bool user_btn[MOTOR_CTRL_NO_OF_MOTOR];
#endif

/******************************************************************************/
// Disable timer reloads
static inline void MCU_DisableTimerReload(uint8_t motor_id)
{
    TCPWM_GRP_CNT_TR_OUT_SEL(
        mcu[motor_id].sync_isr1_cfg.baseptr,
        TCPWM_GRP_CNT_GET_GRP(mcu[motor_id].sync_isr1_cfg.idx),
        mcu[motor_id].sync_isr1_cfg.idx
    ) = (
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT0, CY_TCPWM_CNT_TRIGGER_ON_DISABLED) |
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT1, CY_TCPWM_CNT_TRIGGER_ON_DISABLED)
    );
}

// Enable timer reloads
static inline void MCU_EnableTimerReload(uint8_t motor_id)
{
    TCPWM_GRP_CNT_TR_OUT_SEL(
        mcu[motor_id].sync_isr1_cfg.baseptr,
        TCPWM_GRP_CNT_GET_GRP(mcu[motor_id].sync_isr1_cfg.idx),
        mcu[motor_id].sync_isr1_cfg.idx
    ) = (
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT0, CY_TCPWM_CNT_TRIGGER_ON_DISABLED) |
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT1, CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH)
    );
}

static inline void MCU_InitChipInfo(uint8_t motor_id)
{
    mc_info.chip_id = Cy_SysLib_GetDevice();
    mc_info.chip_id <<= 16;
    mc_info.chip_id |= Cy_SysLib_GetDeviceRevision();
}


// Temperature sensor calculations
__STATIC_INLINE float MCU_TempSensorCalc(uint8_t motor_id)
{
    // Local result holder
    float result = 0.0f;

#if (ACTIVE_TEMP_SENSOR)  // Active IC
    // Active temperature sensor path
    // result = (adc_scale.temp_ps * SAR_read) - (TEMP_SENSOR_OFFSET / TEMP_SENSOR_SCALE)
    {
        uint16_t sar_result = (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[5u]);
        float scale       = mcu[motor_id].adc_scale_ptr->temp_ps;
        result = (scale * sar_result) - (TEMP_SENSOR_OFFSET / TEMP_SENSOR_SCALE);
    }

#else  // Passive NTC
    // Passive NTC path using LUT
    {
        // Read raw input scaled by adc_scale
        float lut_input = mcu[motor_id].adc_scale_ptr->temp_ps * 
                          (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[5u]);

        // Clamp index to valid LUT range
        uint32_t index = SAT(1U,
                             TEMP_SENS_LUT_WIDTH - 1U,
                             (uint32_t)(lut_input * Temp_Sens_LUT.step_inv));

        // Compute the exact LUT interpolation input
        float input_index = Temp_Sens_LUT.step * (float)index;

        // Linear interpolation between LUT[index-1] and LUT[index]
        float delta_y = Temp_Sens_LUT.val[index] - Temp_Sens_LUT.val[index - 1U];
        float delta_x = Temp_Sens_LUT.step_inv * (lut_input - input_index);
        result = Temp_Sens_LUT.val[index - 1U] + delta_x * delta_y;
    }
#endif

    return result;
}

__STATIC_INLINE void MCU_InitPosInterface(void)
{
#if defined(POSIF_ENC_HW)

    Cy_TCPWM_MOTIF_Enable(POSIF_ENC_HW);
    Cy_TCPWM_MOTIF_Quaddec_Init(POSIF_ENC_HW, &POSIF_ENC_quaddec_config);
    Cy_TCPWM_MOTIF_Quaddec_Output_Config(POSIF_ENC_HW, &POSIF_ENC_quaddec_output_config);
#endif
}

static inline void MCU_InitADCs(uint8_t motor_id)
{
    // HPPASS is a single shared block: start/configure it only once, on the first motor instance
    if (motor_id == MOTOR_CTRL_ID_MOTOR0)
    {
        // Configure ADC modules ...................................................
        cy_rslt_t hppass_init_result = Cy_HPPASS_Init(&pass_0_config);
        (void)hppass_init_result;
        CY_ASSERT(hppass_init_result == CY_RSLT_SUCCESS);

        cy_en_hppass_status_t hppass_start_result = Cy_HPPASS_AC_Start(0U, 1000U); //Start HPPASS Module
        (void)hppass_start_result;
        CY_ASSERT(hppass_start_result == CY_HPPASS_SUCCESS);
    }

    // ADC conversion coefficients .............................................
    float cs_gain = motor[motor_id].params_ptr->sys.analog.shunt.opamp_gain;

    if(motor[motor_id].params_ptr->sys.analog.cs_meas_type == Active_Sensor)
    {
      mcu[motor_id].adc_scale_ptr->i_uvw = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (ADC_MAX_VALUE * motor[motor_id].params_ptr->sys.analog.shunt.current_sensitivity * cs_gain); // [A/ticks]
    }
    else
    {
      mcu[motor_id].adc_scale_ptr->i_uvw = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (ADC_MAX_VALUE * motor[motor_id].params_ptr->sys.analog.shunt.res * cs_gain); // [A/ticks]
    }


    mcu[motor_id].adc_scale_ptr->v_uvw = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (ADC_MAX_VALUE * motor[motor_id].params_ptr->sys.analog.volt.vuvw_adc_scale); // [V/ticks]
    mcu[motor_id].adc_scale_ptr->v_dc = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (ADC_MAX_VALUE * motor[motor_id].params_ptr->sys.analog.volt.vdc_adc_scale); // [V/ticks]
    mcu[motor_id].adc_scale_ptr->v_pot = 1.0f / ADC_MAX_VALUE; // [%/ticks]
#if (ACTIVE_TEMP_SENSOR)
    mcu[motor_id].adc_scale_ptr->temp_ps = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (ADC_MAX_VALUE * TEMP_SENSOR_SCALE); // [Celsius/ticks]
#else // passive NTC
    mcu[motor_id].adc_scale_ptr->temp_ps = 1.0f / ADC_MAX_VALUE; // [1/ticks], normalized voltage wrt Vcc
#endif  
}

static inline void MCU_InitTimers(uint8_t motor_id)
{
#if defined (EXE_TIMER_ENABLED)
    // Init Execution time capture timer
    Cy_TCPWM_Counter_Init(EXE_TIMER_HW, EXE_TIMER_NUM, &EXE_TIMER_config);
#endif

    // Clock frequencies .......................................................
    mcu[motor_id].clk.tcpwm = Cy_SysClk_PeriPclkGetFrequency(
        (en_clk_dst_t)CLK_TCPWM_GRP_NUM, CY_SYSCLK_DIV_8_BIT, CLK_TCPWM_NUM); // [Hz]
    mcu[motor_id].clk.hall  = Cy_SysClk_PeriPclkGetFrequency(
        (en_clk_dst_t)CLK_HALL_GRP_NUM,  CY_SYSCLK_DIV_8_BIT, CLK_HALL_NUM);  // [Hz]

    // Timer calculations ......................................................
    mcu[motor_id].pwm.count           = 0U;
    mcu[motor_id].pwm.period          = ((uint32_t)(mcu[motor_id].clk.tcpwm * motor[motor_id].params_ptr->sys.samp.tpwm)) & 
                                   (~((uint32_t)(0x1))); // must be even
    mcu[motor_id].pwm.duty_cycle_coeff = (float)(mcu[motor_id].pwm.period >> 1);
    mcu[motor_id].pwm.deadtime = ((uint32_t)(mcu[motor_id].clk.tcpwm * motor[motor_id].params_ptr->sys.samp.deadtime));

    mcu[motor_id].isr0.count            = 0U;
    mcu[motor_id].isr0.period           = mcu[motor_id].pwm.period * motor[motor_id].params_ptr->sys.samp.fpwm_fs0_ratio;
    mcu[motor_id].isr0.duty_cycle_coeff = (float)(mcu[motor_id].isr0.period);

    mcu[motor_id].isr1.count            = 0U;
    mcu[motor_id].isr1.period           = mcu[motor_id].isr0.period * motor[motor_id].params_ptr->sys.samp.fs0_fs1_ratio;
    mcu[motor_id].isr1.duty_cycle_coeff = (float)(mcu[motor_id].isr1.period);

    mcu[motor_id].isr0_exe.sec_per_tick  = (1.0f / mcu[motor_id].clk.tcpwm); // [sec/ticks]
    mcu[motor_id].isr0_exe.inv_max_time  = motor[motor_id].params_ptr->sys.samp.fs0; // [1/sec]
    mcu[motor_id].isr1_exe.sec_per_tick  = (1.0f / mcu[motor_id].clk.tcpwm); // [sec/ticks]
    mcu[motor_id].isr1_exe.inv_max_time  = motor[motor_id].params_ptr->sys.samp.fs1; // [1/sec]

    // Configure timers (TCPWMs) .............................................

    uint32_t cc0 = (mcu[motor_id].pwm.period >> 1);

    // Initialize and configure ISR PWM timers
    Cy_TCPWM_PWM_Init(mcu[motor_id].isr0_cfg.baseptr, mcu[motor_id].isr0_cfg.idx, mcu[motor_id].isr0_cfg.cfg);

    Cy_TCPWM_PWM_SetPeriod0(mcu[motor_id].isr0_cfg.baseptr, mcu[motor_id].isr0_cfg.idx, mcu[motor_id].isr0.period - 1U); // Sawtooth carrier

    Cy_TCPWM_PWM_SetCompare0Val(mcu[motor_id].isr0_cfg.baseptr, mcu[motor_id].isr0_cfg.idx, cc0); // Read ADCs at mid lower-switches' on-time

    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].isr0_cfg.baseptr, mcu[motor_id].isr0_cfg.idx, cc0); // Read ADCs at mid lower-switches' on-time

    // Initialize and configure PWM carriers for U, V, W
    Cy_TCPWM_PWM_Init(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm_cfg[0].cfg);
    Cy_TCPWM_PWM_SetPeriod0(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.period >> 1); // Triangle carrier
    Cy_TCPWM_PWM_SetCompare0Val(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.period >> 2); // Start with 50% duty
    Cy_TCPWM_PWM_SetCompare1Val(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.period >> 2); // Start with 50% duty
    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.period >> 2); // 50%
    Cy_TCPWM_PWM_SetCompare1BufVal(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.period >> 2); // 50%
    
    Cy_TCPWM_PWM_PWMDeadTime(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeN(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuff(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuffN(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    
    Cy_TCPWM_PWM_Init(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm_cfg[1].cfg);
    Cy_TCPWM_PWM_SetPeriod0(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.period >> 1); // Triangle carrier
    Cy_TCPWM_PWM_SetCompare0Val(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.period >> 2); // Start with 50% duty
    Cy_TCPWM_PWM_SetCompare1Val(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.period >> 2); // Start with 50% duty
    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.period >> 2); // 50%
    Cy_TCPWM_PWM_SetCompare1BufVal(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.period >> 2); // 50%

    Cy_TCPWM_PWM_PWMDeadTime(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeN(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuff(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuffN(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, mcu[motor_id].pwm.deadtime); // set dead time value

    Cy_TCPWM_PWM_Init(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm_cfg[2].cfg);
    Cy_TCPWM_PWM_SetPeriod0(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.period >> 1); // Triangle carrier
    Cy_TCPWM_PWM_SetCompare0Val(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.period >> 2); // Start with 50% duty
    Cy_TCPWM_PWM_SetCompare1Val(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.period >> 2); // Start with 50% duty
    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.period >> 2); // 50%
    Cy_TCPWM_PWM_SetCompare1BufVal(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.period >> 2); // 50%
    
    Cy_TCPWM_PWM_PWMDeadTime(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeN(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuff(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuffN(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, mcu[motor_id].pwm.deadtime); // set dead time value

    // ISR1 synchronization
    cc0 = mcu[motor_id].isr1.period - 1U;
    Cy_TCPWM_PWM_Init(mcu[motor_id].sync_isr1_cfg.baseptr, mcu[motor_id].sync_isr1_cfg.idx, mcu[motor_id].sync_isr1_cfg.cfg);
    Cy_TCPWM_PWM_SetPeriod0(mcu[motor_id].sync_isr1_cfg.baseptr, mcu[motor_id].sync_isr1_cfg.idx, mcu[motor_id].isr1.period - 1U); // Sawtooth carrier
    Cy_TCPWM_PWM_SetCompare0Val(mcu[motor_id].sync_isr1_cfg.baseptr, mcu[motor_id].sync_isr1_cfg.idx, cc0);

    // Link sensor interface
    motor[motor_id].sensor_iface_ptr->uvw_idx = &motor[motor_id].ctrl_ptr->volt_mod.uvw_idx;
}

/******************************************************************************/
void MCU_RunISR0(uint8_t motor_id)
{

#if defined (EXE_TIMER_ENABLED)
    MCU_StartTimeCap(&mcu[motor_id].isr0_exe);
#endif   

    // Read and scale current samples (current-sense polarity applied once to the scale factor)
    const float i_scale = mcu[motor_id].adc_scale_ptr->i_uvw * motor[motor_id].params_ptr->sys.analog.shunt.current_sense_polarity;

    motor[motor_id].sensor_iface_ptr->i_samp_0.raw =
        i_scale * (CURR_ADC_HALF_POINT_TICKS - (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[0u]));

    motor[motor_id].sensor_iface_ptr->i_samp_1.raw =
        i_scale * (CURR_ADC_HALF_POINT_TICKS - (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[1u]));
        
    motor[motor_id].sensor_iface_ptr->i_samp_2.raw =
        i_scale * (CURR_ADC_HALF_POINT_TICKS - (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[2u]));

    // Read voltage and potentiometer
    motor[motor_id].sensor_iface_ptr->v_dc.raw =
        mcu[motor_id].adc_scale_ptr->v_dc * (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[3u]);

    motor[motor_id].sensor_iface_ptr->pot.raw = 
        mcu[motor_id].adc_scale_ptr->v_pot * (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(mcu[motor_id].adc_ch_idx[4u]);

    // Run the ISR state machine
    STATE_MACHINE_RunISR0(&motor[motor_id]);

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)
    PgOut_Run();
#endif

    // UVW command adjustment and PWM duty cycles
    UVW_t d_uvw_cmd_adj = (UVW_t){
        .w = motor[motor_id].vars_ptr->d_uvw_cmd.w,
        .v = motor[motor_id].vars_ptr->d_uvw_cmd.v,
        .u = motor[motor_id].vars_ptr->d_uvw_cmd.u
    };

    uint32_t pwm_u_cc = (uint32_t)(mcu[motor_id].pwm.duty_cycle_coeff * d_uvw_cmd_adj.u);
    uint32_t pwm_v_cc = (uint32_t)(mcu[motor_id].pwm.duty_cycle_coeff * d_uvw_cmd_adj.v);
    uint32_t pwm_w_cc = (uint32_t)(mcu[motor_id].pwm.duty_cycle_coeff * d_uvw_cmd_adj.w);

    // Apply PWM compare values
    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, pwm_u_cc);
    Cy_TCPWM_PWM_SetCompare1BufVal(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx, pwm_u_cc);

    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, pwm_v_cc);
    Cy_TCPWM_PWM_SetCompare1BufVal(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx, pwm_v_cc);

    Cy_TCPWM_PWM_SetCompare0BufVal(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, pwm_w_cc);
    Cy_TCPWM_PWM_SetCompare1BufVal(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx, pwm_w_cc);

#if MTB_OSCILLOSCOPE_MAX_CH > 0 /*if scope is enabled*/
    mtb_oscilloscope_sampling();
#endif

#if defined (EXE_TIMER_ENABLED)
    MCU_StopTimeCap(&mcu[motor_id].isr0_exe);
#endif
}

void MCU_RunISR1(uint8_t motor_id)
{
#if defined (EXE_TIMER_ENABLED)
    MCU_StartTimeCap(&mcu[motor_id].isr1_exe);
#endif

    // First run: disable timer reload
    if (mcu[motor_id].isr1.count++ == 1U)
    {
        MCU_DisableTimerReload(motor_id);
    }

    // Read sensors
    motor[motor_id].sensor_iface_ptr->temp_ps.raw = MCU_TempSensorCalc(motor_id);

    // using simple gate drivers
    motor[motor_id].sensor_iface_ptr->digital.fault =
        !Cy_GPIO_Read(mcu[motor_id].n_fault.port, mcu[motor_id].n_fault.pinNum);
    motor[motor_id].faults_ptr->flags.hw.cs_ocp =
        motor[motor_id].sensor_iface_ptr->digital.fault ? 0b111 : 0b000; // hw faults only cover over-current without SGD

    // Direction switch
#if defined(N_DIR_PUSHBTN_ENABLED) // push-button direction control
    user_btn_prev[motor_id] = user_btn[motor_id];
    user_btn[motor_id] = Cy_GPIO_Read(mcu[motor_id].dir_btn.port, mcu[motor_id].dir_btn.pinNum);

    motor[motor_id].sensor_iface_ptr->digital.dir =
        FALL_EDGE(user_btn_prev[motor_id], user_btn[motor_id])
            ? !motor[motor_id].sensor_iface_ptr->digital.dir
            : motor[motor_id].sensor_iface_ptr->digital.dir; // toggle switch
#endif

    // Direction LED
#if defined(DIR_LED_ENABLED)
    Cy_GPIO_Write(mcu[motor_id].dir_led.port, mcu[motor_id].dir_led.pinNum,
                  motor[motor_id].sensor_iface_ptr->digital.dir ? CYBSP_LED_STATE_ON : CYBSP_LED_STATE_OFF);
#endif

    // Brake switch
#if defined(N_BRK_SWITCH_PORT)
    motor[motor_id].sensor_iface_ptr->digital.brk =
        !Cy_GPIO_Read(N_BRK_SWITCH_PORT, N_BRK_SWITCH_NUM);
#else
    motor[motor_id].sensor_iface_ptr->digital.brk = 0x0; // no brake switch
#endif

    // Control ISR1
    STATE_MACHINE_RunISR1(&motor[motor_id]);

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)
    PgOut_UpdateState();
#endif

// SW fault LED
#if defined(FAULT_LED_ALL_ENABLED) // one LED for all faults
    Cy_GPIO_Write(mcu[motor_id].fault_led.port, mcu[motor_id].fault_led.pinNum,
                  (motor[motor_id].faults_ptr->flags_latched.all != 0U) ? CYBSP_LED_STATE_ON : CYBSP_LED_STATE_OFF);
#endif

#if defined (EXE_TIMER_ENABLED)
    MCU_StopTimeCap(&mcu[motor_id].isr1_exe);
    //Process the execution time calculation
    MCU_ProcessTimeCapISR1(&mcu[motor_id].isr0_exe);
    MCU_ProcessTimeCapISR1(&mcu[motor_id].isr1_exe);
#endif

#if (CPU_LOAD_CALC_ENABLED)
    StopWatchRun(&mcu[motor_id].cpu_calc.timer);  /* Advance CPU load measurement timer (tick every ts1) */
#endif

}

/******************************************************************************/
void MCU_Init(uint8_t motor_id)
{
    MCU_InitChipInfo(motor_id);
    MCU_InitInterrupts(motor_id);
    MCU_InitADCs(motor_id);
    MCU_InitTimers(motor_id);
    MCU_InitPosInterface();
    
#if MTB_OSCILLOSCOPE_MAX_CH > 0 /*if scope is enabled*/
    mtb_oscilloscope_init((uint32_t)motor[motor_id].params_ptr->sys.samp.fs0);
#endif

    // Initial direction: positive
    motor[motor_id].sensor_iface_ptr->digital.dir = true;

#if defined(N_DIR_PUSHBTN_ENABLED)
    user_btn[motor_id] = Cy_GPIO_Read(mcu[motor_id].dir_btn.port, mcu[motor_id].dir_btn.pinNum);
    user_btn_prev[motor_id] = user_btn[motor_id];
#endif

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)
    PgOut_Init();
#endif
}

// Global (core-level) critical section shared by all motor instances; state is kept in
// motor 0's slot since motor 0 always exists (MOTOR_CTRL_MOTOR0_ENABLED is always true).
void MCU_EnterCriticalSection(void)
{
   mcu[MOTOR_CTRL_ID_MOTOR0].interrupt.state = Cy_SysLib_EnterCriticalSection();
}

void MCU_ExitCriticalSection(void)
{
    Cy_SysLib_ExitCriticalSection(mcu[MOTOR_CTRL_ID_MOTOR0].interrupt.state);
}

/**
 * @brief  Calculates and updates the CPU load periodically (called from the main loop idle task).
 *
 * cpu_load = (busy-wait elapsed - idle baseline) / busy-wait elapsed, stored in mcu[0].cpu_calc.cpu_load.
 */
// Global CPU-load metric (one main-loop call, not per motor); measured against motor 0's
// ISR1 rate since motor 0 always exists (MOTOR_CTRL_MOTOR0_ENABLED is always true).
void MCU_CPULoadCalc(void)
{
    TIMER_t *timer_ptr = &mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.timer;

    StopWatchInit(timer_ptr, CPU_LOAD_CALC_TIMEOUT, motor[MOTOR_CTRL_ID_MOTOR0].params_ptr->sys.samp.ts1);
    StopWatchReset(timer_ptr);

    Cy_SysLib_Delay((uint32_t)(CPU_LOAD_CALC_IDLE_TASKTIME * 1000U));
    float end_time = StopWatchGetTime(timer_ptr);

    if (StopWatchIsDone(timer_ptr))
    {   mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load = 1.0f; }
    else if (end_time <= 0.0f)
    {   mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load = 0.0f; } /* guard: no ticks counted yet */
    else
    {
        mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load = (end_time - (CPU_LOAD_CALC_IDLE_TASKTIME + CPU_LOAD_CALC_IDLE_TASKOVERHEAD)) / end_time;
        /* Clamp to [0.0, 1.0] - tick resolution can cause small negative values */
        if (mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load < 0.0f) { mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load = 0.0f; }
        if (mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load > 1.0f) { mcu[MOTOR_CTRL_ID_MOTOR0].cpu_calc.cpu_load = 1.0f; }
    }
}

// High-Z enter and exit functions
static inline void MCU_RestartKilledPWMs(uint8_t motor_id)
{
    // Restart PWM counters if stopped by kill (counter not running), otherwise a fault leaves the
    // drive unable to restart PWM output until the board is reset.
    if (!(Cy_TCPWM_PWM_GetStatus(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx) & CY_TCPWM_PWM_STATUS_COUNTER_RUNNING))
    {
        Cy_TCPWM_PWM_Disable(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx);
        Cy_TCPWM_PWM_Disable(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx);
        Cy_TCPWM_PWM_Disable(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx);
        Cy_TCPWM_PWM_Enable(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx);
        Cy_TCPWM_PWM_Enable(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx);
        Cy_TCPWM_PWM_Enable(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx);

        // Re-enable reload trigger so next SYNC_ISR1 overflow starts all PWMs in sync
        mcu[motor_id].isr1.count = 0U;
        MCU_EnableTimerReload(motor_id);
    }
}

void MCU_GateDriverEnterHighZ(uint8_t motor_id)
{
    MCU_RestartKilledPWMs(motor_id);

    for(uint8_t i=0; i<6U; i++)
    {
        Cy_GPIO_Clr(mcu[motor_id].pwm_pin[i].port, mcu[motor_id].pwm_pin[i].pinNum);
        Cy_GPIO_SetHSIOM(mcu[motor_id].pwm_pin[i].port, mcu[motor_id].pwm_pin[i].pinNum, HSIOM_SEL_GPIO);

    }
}

void MCU_GateDriverExitHighZ(uint8_t motor_id)
{
    MCU_RestartKilledPWMs(motor_id);

    for(uint8_t i=0; i<6U; i++)
    {
        Cy_GPIO_SetHSIOM(mcu[motor_id].pwm_pin[i].port, mcu[motor_id].pwm_pin[i].pinNum, mcu[motor_id].pwm_pin[i].hsiom);
    }
}

void MCU_StartPeripherals(uint8_t motor_id)
{
    // Enter critical section to avoid ISR interference during peripheral setup
    MCU_EnterCriticalSection();
    
#if defined (EXE_TIMER_ENABLED)
    //Start Execution time capture timer
    Cy_TCPWM_Counter_Enable(EXE_TIMER_HW, EXE_TIMER_NUM);
    Cy_TCPWM_TriggerStart_Single(EXE_TIMER_HW, EXE_TIMER_NUM);   
#endif

    // Enable interrupts
    NVIC_EnableIRQ(mcu[motor_id].interrupt.nvic_adc0_isr0);
    NVIC_EnableIRQ(mcu[motor_id].interrupt.nvic_sync_isr1);

    // Enable PWM modules
    Cy_TCPWM_PWM_Enable(mcu[motor_id].isr0_cfg.baseptr, mcu[motor_id].isr0_cfg.idx);
    Cy_TCPWM_PWM_Enable(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx);
    Cy_TCPWM_PWM_Enable(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx);
    Cy_TCPWM_PWM_Enable(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx);
    Cy_TCPWM_PWM_Enable(mcu[motor_id].sync_isr1_cfg.baseptr, mcu[motor_id].sync_isr1_cfg.idx);

    // Timer reload and start
    MCU_EnableTimerReload(motor_id);
    Cy_TCPWM_TriggerStart_Single(mcu[motor_id].sync_isr1_cfg.baseptr, mcu[motor_id].sync_isr1_cfg.idx); // Start PWM_U, PWM_V, PWM_W, ADC0_ISR0

    // Exit critical section
    MCU_ExitCriticalSection();
}

void MCU_StopPeripherals(uint8_t motor_id)
{
    // Enter critical section to safely disable peripherals
    MCU_EnterCriticalSection();

    // Disable PWM modules in reverse order
    Cy_TCPWM_PWM_Disable(mcu[motor_id].sync_isr1_cfg.baseptr, mcu[motor_id].sync_isr1_cfg.idx);
    Cy_TCPWM_PWM_Disable(mcu[motor_id].pwm_cfg[2].baseptr, mcu[motor_id].pwm_cfg[2].idx);
    Cy_TCPWM_PWM_Disable(mcu[motor_id].pwm_cfg[1].baseptr, mcu[motor_id].pwm_cfg[1].idx);
    Cy_TCPWM_PWM_Disable(mcu[motor_id].pwm_cfg[0].baseptr, mcu[motor_id].pwm_cfg[0].idx);
    Cy_TCPWM_PWM_Disable(mcu[motor_id].isr0_cfg.baseptr, mcu[motor_id].isr0_cfg.idx);

    // Disable interrupts
    NVIC_DisableIRQ(mcu[motor_id].interrupt.nvic_sync_isr1);
    NVIC_DisableIRQ(mcu[motor_id].interrupt.nvic_adc0_isr0);

#if defined (EXE_TIMER_ENABLED)    
    // Disable Execution time capture timer
    Cy_TCPWM_Counter_Disable(EXE_TIMER_HW, EXE_TIMER_NUM);
#endif    
    // Exit critical section
    MCU_ExitCriticalSection();
}


bool MCU_ArePhaseVoltagesMeasured(uint8_t motor_id)
{
    return false;
}

__STATIC_INLINE void MCU_FlashInit(uint8_t motor_id)
{
    // EEPROM Emulator configuration
    mcu[motor_id].eeprom.config.eepromSize         = srss_0_eeprom_0_SIZE;
    mcu[motor_id].eeprom.config.simpleMode         = srss_0_eeprom_0_SIMPLEMODE;
    mcu[motor_id].eeprom.config.wearLevelingFactor = srss_0_eeprom_0_WEARLEVELING_FACTOR;
    mcu[motor_id].eeprom.config.redundantCopy      = srss_0_eeprom_0_REDUNDANT_COPY;
    mcu[motor_id].eeprom.config.blockingWrite      = srss_0_eeprom_0_BLOCKINGMODE;
    mcu[motor_id].eeprom.config.userFlashStartAddr = (uint32_t)Em_Eeprom_Storage[motor_id];

    // Initialize EEPROM emulator
    mcu[motor_id].eeprom.status = Cy_Em_EEPROM_Init(&mcu[motor_id].eeprom.config, &mcu[motor_id].eeprom.context);

    // Mark initialization as complete
    mcu[motor_id].eeprom.init_done = true;
}

bool MCU_FlashRead(uint8_t motor_id, PARAMS_ID_t id, PARAMS_t* ram_data)
{
    // Ensure EEPROM is initialized
    if (!mcu[motor_id].eeprom.init_done)
    {
        MCU_FlashInit(motor_id);
    }

    // Check initialization/status
    if (CY_EM_EEPROM_SUCCESS != mcu[motor_id].eeprom.status)
    {
        return false;
    }

    // Read the RAM data from EEPROM
    mcu[motor_id].eeprom.status = Cy_Em_EEPROM_Read(
        0u,
        ram_data,
        sizeof(PARAMS_t),
        &mcu[motor_id].eeprom.context
    );

    if (CY_EM_EEPROM_SUCCESS != mcu[motor_id].eeprom.status)
    {
        return false;
    }

    // Validate the read data against the requested ID
    if (ram_data->id.code       != id.code  ||
        ram_data->id.build_config != id.build_config ||
        ram_data->id.ver          != id.ver)
    {
        return false;
    }

    return true;
}

bool MCU_FlashWrite(uint8_t motor_id, PARAMS_t* ram_data)
{
    // Ensure EEPROM is initialized
    if (!mcu[motor_id].eeprom.init_done)
    {
        MCU_FlashInit(motor_id);
    }

    // Verify initialization/status
    if (CY_EM_EEPROM_SUCCESS != mcu[motor_id].eeprom.status)
    {
        return false;
    }

    // Enter critical section before flash update
    MCU_EnterCriticalSection();

    // Write to EEPROM
    mcu[motor_id].eeprom.status = Cy_Em_EEPROM_Write(
        0U,
        ram_data,
        sizeof(PARAMS_t),
        &mcu[motor_id].eeprom.context
    );

    // Exit critical section
    MCU_ExitCriticalSection();

    // Check write result
    if (CY_EM_EEPROM_SUCCESS != mcu[motor_id].eeprom.status)
    {
        return false;
    }

    return true;
}

#if defined (EXE_TIMER_ENABLED)
void MCU_StartTimeCap(MCU_TIME_CAP_t* time_cap)
{
    // Initialize start counter from hardware timer
    time_cap->start = (int32_t)(Cy_TCPWM_Counter_GetCounter(EXE_TIMER_HW, EXE_TIMER_NUM));
}

void MCU_StopTimeCap(MCU_TIME_CAP_t* time_cap)
{
    // Capture stop counter and compute raw duration in ticks
    time_cap->stop = (int32_t)(Cy_TCPWM_Counter_GetCounter(EXE_TIMER_HW, EXE_TIMER_NUM));
    time_cap->duration_ticks = time_cap->stop - time_cap->start;
}

void MCU_ProcessTimeCapISR1(MCU_TIME_CAP_t* time_cap)
{
    // Convert ticks to seconds and compute utilization
    time_cap->duration_sec = ((float)(time_cap->duration_ticks)) * (time_cap->sec_per_tick);
    time_cap->util = time_cap->duration_sec * time_cap->inv_max_time;
}

#endif
