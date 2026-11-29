/*******************************************************************************
* (c) 2021-2026, Infineon Technologies AG, or an affiliate of Infineon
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
#include "MCU.h"
#include "ParamConfig.h"

const uint8_t *Em_Eeprom_Storage[MOTOR_CTRL_NO_OF_MOTOR] = {
        (uint8_t *)(CY_FLASH_BASE + CY_FLASH_SIZE - (srss_0_eeprom_0_PHYSICAL_SIZE))
};

TEMP_SENS_LUT_t Temp_Sens_LUT = {
    .step     = 1.0f / (TEMP_SENS_LUT_WIDTH + 1.0f),            // [%], normalized voltage wrt Vcc
    .step_inv = (TEMP_SENS_LUT_WIDTH + 1.0f),                   // [1/%], inverse normalized voltage
    .val      = {
        109.5f, 85.4f, 71.7f, 62.0f, 54.3f, 47.7f, 41.9f, 36.5f,
        31.4f, 26.3f, 21.2f, 16.0f, 10.2f,  3.7f, -4.3f, -16.1f
    } // [degree C]
};

/* Runtime storage for the per-motor ADC scale factors mcu[].adc_scale_ptr points to. */
static MCU_ADC_SCALE_t mcu_adc_scale[MOTOR_CTRL_NO_OF_MOTOR];

/* MCU handler for peripheral configuration*/
MCU_t mcu[MOTOR_CTRL_NO_OF_MOTOR] = {
    [0] = {
        .adc_scale_ptr  = &mcu_adc_scale[0],
        .isr0_cfg       = { ADC0_ISR0_HW, ADC0_ISR0_NUM, &ADC0_ISR0_config },
        .pwm_cfg        = {
            [0] = { PWM_U_HW, PWM_U_NUM, &PWM_U_config },
            [1] = { PWM_V_HW, PWM_V_NUM, &PWM_V_config },
            [2] = { PWM_W_HW, PWM_W_NUM, &PWM_W_config },
        },
        .sync_isr1_cfg  = { SYNC_ISR1_HW, SYNC_ISR1_NUM, &SYNC_ISR1_config },
        .pwm_pin        = {
            [0] = { PWMUL_PORT, PWMUL_NUM, PWMUL_HSIOM },
            [1] = { PWMUH_PORT, PWMUH_NUM, PWMUH_HSIOM },
            [2] = { PWMVL_PORT, PWMVL_NUM, PWMVL_HSIOM },
            [3] = { PWMVH_PORT, PWMVH_NUM, PWMVH_HSIOM },
            [4] = { PWMWL_PORT, PWMWL_NUM, PWMWL_HSIOM },
            [5] = { PWMWH_PORT, PWMWH_NUM, PWMWH_HSIOM },
        },
        .n_fault        = { N_FAULT_HW_PORT, N_FAULT_HW_NUM, HSIOM_SEL_GPIO },
        .dir_btn        = { N_DIR_PUSHBTN_PORT, N_DIR_PUSHBTN_NUM, HSIOM_SEL_GPIO },
        .dir_led        = { DIR_LED_PORT, DIR_LED_NUM, HSIOM_SEL_GPIO },
        .fault_led      = { FAULT_LED_ALL_PORT, FAULT_LED_ALL_NUM, HSIOM_SEL_GPIO },
        .adc_ch_idx     = {
            ADC_SAMP_IU_CHAN_IDX, ADC_SAMP_IV_CHAN_IDX, ADC_SAMP_IW_CHAN_IDX,
            ADC_SAMP_VBUS_CHAN_IDX, ADC_SAMP_VPOT_CHAN_IDX, ADC_SAMP_TEMP_CHAN_IDX
        },
    }
};

