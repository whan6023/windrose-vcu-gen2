/**
 * @file    vdc_hal_io.c
 * @brief   TC297B BSW Hardware I/O Adapter (Real BSW on target, deterministic HIL bank on host)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_hal_io.h"
#include <string.h>

#ifdef VDC_TARGET_TC297B_BSW
#include "Abstraction_ADC.h"
#include "Abstraction_DI.h"
#include "Abstraction_HLSO.h"
#include "Abstraction_OPWM.h"
#include "Abstraction_IPWM.h"
#include "Abstraction_Power.h"

static const ABS_ADC_Channel_t k_adc_map[VDC_HAL_ADC_CHANNELS] = {
    ABS_ADC_AI_KEYON, ABS_ADC_1,  ABS_ADC_2,  ABS_ADC_3,  ABS_ADC_4,  ABS_ADC_5,
    ABS_ADC_6,        ABS_ADC_9,  ABS_ADC_10, ABS_ADC_11, ABS_ADC_12, ABS_ADC_13,
    ABS_ADC_14,       ABS_ADC_15, ABS_ADC_16, ABS_ADC_17, ABS_ADC_18, ABS_ADC_19,
    ABS_ADC_20,       ABS_ADC_21, ABS_ADC_22, ABS_ADC_23, ABS_ADC_24, ABS_ADC_28
};

static const ABS_DI_Channel_t k_di_map[VDC_HAL_DI_CHANNELS] = {
    ABS_DI_WAKE1, ABS_DI_WAKE2, ABS_DI_WAKE3, ABS_DI01,
    ABS_DI02,     ABS_DI03,     ABS_DI04,     ABS_DI07,
    ABS_DI08,     ABS_DI09,     ABS_DI13,     ABS_DI14,
    ABS_DI15,     ABS_DI16,     ABS_DI19,     ABS_DI20
};

static const ABS_IPWM_Channel_t k_ipwm_map[VDC_HAL_IPWM_CHANNELS] = {
    ABS_SPEED1, ABS_SPEED2, ABS_SPEED3, ABS_SPEED4
};

static const HLSO_Channel_t k_hlso_map[VDC_HAL_HLSO_CHANNELS] = {
    LSO01, LSO02, LSO11, HSO03, HSO07, HSO08, HSO09, HSO10
};

static const ABS_OPWM_Channel_t k_opwm_map[VDC_HAL_OPWM_CHANNELS] = {
    OPWM_HSO01, OPWM_HSO02, OPWM_HSO05, OPWM_HSO06,
    OPWM_LSO01, OPWM_LSO02, OPWM_LSO03, OPWM_LSO04
};

static const ABS_Power_Channel_t k_pwr_map[VDC_HAL_PWR_CHANNELS] = {
    ABS_Power_PWR5V3, ABS_Power_PWR5V4, ABS_Power_PWR5V5, ABS_Power_PWR5V6
};
#endif /* VDC_TARGET_TC297B_BSW */

static vdc_hal_in_t  g_hal_in_shadow;
static vdc_hal_out_t g_hal_out_shadow;

void vdc_hal_io_init(void)
{
    (void)memset(&g_hal_in_shadow, 0, sizeof(g_hal_in_shadow));
    (void)memset(&g_hal_out_shadow, 0, sizeof(g_hal_out_shadow));

#ifdef VDC_TARGET_TC297B_BSW
    {
        uint32_t i;
        /* Match factory ASW_IO_Init.c & LegacyGen1_12_15_VDC_V1_1_03L_GLB_BW_initialize */
        for (i = 0U; i < (uint32_t)VDC_HAL_OPWM_CHANNELS; i++) {
            F_Abstr_OPWM_InitChannel(k_opwm_map[i], 1U, 1U, 0U);
        }
        for (i = 0U; i < (uint32_t)VDC_HAL_PWR_CHANNELS; i++) {
            (void)F_Abstr_Power_Turn(k_pwr_map[i], 1U);
            g_hal_out_shadow.power_turn_cmd[i] = true;
        }
    }
#endif
}

void vdc_hal_io_read_all(vdc_hal_in_t *in)
{
    uint32_t i;
    if (in == NULL) {
        return;
    }
#ifdef VDC_TARGET_TC297B_BSW
    for (i = 0U; i < (uint32_t)VDC_HAL_ADC_CHANNELS; i++) {
        uint16_t raw = F_Abstr_ADC_GetValue(k_adc_map[i]);
        if (raw > 4095U) {
            raw = 4095U;
        }
        g_hal_in_shadow.adc_raw[i] = raw;
        in->adc_raw[i] = raw;
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_DI_CHANNELS; i++) {
        bool v = (F_Abstr_DI_GetValue(k_di_map[i]) != 0U);
        g_hal_in_shadow.di_state[i] = v;
        in->di_state[i] = v;
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_IPWM_CHANNELS; i++) {
        uint32_t per = 0U;
        uint32_t duty = 0U;
        F_Abstr_IPWM_GetWF(k_ipwm_map[i], &per, &duty);
        g_hal_in_shadow.ipwm_period[i]   = per;
        g_hal_in_shadow.ipwm_duty_x10[i] = duty;
        in->ipwm_period[i]               = per;
        in->ipwm_duty_x10[i]             = duty;
    }
#else
    for (i = 0U; i < (uint32_t)VDC_HAL_ADC_CHANNELS; i++) {
        in->adc_raw[i] = g_hal_in_shadow.adc_raw[i];
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_DI_CHANNELS; i++) {
        in->di_state[i] = g_hal_in_shadow.di_state[i];
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_IPWM_CHANNELS; i++) {
        in->ipwm_period[i]   = g_hal_in_shadow.ipwm_period[i];
        in->ipwm_duty_x10[i] = g_hal_in_shadow.ipwm_duty_x10[i];
    }
#endif
}

void vdc_hal_io_write_all(const vdc_hal_out_t *out)
{
    uint32_t i;
    if (out == NULL) {
        return;
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_HLSO_CHANNELS; i++) {
        g_hal_out_shadow.hlso_cmd[i] = out->hlso_cmd[i];
#ifdef VDC_TARGET_TC297B_BSW
        F_Abstr_HLSO_SwitchSet(k_hlso_map[i], out->hlso_cmd[i] ? 1U : 0U);
#endif
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_OPWM_CHANNELS; i++) {
        uint16_t duty = (out->opwm_duty_x10[i] > 1000U) ? 1000U : out->opwm_duty_x10[i];
        uint16_t freq = out->opwm_freq_hz[i];
        g_hal_out_shadow.opwm_freq_hz[i]  = freq;
        g_hal_out_shadow.opwm_duty_x10[i] = duty;
#ifdef VDC_TARGET_TC297B_BSW
        /* BSW F_Abstr_OPWM_Set uses 0..10000 for 0..100.00% (factory multiplies pct by 100U) */
        F_Abstr_OPWM_Set(k_opwm_map[i], (uint32_t)freq, (uint32_t)duty * 10UL);
#endif
    }
    for (i = 0U; i < (uint32_t)VDC_HAL_PWR_CHANNELS; i++) {
        g_hal_out_shadow.power_turn_cmd[i] = out->power_turn_cmd[i];
#ifdef VDC_TARGET_TC297B_BSW
        (void)F_Abstr_Power_Turn(k_pwr_map[i], out->power_turn_cmd[i] ? 1U : 0U);
#endif
    }
}

float vdc_hal_adc_to_key_volts(uint16_t raw_counts)
{
    uint16_t c = (raw_counts > 4095U) ? 4095U : raw_counts;
    return (float)c * VDC_HAL_AD2VOLT_KEY_K30;
}

float vdc_hal_adc_to_5v_mv(uint16_t raw_counts)
{
    uint16_t c = (raw_counts > 4095U) ? 4095U : raw_counts;
    return ((float)c * VDC_HAL_ADC_VREF_MV) / VDC_HAL_ADC_MAX_COUNTS;
}

float vdc_hal_adc_to_air_kpa(uint16_t raw_counts)
{
    /* Standard ratiometric 0.5V..4.5V -> 0..1200 kPa air pressure transducer (410..3686 counts) */
    float mv = vdc_hal_adc_to_5v_mv(raw_counts);
    if (mv <= 500.0f) {
        return 0.0f;
    }
    if (mv >= 4500.0f) {
        return 1200.0f;
    }
    return ((mv - 500.0f) / 4000.0f) * 1200.0f;
}

bool vdc_hal_ipwm_hvil_closed(uint32_t period, uint32_t duty_x10)
{
    /* Valid HVIL PWM return: non-zero frequency/period and duty within 20.0%..80.0% */
    return (period > 0UL) && (duty_x10 >= 200UL) && (duty_x10 <= 800UL);
}

void vdc_hal_sim_set_adc_raw(vdc_adc_ch_t ch, uint16_t raw_counts)
{
    if (ch < VDC_HAL_ADC_CHANNELS) {
        g_hal_in_shadow.adc_raw[ch] = (raw_counts > 4095U) ? 4095U : raw_counts;
    }
}

void vdc_hal_sim_set_adc_mv(vdc_adc_ch_t ch, float mv)
{
    if (ch < VDC_HAL_ADC_CHANNELS) {
        float clamped = vdc_clamp_f32(mv, 0.0f, VDC_HAL_ADC_VREF_MV);
        uint16_t raw = (uint16_t)((clamped * VDC_HAL_ADC_MAX_COUNTS) / VDC_HAL_ADC_VREF_MV + 0.5f);
        g_hal_in_shadow.adc_raw[ch] = (raw > 4095U) ? 4095U : raw;
    }
}

void vdc_hal_sim_set_di(vdc_di_ch_t ch, bool state)
{
    if (ch < VDC_HAL_DI_CHANNELS) {
        g_hal_in_shadow.di_state[ch] = state;
    }
}

void vdc_hal_sim_set_ipwm(vdc_ipwm_ch_t ch, uint32_t period, uint32_t duty_x10)
{
    if (ch < VDC_HAL_IPWM_CHANNELS) {
        g_hal_in_shadow.ipwm_period[ch]   = period;
        g_hal_in_shadow.ipwm_duty_x10[ch] = duty_x10;
    }
}

void vdc_hal_sim_get_out(vdc_hal_out_t *out)
{
    if (out != NULL) {
        *out = g_hal_out_shadow;
    }
}
