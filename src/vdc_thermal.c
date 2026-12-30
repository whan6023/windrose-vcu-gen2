/**
 * @file    vdc_thermal.c
 * @brief   Per-MCU-Brand, Battery & WPTC/Pump/Fan Thermal Management
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements VendorA-only per-motor pump PWM (non-VendorA uses the UNKNOWN fail-safe envelope),
 * battery chiller/cooling hysteresis, WPTC heating hysteresis, and radiator fan PWM.
 */
#include "vdc_thermal.h"

static bool g_wptc_latched    = false;
static bool g_chiller_latched = false;

static uint8_t calc_brand_pump_pwm(float temp_c, vdc_mcu_brand_t brand)
{
    vdc_mcu_profile_t prof = vdc_get_mcu_profile(brand);
    float frac;
    float pwm;

    if (brand == VDC_MCU_BRAND_VENDOR_B) {
        if (!vdc_is_finite_f32(temp_c)) {
            return 90U;
        }
        return (temp_c >= 40.0f) ? 90U : 60U;
    }
    if (!vdc_is_finite_f32(temp_c)) {
        return prof.pump_pwm_max_pct;
    }
    if (temp_c <= 35.0f) {
        return prof.pump_pwm_min_pct;
    }
    if (temp_c >= prof.pump_full_temp_c) {
        return prof.pump_pwm_max_pct;
    }
    frac = vdc_safe_div_f32(temp_c - 35.0f, prof.pump_full_temp_c - 35.0f, 1.0f);
    pwm  = (float)prof.pump_pwm_min_pct +
           frac * (float)(prof.pump_pwm_max_pct - prof.pump_pwm_min_pct);
    return (uint8_t)vdc_clamp_f32(pwm, (float)prof.pump_pwm_min_pct, (float)prof.pump_pwm_max_pct);
}

void vdc_thermal_init(void)
{
    g_wptc_latched    = false;
    g_chiller_latched = false;
}

void vdc_thermal_step_100ms(const vdc_thermal_in_t *in, vdc_thermal_out_t *out)
{
    uint32_t i;
    uint8_t  max_mcu_pump = 0U;
    float    max_mcu_temp = -40.0f;
    float    bat_max_c;
    float    bat_min_c;
    float    fan_frac;

    if ((in == NULL) || (out == NULL)) {
        return;
    }

    bat_max_c = vdc_clamp_f32(in->bat_max_temp_c, -40.0f, 120.0f);
    bat_min_c = vdc_clamp_f32(in->bat_min_temp_c, -40.0f, 120.0f);

    /* 1. Per-MCU-brand cooling pump arbitration (respects motor_active_mask) */
    if (in->use_per_motor_array) {
        uint8_t active_mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;
        for (i = 0U; i < VDC_THERMAL_MCU_COUNT; i++) {
            uint8_t p;
            if ((active_mask & (1U << i)) == 0U) {
                out->per_motor_pump_pwm[i] = 0U;
                continue;
            }
            p = calc_brand_pump_pwm(in->per_motor_temp_c[i], in->per_motor_brand[i]);
            out->per_motor_pump_pwm[i] = p;
            if (p > max_mcu_pump) {
                max_mcu_pump = p;
            }
            if (vdc_is_finite_f32(in->per_motor_temp_c[i]) && (in->per_motor_temp_c[i] > max_mcu_temp)) {
                max_mcu_temp = in->per_motor_temp_c[i];
            }
        }
    } else {
        max_mcu_pump = calc_brand_pump_pwm(in->mcu_max_temp_c, in->mcu_variant);
        max_mcu_temp = vdc_clamp_f32(in->mcu_max_temp_c, -40.0f, 150.0f);
        for (i = 0U; i < VDC_THERMAL_MCU_COUNT; i++) {
            out->per_motor_pump_pwm[i] = max_mcu_pump;
        }
    }
    out->mcu_pump_pwm_pct = (in->hv_ready || in->charging_active) ? max_mcu_pump : 0U;

    /* 2. Battery cooling (chiller) & heating (WPTC) hysteresis */
    if (!(in->hv_ready || in->charging_active)) {
        g_chiller_latched     = false;
        g_wptc_latched        = false;
        out->bat_pump_pwm_pct = 0U;
        out->chiller_enable   = false;
        out->wptc_enable      = false;
        out->rad_fan_pwm_pct  = 0U;
        return;
    }

    if (bat_max_c >= 35.0f) {
        g_chiller_latched = true;
    } else if (bat_max_c <= 30.0f) {
        g_chiller_latched = false;
    }

    if ((bat_min_c <= 5.0f) && !g_chiller_latched) {
        g_wptc_latched = true;
    } else if (bat_min_c >= 12.0f) {
        g_wptc_latched = false;
    }

    out->chiller_enable = g_chiller_latched;
    out->wptc_enable    = g_wptc_latched;

    /* Battery loop pump PWM */
    if (g_chiller_latched) {
        float c_frac = vdc_safe_div_f32(bat_max_c - 30.0f, 15.0f, 1.0f);
        out->bat_pump_pwm_pct = (uint8_t)vdc_clamp_f32(40.0f + (60.0f * c_frac), 40.0f, 100.0f);
    } else if (g_wptc_latched) {
        out->bat_pump_pwm_pct = 55U;
    } else {
        out->bat_pump_pwm_pct = 20U;
    }

    /* 3. Radiator fan PWM arbitration (max of MCU demand and chiller demand) */
    fan_frac = vdc_safe_div_f32(max_mcu_temp - 45.0f, 35.0f, 0.0f);
    out->rad_fan_pwm_pct = (uint8_t)vdc_clamp_f32(fan_frac * 100.0f, 0.0f, 100.0f);
    if (g_chiller_latched && (out->rad_fan_pwm_pct < 60U)) {
        out->rad_fan_pwm_pct = 60U;
    }
}
