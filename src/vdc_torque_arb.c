/**
 * @file    vdc_torque_arb.c
 * @brief   Windrose VDC Gen 2 Torque Arbiter (S-Curve, Closed-Loop Creep, Anti-Rollback, Regen Fade, 10 km/h Rev Cap)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements:
 * - S-curve (jerk-limited) torque rate limiter to eliminate acceleration/deceleration spikes
 * - Closed-loop PI creep speed control for D (2.5/5.0 km/h) and R (1.8/4.0 km/h) with anti-windup
 * - Anti-rollback / hill-hold with load & grade scaled torque caps and brake-release torque handover
 * - Online grade estimation (wheel torque vs longitudinal acceleration) when no grade sensor exists
 * - Linear low-speed electric regen fade-out below 5.0 km/h to 0 km/h
 * - Smooth regen paddle step transition (no braking jump)
 * - Global unbypassable reverse speed cap at 10.0 km/h
 * - ECO default progressive pedal curve vs POWER full torque
 * - ASR min-select, BOA & safety zero-torque immediate drop
 * - VendorA_Std (85/95C) worldwide thermal derate & pump PWM (VendorB retired in Gen 2)
 */
#include "vdc_torque_arb.h"
#include "vdc_adaptive_cfg.h"

#define VDC_BRAKE_REGEN_DEADBAND_PCT   (2.0f)
#define VDC_BRAKE_REGEN_FULL_PCT       (60.0f)
#define VDC_MAX_SPD_DEFAULT_KMH        (89.0f)
#define VDC_MAX_SPD_TAPER_BAND_KMH     (3.0f)
#define VDC_PWR_LIM_MIN_OMEGA_RAD_S    (1.6835f) /* ~3.0 km/h wheel omega floor */
#define VDC_PWR_LIM_DISCHG_EFF         (0.92f)
#define VDC_PWR_LIM_REGEN_EFF          (1.08f)

static float calc_brake_pedal_regen_trq(float brake_pedal_pct, float pedal_pct,
                                        float spd_kmh, vdc_gear_t gear,
                                        bool abs_active, bool *faded_out)
{
    float brk;
    float frac;
    float base;
    if ((gear != VDC_GEAR_D) || abs_active || (pedal_pct > VDC_PEDAL_DEADBAND_PCT) ||
        (spd_kmh <= 0.01f) || !vdc_is_finite_f32(brake_pedal_pct)) {
        return 0.0f;
    }
    brk = vdc_clamp_f32(brake_pedal_pct, 0.0f, 100.0f);
    if (brk <= VDC_BRAKE_REGEN_DEADBAND_PCT) {
        return 0.0f;
    }
    frac = vdc_clamp_f32(
        vdc_safe_div_f32(brk - VDC_BRAKE_REGEN_DEADBAND_PCT,
                         VDC_BRAKE_REGEN_FULL_PCT - VDC_BRAKE_REGEN_DEADBAND_PCT, 0.0f),
        0.0f, 1.0f);
    base = VDC_REGEN_MAX_TRQ_NM * frac;
    if (spd_kmh < VDC_REGEN_FADE_START_KMH) {
        if (faded_out != NULL) {
            *faded_out = true;
        }
        base *= vdc_clamp_f32(vdc_safe_div_f32(spd_kmh, VDC_REGEN_FADE_START_KMH, 0.0f), 0.0f, 1.0f);
    }
    return base;
}

static float calc_thermal_derate(float temp_c, const vdc_mcu_profile_t *prof)
{
    if (!vdc_is_finite_f32(temp_c)) {
        return 0.0f;
    }
    if (temp_c <= prof->overtemp_derate_start_c) {
        return 1.0f;
    }
    if (temp_c >= prof->overtemp_cutoff_c) {
        return 0.0f;
    }
    return vdc_clamp_f32(
        vdc_safe_div_f32(prof->overtemp_cutoff_c - temp_c,
                         prof->overtemp_cutoff_c - prof->overtemp_derate_start_c, 0.0f),
        0.0f, 1.0f);
}

static uint8_t calc_pump_pwm(float temp_c, const vdc_mcu_profile_t *prof)
{
    float frac;
    float pwm;
    if (!vdc_is_finite_f32(temp_c)) {
        return prof->pump_pwm_max_pct;
    }
    if (temp_c <= 35.0f) {
        return prof->pump_pwm_min_pct;
    }
    if (temp_c >= prof->pump_full_temp_c) {
        return prof->pump_pwm_max_pct;
    }
    frac = vdc_safe_div_f32(temp_c - 35.0f, prof->pump_full_temp_c - 35.0f, 1.0f);
    pwm  = (float)prof->pump_pwm_min_pct +
           frac * (float)(prof->pump_pwm_max_pct - prof->pump_pwm_min_pct);
    return (uint8_t)vdc_clamp_f32(pwm, (float)prof->pump_pwm_min_pct, (float)prof->pump_pwm_max_pct);
}

static float approx_sin_grade(float grade_pct)
{
    /* grade_pct = 100 * tan(theta); sin(theta) = g / sqrt(1 + g^2) */
    float g = vdc_clamp_f32(grade_pct * 0.01f, -0.35f, 0.35f);
    float g2 = g * g;
    /* 1 / sqrt(1 + g^2) ~= 1 - 0.5*g^2 + 0.375*g^4 (error < 0.05% for |grade| <= 30%) */
    float inv_hyp = 1.0f - (0.5f * g2) + (0.375f * g2 * g2);
    return g * inv_hyp;
}

static float calc_base_creep_cap_nm(float mass_kg)
{
    float m = vdc_clamp_f32(mass_kg, VDC_VEH_MASS_MIN_KG, VDC_VEH_MASS_MAX_KG);
    if (m <= VDC_VEH_MASS_LOW_TIER_KG) {
        return VDC_CREEP_CAP_LOW_MASS_NM;
    }
    if (m <= VDC_VEH_MASS_MID_TIER_KG) {
        float frac = vdc_safe_div_f32(m - VDC_VEH_MASS_LOW_TIER_KG,
                                      VDC_VEH_MASS_MID_TIER_KG - VDC_VEH_MASS_LOW_TIER_KG, 0.0f);
        return VDC_CREEP_CAP_LOW_MASS_NM +
               frac * (VDC_CREEP_CAP_MID_MASS_NM - VDC_CREEP_CAP_LOW_MASS_NM);
    }
    {
        float frac = vdc_safe_div_f32(m - VDC_VEH_MASS_MID_TIER_KG,
                                      VDC_VEH_MASS_FULL_GVW_KG - VDC_VEH_MASS_MID_TIER_KG, 1.0f);
        frac = vdc_clamp_f32(frac, 0.0f, 1.0f);
        return VDC_CREEP_CAP_MID_MASS_NM +
               frac * (VDC_CREEP_CAP_HIGH_MASS_NM - VDC_CREEP_CAP_MID_MASS_NM);
    }
}

static float calc_dynamic_creep_cap_nm(float mass_kg, float opposing_grade_pct, bool rollback_active, float tire_r)
{
    float base_cap = calc_base_creep_cap_nm(mass_kg);
    float cap = base_cap;
    if (opposing_grade_pct > 0.5f) {
        float hold_trq = mass_kg * 9.81f * approx_sin_grade(opposing_grade_pct) * tire_r;
        float grade_cap = (hold_trq * 1.25f) + 1500.0f;
        if (grade_cap > cap) {
            cap = grade_cap;
        }
    }
    if (rollback_active) {
        /* Guarantee authority up to ~16% grade for current mass while estimator converges */
        float rb_cap = (mass_kg * 9.81f * 0.16f * tire_r) + 2000.0f;
        if (rb_cap > cap) {
            cap = rb_cap;
        }
    }
    return vdc_clamp_f32(cap, VDC_CREEP_CAP_LOW_MASS_NM, VDC_CREEP_ABS_MAX_TRQ_NM);
}

static void update_grade_estimator(vdc_torque_ctx_t *ctx, const vdc_torque_in_t *in,
                                   float signed_spd_kmh, float mass_kg, float tire_r, float dt_s)
{
    if (in->ext_grade_valid && vdc_is_finite_f32(in->ext_grade_pct)) {
        ctx->grade_est_signed_pct = vdc_clamp_f32(in->ext_grade_pct, -25.0f, 25.0f);
        ctx->prev_signed_spd_kmh  = signed_spd_kmh;
        ctx->signed_spd_seen      = true;
        return;
    }

    if (!ctx->signed_spd_seen) {
        ctx->prev_signed_spd_kmh = signed_spd_kmh;
        ctx->signed_spd_seen     = true;
        return;
    }

    /* Freeze grade estimator when brake or EPB is holding the truck (unknown brake force) */
    if (!in->brake_valid && !in->epb_applied && (ctx->prev_regen_nm <= 1.0f) && in->actual_trq_valid &&
        vdc_is_finite_f32(in->actual_wheel_trq_nm)) {
        float dv_mps = (signed_spd_kmh - ctx->prev_signed_spd_kmh) * (1.0f / 3.6f);
        float a_raw  = vdc_safe_div_f32(dv_mps, dt_s, 0.0f);
        float alpha_a = vdc_clamp_f32(dt_s / (0.12f + dt_s), 0.01f, 0.5f);
        float a_trq;
        float g_pct_raw;
        float alpha_g;

        a_raw = vdc_clamp_f32(a_raw, -6.0f, 6.0f);
        ctx->accel_filt_mps2 += alpha_a * (a_raw - ctx->accel_filt_mps2);

        a_trq = vdc_safe_div_f32(in->actual_wheel_trq_nm,
                                 mass_kg * tire_r, 0.0f);
        /* World-frame grade: a_meas = a_trq - g*sin(theta) => g*sin(theta) = a_trq - a_meas */
        g_pct_raw = vdc_clamp_f32(((a_trq - ctx->accel_filt_mps2) / 9.81f) * 100.0f,
                                  -25.0f, 25.0f);
        alpha_g = vdc_clamp_f32(dt_s / (0.20f + dt_s), 0.01f, 0.35f);
        ctx->grade_est_signed_pct += alpha_g * (g_pct_raw - ctx->grade_est_signed_pct);
    }

    ctx->prev_signed_spd_kmh = signed_spd_kmh;
}

static float calc_raw_regen_trq(uint8_t paddle_level, float pedal_pct,
                                float speed_kmh, vdc_gear_t gear, bool *faded)
{
    static const float k_paddle_frac[4] = { 0.0f, 0.33f, 0.66f, 1.0f };
    uint8_t lvl;
    float   raw;
    float   fade_scale;

    *faded = false;
    if ((gear != VDC_GEAR_D) || (pedal_pct > VDC_PEDAL_DEADBAND_PCT) || (speed_kmh <= 0.01f)) {
        return 0.0f;
    }

    lvl = (paddle_level > 3U) ? 3U : paddle_level;
    raw = VDC_REGEN_MAX_TRQ_NM * k_paddle_frac[lvl];

    /* Linear low-speed electric regen fade-out below 5.0 km/h down to 0 km/h */
    if (speed_kmh < VDC_REGEN_FADE_START_KMH) {
        fade_scale = vdc_safe_div_f32(speed_kmh, VDC_REGEN_FADE_START_KMH, 0.0f);
        raw *= vdc_clamp_f32(fade_scale, 0.0f, 1.0f);
        if (lvl > 0U) {
            *faded = true;
        }
    }
    return raw;
}

void vdc_torque_init(vdc_torque_ctx_t *ctx)
{
    if (ctx != NULL) {
        ctx->prev_trq_nm           = 0.0f;
        ctx->prev_rate_nm_s        = 0.0f;
        ctx->prev_regen_nm         = 0.0f;
        ctx->prev_speed_kmh        = 0.0f;
        ctx->regen_fall_ceiling_nm = 0.0f;
        ctx->speed_seen            = false;
        ctx->regen_hold_no_rise    = false;
        ctx->regen_soc_inhibited   = false;

        ctx->creep_int_nm          = 0.0f;
        ctx->grade_est_signed_pct  = 0.0f;
        ctx->prev_signed_spd_kmh   = 0.0f;
        ctx->accel_filt_mps2       = 0.0f;
        ctx->signed_spd_seen       = false;
        ctx->hold_fail_ms          = 0U;
        ctx->hold_fail_latched     = false;
        ctx->prev_gear             = VDC_GEAR_N;
    }
}

void vdc_torque_step(vdc_torque_ctx_t *ctx, const vdc_torque_in_t *in,
                     float dt_s, vdc_torque_out_t *out)
{
    vdc_mcu_profile_t prof;
    float spd;
    float dir_sign;
    float signed_spd_kmh;
    float v_dir_kmh;
    float mass_kg;
    float opposing_grade_pct;
    float static_hold_trq_nm;
    float creep_cap_nm;
    float pedal;
    float eff_pedal;
    float max_trq;
    float pedal_norm;
    float driver_trq;
    float creep_trq;
    float arb_trq;
    float therm_derate;
    float combined_derate;
    float dt_safe;
    float rise_rate_cap;
    float desired_rate;
    float max_rate_delta;
    float limited_rate;
    float next_trq;
    float raw_regen;
    float max_regen_step;
    bool  immediate_cut;
    bool  regen_faded;
    bool  falling;
    bool  rollback_now = false;
    bool  handover_now = false;
    bool  saturated_now = false;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    out->brake_regen_active = false;
    out->bms_dischg_limited = false;
    out->bms_regen_limited  = false;
    out->max_speed_limited   = false;
    out->soc_regen_inhibited = false;

    prof    = vdc_get_mcu_profile(in->mcu_variant);
    spd     = vdc_clamp_f32(in->veh_speed_kmh, 0.0f, 140.0f);
    dt_safe = vdc_clamp_f32(dt_s, 0.001f, 0.100f);
    dir_sign = (in->gear == VDC_GEAR_R) ? -1.0f : 1.0f;

    if (in->signed_speed_valid && vdc_is_finite_f32(in->signed_veh_speed_kmh)) {
        signed_spd_kmh = vdc_clamp_f32(in->signed_veh_speed_kmh, -140.0f, 140.0f);
    } else {
        signed_spd_kmh = dir_sign * spd;
    }
    v_dir_kmh = signed_spd_kmh * dir_sign;

    mass_kg = (vdc_is_finite_f32(in->veh_mass_kg) && (in->veh_mass_kg > 1000.0f))
                  ? vdc_clamp_f32(in->veh_mass_kg, VDC_VEH_MASS_MIN_KG, VDC_VEH_MASS_MAX_KG)
                  : VDC_VEH_MASS_DEFAULT_KG;

    therm_derate = calc_thermal_derate(in->mcu_max_temp_c, &prof);
    if (in->use_per_motor_array) {
        uint32_t mi;
        uint8_t mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;
        bool any = false;
        float worst = 1.0f;
        for (mi = 0U; mi < 4U; mi++) {
            vdc_mcu_profile_t mp;
            float d;
            if (((mask & (1U << mi)) == 0U) ||
                (in->per_motor_brand[mi] == VDC_MCU_BRAND_UNKNOWN)) {
                continue;
            }
            mp = vdc_get_mcu_profile(in->per_motor_brand[mi]);
            d = calc_thermal_derate(in->per_motor_temp_c[mi], &mp);
            if (!any || (d < worst)) {
                worst = d;
            }
            any = true;
        }
        if (any) {
            therm_derate = worst;
        }
    }
    out->thermal_derate_factor = therm_derate;
    out->mcu_pump_pwm_pct      = calc_pump_pwm(in->mcu_max_temp_c, &prof);
    out->rev_speed_capped      = false;
    out->asr_clamped           = false;
    out->regen_low_speed_faded = false;
    out->creep_trq_nm          = 0.0f;
    out->creep_trq_cap_nm      = 0.0f;
    out->grade_est_pct         = 0.0f;
    out->regen_wheel_trq_nm    = 0.0f;
    out->rollback_detected     = false;
    out->creep_saturated       = false;
    out->hill_hold_failed      = false;
    out->brake_handover_active = false;

    /* Reset creep integrator on gear change */
    if (in->gear != ctx->prev_gear) {
        ctx->creep_int_nm      = 0.0f;
        ctx->hold_fail_ms      = 0U;
        ctx->hold_fail_latched = false;
        ctx->prev_gear         = in->gear;
    }

    immediate_cut = (!in->hv_ready) ||
                    (in->gear == VDC_GEAR_N) ||
                    in->force_zero_torque ||
                    in->boa_latched;

    if (immediate_cut) {
        out->raw_arbitrated_trq_nm = 0.0f;
        out->target_wheel_trq_nm   = 0.0f;
        out->regen_wheel_trq_nm    = 0.0f;
        ctx->prev_trq_nm           = 0.0f;
        ctx->prev_rate_nm_s        = 0.0f;
        ctx->prev_regen_nm         = 0.0f;
        ctx->regen_hold_no_rise    = false;
        ctx->regen_fall_ceiling_nm = 0.0f;
        ctx->creep_int_nm          = 0.0f;
        ctx->hold_fail_ms          = 0U;
        ctx->hold_fail_latched     = false;
        ctx->prev_signed_spd_kmh   = signed_spd_kmh;
        ctx->signed_spd_seen       = true;
        return;
    }

    /* Update online grade estimator (world-frame) */
    float tire_r = (in->tire_radius_m > 0.1f) ? in->tire_radius_m : VDC_TIRE_ROLL_RADIUS_M;
    update_grade_estimator(ctx, in, signed_spd_kmh, mass_kg, tire_r, dt_safe);
    opposing_grade_pct = ctx->grade_est_signed_pct * dir_sign;
    out->grade_est_pct = opposing_grade_pct;

    static_hold_trq_nm = (opposing_grade_pct > 0.0f)
                             ? (mass_kg * 9.81f * approx_sin_grade(opposing_grade_pct) * tire_r)
                             : 0.0f;

    /* 1. Driver demand with smooth low-speed deadband + ECO progressive vs POWER linear */
    pedal = vdc_clamp_f32(in->pedal_pct, 0.0f, 100.0f);
    if (pedal <= VDC_PEDAL_DEADBAND_PCT) {
        eff_pedal = 0.0f;
    } else {
        eff_pedal = vdc_safe_div_f32(pedal - VDC_PEDAL_DEADBAND_PCT,
                                     100.0f - VDC_PEDAL_DEADBAND_PCT, 0.0f) * 100.0f;
    }
    max_trq = (in->drive_mode == VDC_MODE_POWER)
                  ? VDC_MAX_WHEEL_TRQ_POWER_NM
                  : VDC_MAX_WHEEL_TRQ_ECO_NM;
    pedal_norm = vdc_clamp_f32(eff_pedal * 0.01f, 0.0f, 1.0f);
    if (in->drive_mode == VDC_MODE_ECO) {
        /* Smooth progressive ECO response: 0.65*x + 0.35*x^2 */
        pedal_norm = (0.65f * pedal_norm) + (0.35f * pedal_norm * pedal_norm);
    }
    driver_trq = max_trq * pedal_norm;

    /* 2. Closed-loop PI creep & anti-rollback (D: 2.5/5.0 km/h, R: 1.8/4.0 km/h) */
    rollback_now = (v_dir_kmh < VDC_CREEP_ROLLBACK_TRIG_KMH);
    creep_cap_nm = calc_dynamic_creep_cap_nm(mass_kg, opposing_grade_pct, rollback_now, tire_r);
    out->creep_trq_cap_nm = creep_cap_nm;

    {
        float target_kmh = (in->gear == VDC_GEAR_D) ? VDC_CREEP_D_TARGET_KMH : VDC_CREEP_R_TARGET_KMH;
        float zero_kmh   = (in->gear == VDC_GEAR_D) ? VDC_CREEP_D_ZERO_KMH   : VDC_CREEP_R_ZERO_KMH;
        float brk_pct    = vdc_clamp_f32(in->brake_pedal_pct, 0.0f, 100.0f);

        if (in->epb_applied) {
            creep_trq              = 0.0f;
            ctx->creep_int_nm      = 0.0f;
            ctx->hold_fail_ms      = 0U;
            ctx->hold_fail_latched = false;
        } else if (in->brake_valid) {
            /* Brake pressed: no creep acceleration on flat ground or under firm braking.
             * On a slope during brake release (0 < brk_pct < 25% or AutoHold handoff),
             * pre-load holding torque so release is smooth without rollback. */
            bool slope_present = (opposing_grade_pct >= VDC_CREEP_GRADE_HANDOVER_PCT) || rollback_now;
            bool in_release_zone = (brk_pct > 0.1f) && (brk_pct < VDC_CREEP_BRK_HANDOVER_PCT);
            bool autohold_handoff = in->autohold_active && (brk_pct < VDC_CREEP_BRK_HANDOVER_PCT);

            if (slope_present && (in_release_zone || autohold_handoff) && (v_dir_kmh < target_kmh)) {
                float blend = vdc_clamp_f32(
                    vdc_safe_div_f32(VDC_CREEP_BRK_HANDOVER_PCT - brk_pct,
                                     VDC_CREEP_BRK_HANDOVER_PCT, 0.0f),
                    0.0f, 1.0f);
                float hold_target = vdc_min_f32(creep_cap_nm, static_hold_trq_nm * 0.95f);
                creep_trq         = blend * hold_target;
                ctx->creep_int_nm = creep_trq;
                handover_now      = true;
            } else {
                creep_trq              = 0.0f;
                ctx->creep_int_nm      = 0.0f;
                ctx->hold_fail_ms      = 0U;
                ctx->hold_fail_latched = false;
            }
        } else if (v_dir_kmh >= zero_kmh) {
            creep_trq              = 0.0f;
            ctx->creep_int_nm      = 0.0f;
            ctx->hold_fail_ms      = 0U;
            ctx->hold_fail_latched = false;
        } else {
            float err_kmh = target_kmh - v_dir_kmh;
            float m_scale = vdc_clamp_f32(mass_kg / VDC_VEH_MASS_DEFAULT_KG, 0.8f, 5.0f);
            float kp      = rollback_now ? (3500.0f * m_scale) : (900.0f * m_scale);
            float ki      = rollback_now ? (1800.0f * m_scale) : (120.0f * m_scale);
            float trq_ff  = (opposing_grade_pct > 0.5f) ? static_hold_trq_nm : 0.0f;
            float exit_scale = 1.0f;
            float eff_cap;
            float unsat;

            if (v_dir_kmh > target_kmh) {
                exit_scale = vdc_clamp_f32(
                    vdc_safe_div_f32(zero_kmh - v_dir_kmh, zero_kmh - target_kmh, 0.0f),
                    0.0f, 1.0f);
            }
            eff_cap = creep_cap_nm * exit_scale;

            /* Conditional integration (anti-windup): integrate only if not pushing further into saturation */
            unsat = trq_ff + (kp * err_kmh) + ctx->creep_int_nm;
            if (!((unsat >= eff_cap) && (err_kmh > 0.0f)) &&
                !((unsat <= 0.0f) && (err_kmh < 0.0f))) {
                ctx->creep_int_nm += ((err_kmh < 0.0f) ? (2.5f * ki) : ki) * err_kmh * dt_safe;
            }
            ctx->creep_int_nm = vdc_clamp_f32(ctx->creep_int_nm, 0.0f, eff_cap);

            creep_trq = vdc_clamp_f32(trq_ff + (kp * err_kmh) + ctx->creep_int_nm,
                                      0.0f, eff_cap);

            if ((creep_trq >= (creep_cap_nm - 1.0f)) && (err_kmh > 0.2f)) {
                saturated_now = true;
            }

            if (saturated_now && (creep_cap_nm >= (VDC_CREEP_ABS_MAX_TRQ_NM - 10.0f)) && (v_dir_kmh < VDC_CREEP_HOLD_FAIL_SPD_KMH)) {
                uint32_t next_ms = (uint32_t)ctx->hold_fail_ms + (uint32_t)(dt_safe * 1000.0f + 0.5f);
                ctx->hold_fail_ms = (next_ms > 60000UL) ? 60000U : (uint16_t)next_ms;
                if (ctx->hold_fail_ms >= VDC_CREEP_HOLD_FAIL_MS) {
                    ctx->hold_fail_latched = true;
                }
            } else if (v_dir_kmh >= 0.0f) {
                ctx->hold_fail_ms      = 0U;
                ctx->hold_fail_latched = false;
            }
        }
    }

    out->creep_trq_nm          = creep_trq;
    out->rollback_detected     = rollback_now;
    out->creep_saturated       = saturated_now;
    out->hill_hold_failed      = ctx->hold_fail_latched;
    out->brake_handover_active = handover_now;

    /* 3. Arbitrate driver vs creep. Brake suppresses driver acceleration,
     *    while preserving slope brake-release handover holding torque. */
    if (in->brake_valid) {
        arb_trq = handover_now ? creep_trq : 0.0f;
    } else {
        arb_trq = vdc_max_f32(driver_trq, creep_trq);
    }

    /* 4. Global unbypassable reverse speed cap (10.0 km/h in reverse direction) + NaN fail-safe */
    if (!vdc_is_finite_f32(in->veh_speed_kmh)) {
        arb_trq = 0.0f;
        if (in->gear == VDC_GEAR_R) {
            out->rev_speed_capped = true;
        }
    } else if (in->gear == VDC_GEAR_R) {
        /* Cap applies to actual reverse travel speed (v_dir_kmh > 0 in R), not forward rollback */
        float rev_spd = (v_dir_kmh > 0.0f) ? v_dir_kmh : 0.0f;
        if (rev_spd >= VDC_REV_SPEED_CAP_KMH) {
            arb_trq = 0.0f;
            out->rev_speed_capped = true;
        } else if (rev_spd > VDC_REV_SPEED_TAPER_KMH) {
            float rev_scale = vdc_safe_div_f32(VDC_REV_SPEED_CAP_KMH - rev_spd,
                                               VDC_REV_SPEED_CAP_KMH - VDC_REV_SPEED_TAPER_KMH,
                                               0.0f);
            arb_trq *= vdc_clamp_f32(rev_scale, 0.0f, 1.0f);
            out->rev_speed_capped = true;
        }
    }

    /* 4b. Forward max-speed limiter (smooth 3 km/h linear taper before S-curve rate limiter).
     * Only active when max_speed_limit_kmh > 0 (mandated markets). <=0 / non-finite = NO limiter
     * (Wen 2026-12-29: no-mandate markets are unlimited; never fall back to 89 km/h). */
    if ((in->gear == VDC_GEAR_D) && vdc_is_finite_f32(in->veh_speed_kmh) &&
        vdc_is_finite_f32(in->max_speed_limit_kmh) && (in->max_speed_limit_kmh > 0.0f)) {
        float lim_kmh = vdc_clamp_f32(in->max_speed_limit_kmh, 40.0f, 120.0f);
        float taper_start = lim_kmh - VDC_MAX_SPD_TAPER_BAND_KMH;
        if (spd >= lim_kmh) {
            arb_trq = 0.0f;
            out->max_speed_limited = true;
        } else if (spd > taper_start) {
            float spd_scale = vdc_safe_div_f32(lim_kmh - spd, VDC_MAX_SPD_TAPER_BAND_KMH, 0.0f);
            spd_scale = vdc_clamp_f32(spd_scale, 0.0f, 1.0f);
            arb_trq *= spd_scale;
            out->max_speed_limited = true;
        }
    }

    /* 5. Apply combined safety + MCU thermal derate */
    combined_derate = vdc_min_f32(vdc_clamp_f32(in->safety_derate_factor, 0.0f, 1.0f),
                                  therm_derate);
    arb_trq *= combined_derate;

    /* 6. ASR min-select */
    if (in->asr_active) {
        float asr_cap = vdc_clamp_f32(in->asr_limit_trq_nm, 0.0f, VDC_CREEP_ABS_MAX_TRQ_NM);
        if (asr_cap < arb_trq) {
            arb_trq = asr_cap;
            out->asr_clamped = true;
        }
    }

    /* 6b. BMS discharge power limit (kW -> wheel Nm cap, pre-S-curve for smooth limiting) */
    if (in->bms_power_limit_valid) {
        if (!vdc_is_finite_f32(in->bms_dischg_power_limit_kw) || (in->bms_dischg_power_limit_kw <= 0.0f)) {
            if (arb_trq > 0.0f) {
                arb_trq = 0.0f;
                out->bms_dischg_limited = true;
            }
        } else {
            float wheel_omega = vdc_max_f32((spd * (1.0f / 3.6f)) / tire_r,
                                            VDC_PWR_LIM_MIN_OMEGA_RAD_S);
            float dischg_cap_nm = (in->bms_dischg_power_limit_kw * 1000.0f * VDC_PWR_LIM_DISCHG_EFF) / wheel_omega;
            if (dischg_cap_nm < arb_trq) {
                arb_trq = dischg_cap_nm;
                out->bms_dischg_limited = true;
            }
        }
    }

        out->raw_arbitrated_trq_nm = arb_trq;

    /* 7. S-curve (jerk-limited) torque rate limiter.
     *    Anti-rollback / heavy-load creep may use up to VDC_CREEP_RISE_RATE_NM_S
     *    (2800 Nm/s total => <=1140 Nm/s on M0/M2, strictly within 1200 Nm/s per-motor slew). */
    {
        bool hillhold_fast = (creep_trq >= driver_trq) &&
                             (rollback_now || handover_now || (opposing_grade_pct >= VDC_CREEP_GRADE_HANDOVER_PCT));
        float jerk_lim = hillhold_fast ? 60000.0f : VDC_TRQ_JERK_LIMIT_NM_S2;
        rise_rate_cap  = hillhold_fast ? VDC_CREEP_RISE_RATE_NM_S : VDC_TRQ_RISE_RATE_NM_PER_S;
        desired_rate   = vdc_safe_div_f32(arb_trq - ctx->prev_trq_nm, dt_safe, 0.0f);
        desired_rate   = vdc_clamp_f32(desired_rate, -VDC_TRQ_FALL_RATE_NM_PER_S, rise_rate_cap);
        max_rate_delta = jerk_lim * dt_safe;
    }

    if (desired_rate > (ctx->prev_rate_nm_s + max_rate_delta)) {
        limited_rate = ctx->prev_rate_nm_s + max_rate_delta;
    } else if (desired_rate < (ctx->prev_rate_nm_s - max_rate_delta)) {
        limited_rate = ctx->prev_rate_nm_s - max_rate_delta;
    } else {
        limited_rate = desired_rate;
    }

    next_trq = ctx->prev_trq_nm + (limited_rate * dt_safe);
    if ((arb_trq > ctx->prev_trq_nm) && (next_trq > arb_trq)) {
        next_trq     = arb_trq;
        limited_rate = 0.0f;
    } else if ((arb_trq < ctx->prev_trq_nm) && (next_trq < arb_trq)) {
        next_trq     = arb_trq;
        limited_rate = 0.0f;
    }
    next_trq = vdc_clamp_f32(next_trq, 0.0f, VDC_CREEP_ABS_MAX_TRQ_NM);

    ctx->prev_trq_nm         = next_trq;
    ctx->prev_rate_nm_s      = limited_rate;
    out->target_wheel_trq_nm = next_trq;

    /* 8. Smooth regen (paddle + brake-pedal blended) + BMS charge power limit + low-speed fade (<5 km/h -> 0) */
    {
        float paddle_regen = calc_raw_regen_trq(in->regen_paddle_level, pedal, spd, in->gear, &regen_faded);
        float brake_regen  = calc_brake_pedal_regen_trq(in->brake_pedal_pct, pedal, spd, in->gear,
                                                        in->abs_active, &regen_faded);
        out->brake_regen_active = (brake_regen > 0.5f);
        raw_regen = vdc_max_f32(paddle_regen, brake_regen);
    }
    raw_regen *= combined_derate;
    /* BUG-003: Worldwide BMS SOC full-charge regen gate (Gen1 OS:4162-4163, L130199):
     * SOC > ren_max_soc_out_delay_pct (96%) -> inhibit regen;
     * SOC <= ren_max_soc_available_pct (95%) -> re-enable regen; hysteresis in (95, 96]. */
    {
        const vdc_vendor_a_world_params_t *wp = vdc_adaptive_get_vendor_a_world_params();
        float soc_avail = (wp != NULL) ? wp->ren_max_soc_available_pct : 95.0f;
        float soc_cut   = (wp != NULL) ? wp->ren_max_soc_out_delay_pct : 96.0f;
        if (in->bms_soc_valid) {
            if (!vdc_is_finite_f32(in->bms_soc_pct) || (in->bms_soc_pct > soc_cut)) {
                ctx->regen_soc_inhibited = true;
            } else if (in->bms_soc_pct <= soc_avail) {
                ctx->regen_soc_inhibited = false;
            }
        }
        out->soc_regen_inhibited = ctx->regen_soc_inhibited;
        if (ctx->regen_soc_inhibited) {
            raw_regen = 0.0f;
        }
    }
    if (in->bms_power_limit_valid && (raw_regen > 0.0f)) {
        if (!vdc_is_finite_f32(in->bms_chg_power_limit_kw) || (in->bms_chg_power_limit_kw <= 0.0f)) {
            raw_regen = 0.0f;
            out->bms_regen_limited = true;
        } else {
            float wheel_omega = vdc_max_f32((spd * (1.0f / 3.6f)) / tire_r,
                                            VDC_PWR_LIM_MIN_OMEGA_RAD_S);
            float chg_cap_nm = (in->bms_chg_power_limit_kw * 1000.0f * VDC_PWR_LIM_REGEN_EFF) / wheel_omega;
            if (chg_cap_nm < raw_regen) {
                raw_regen = chg_cap_nm;
                out->bms_regen_limited = true;
            }
        }
    }
    out->regen_low_speed_faded = regen_faded;

    max_regen_step = VDC_REGEN_STEP_RATE_NM_S * dt_safe;
    if (raw_regen > (ctx->prev_regen_nm + max_regen_step)) {
        out->regen_wheel_trq_nm = ctx->prev_regen_nm + max_regen_step;
    } else if (raw_regen < (ctx->prev_regen_nm - max_regen_step)) {
        out->regen_wheel_trq_nm = ctx->prev_regen_nm - max_regen_step;
    } else {
        out->regen_wheel_trq_nm = raw_regen;
    }
    /* Hard guarantee: at 0 km/h regen is strictly 0 Nm */
    if (spd <= 0.01f) {
        out->regen_wheel_trq_nm = 0.0f;
    }

    falling = ctx->speed_seen && (spd + 0.05f < ctx->prev_speed_kmh) && (spd > 0.01f);
    if (ctx->speed_seen && (spd > ctx->prev_speed_kmh + 0.05f)) {
        ctx->regen_hold_no_rise = false;
    }
    if (falling && (spd < VDC_REGEN_FADE_START_KMH)) {
        ctx->regen_hold_no_rise = true;
        ctx->regen_fall_ceiling_nm = ctx->prev_regen_nm;
    } else if (falling && (ctx->prev_regen_nm > 1.0f) &&
               (out->regen_wheel_trq_nm + 0.5f < ctx->prev_regen_nm)) {
        ctx->regen_hold_no_rise = true;
        ctx->regen_fall_ceiling_nm = out->regen_wheel_trq_nm;
    }
    if (ctx->regen_hold_no_rise && (spd > 0.01f)) {
        if (out->regen_wheel_trq_nm > ctx->prev_regen_nm) {
            out->regen_wheel_trq_nm = ctx->prev_regen_nm;
        }
    }
    if (spd <= 0.01f) {
        out->regen_wheel_trq_nm = 0.0f;
        ctx->regen_hold_no_rise = false;
        ctx->regen_fall_ceiling_nm = 0.0f;
    }
    ctx->prev_regen_nm  = out->regen_wheel_trq_nm;
    ctx->prev_speed_kmh = spd;
    ctx->speed_seen     = true;
}
