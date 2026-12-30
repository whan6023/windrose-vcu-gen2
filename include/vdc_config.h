/**
 * @file    vdc_config.h
 * @brief   Windrose VDC Gen 2 Vehicle & Multi-Brand MCU Configuration
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Explicit MCU thermal/cooling profile table for VendorA_Std (Vendor A),
 * Gen 2 targets VendorA only; VendorB_Legacy (Vendor B)
 * remains an identification value used only to reject a non-VendorA MCU.
 */
#ifndef VDC_CONFIG_H
#define VDC_CONFIG_H

#include "vdc_types.h"

/* Scheduler base periods (ms) */
#define VDC_DT_10MS_S               (0.010f)
#define VDC_DT_10MS_U16             (10U)

/* Safety-critical thresholds (immutable in production build) */
#define VDC_PEDAL_AD1_LOW_MV        (750.0f)
#define VDC_PEDAL_AD1_HIGH_MV       (3850.0f)
#define VDC_PEDAL_AD2_LOW_MV        (375.0f)
#define VDC_PEDAL_AD2_HIGH_MV       (1925.0f)
#define VDC_PEDAL_AD_MIN_VALID_MV   (200.0f)
#define VDC_PEDAL_AD_MAX_VALID_MV   (4800.0f)
#define VDC_PEDAL_PLAUS_DIFF_PCT    (10.0f)
#define VDC_PEDAL_PLAUS_DEBOUNCE_MS (50U)
#define VDC_PEDAL_DEADBAND_PCT      (1.5f)

/* Brake Override Accelerator (BOA) - closes factory 0-20% blind spot */
#define VDC_BOA_PEDAL_TRIG_PCT      (2.0f)
#define VDC_BOA_PEDAL_RELEASE_PCT   (1.0f)
#define VDC_BOA_DEBOUNCE_MS         (50U)

/* Centralized CAN RX watchdog timeouts (ms) */
#define VDC_WDG_BMS_TIMEOUT_MS      (300U)
#define VDC_WDG_MCU_TIMEOUT_MS      (150U)
#define VDC_WDG_EBS_TIMEOUT_MS      (200U)
#define VDC_WDG_TCU_TIMEOUT_MS      (250U)
#define VDC_MCU_HEARTBEAT_TIMEOUT_MS (50U)  /* Per-motor instant take-over threshold */

/* HV power-on & contactor protection */
#define VDC_HV_PRECHARGE_TIMEOUT_MS (3000U)
#define VDC_HV_PRECHARGE_DELTA_V    (30.0f)
#define VDC_HV_PRECHARGE_RATIO_MIN  (0.90f)
#define VDC_HV_WELD_DETECT_MS       (200U)
#define VDC_HV_MIN_BUS_VOLT_V       (400.0f)

/* Torque, creep, regen & reverse speed limits (Volvo-benchmarked) */
#define VDC_REV_SPEED_TAPER_KMH     (8.5f)
#define VDC_REV_SPEED_CAP_KMH       (10.0f)
#define VDC_CREEP_D_TARGET_KMH      (2.5f)
#define VDC_CREEP_D_ZERO_KMH        (5.0f)
#define VDC_CREEP_R_TARGET_KMH      (1.8f)
#define VDC_CREEP_R_ZERO_KMH        (4.0f)
#define VDC_CREEP_MAX_TRQ_NM        (90.0f)     /* Legacy open-loop ref (Gen 1 shaft Nm, not wheel Nm) */

/* Gen 2 closed-loop creep & anti-rollback parameters (pending bench/vehicle calibration).
 * Tire rolling radius 0.495 m verified from Gen 1 L138490.
 * Mass tiers align with Gen 1 CVW/ECAS thresholds: <=15 t empty, 25 t mid, 49 t GVW.
 * Absolute wheel torque cap 38,000 Nm holds 49 t on up to ~15% grade (~242 Nm/motor
 * shaft in 1st gear, 54% of 450 Nm nominal motor limit) and refuses unsafe overload. */
#define VDC_TIRE_ROLL_RADIUS_M          (0.495f)
#define VDC_VEH_MASS_DEFAULT_KG         (11000.0f)
#define VDC_VEH_MASS_MIN_KG             (9000.0f)
#define VDC_VEH_MASS_MAX_KG             (55000.0f)
#define VDC_VEH_MASS_LOW_TIER_KG        (15000.0f)
#define VDC_VEH_MASS_MID_TIER_KG        (25000.0f)
#define VDC_VEH_MASS_FULL_GVW_KG        (49000.0f)
#define VDC_CREEP_CAP_LOW_MASS_NM       (2500.0f)
#define VDC_CREEP_CAP_MID_MASS_NM       (5500.0f)
#define VDC_CREEP_CAP_HIGH_MASS_NM      (10000.0f)
#define VDC_CREEP_ABS_MAX_TRQ_NM        (38000.0f)
#define VDC_CREEP_RISE_RATE_NM_S        (18000.0f) /* Hill-hold / rollback arrest total wheel rate (<=7330 Nm/s on M0/M2) */
#define VDC_OUT_SLEW_HILLHOLD_NM_S      (8000.0f)  /* Per-motor slew during active rollback arrest / slope brake handover */
#define VDC_CREEP_ROLLBACK_TRIG_KMH     (-0.05f)  /* Opposite to selected gear */
#define VDC_CREEP_HOLD_FAIL_SPD_KMH     (-0.30f)
#define VDC_CREEP_HOLD_FAIL_MS          (500U)
#define VDC_CREEP_BRK_HANDOVER_PCT      (25.0f)   /* Brake-release pre-load handover zone */
#define VDC_CREEP_GRADE_HANDOVER_PCT    (1.5f)    /* Min opposing grade % for brake handover */

#define VDC_MAX_WHEEL_TRQ_POWER_NM  (2200.0f)
#define VDC_MAX_WHEEL_TRQ_ECO_NM    (1650.0f)
#define VDC_TRQ_RISE_RATE_NM_PER_S  (1800.0f)
#define VDC_TRQ_FALL_RATE_NM_PER_S  (3600.0f)
#define VDC_TRQ_JERK_LIMIT_NM_S2    (12000.0f) /* S-curve jerk bound */

/* Electric regen smoothness & low-speed fade-out */
#define VDC_REGEN_MAX_TRQ_NM        (900.0f)
#define VDC_REGEN_FADE_START_KMH    (5.0f)
#define VDC_REGEN_STEP_RATE_NM_S    (1200.0f)
/* Gen 2 smoothness: fault derate factor rate limits (per second), pending calibration */
#define VDC_DERATE_DOWN_RATE_PER_S  (1.5f)
#define VDC_DERATE_UP_RATE_PER_S    (0.5f)
/* Gen 2 smoothness: final per-motor wheel torque slew limit outside shift / isolation (Nm/s) */
#define VDC_OUT_SLEW_NM_S           (1200.0f)
/* Per-motor limit while a 2-gear shift or single-motor isolation ramp is active (Nm/s) */
#define VDC_OUT_SLEW_SHIFT_NM_S     (16000.0f)

/* 4-motor Windrose e-axle gear ratios */
#define VDC_GEAR_RATIO_2SPD_LOW     (63.849f)
#define VDC_GEAR_RATIO_2SPD_HIGH    (16.566f)
#define VDC_GEAR_RATIO_FIXED        (14.577f)
#define VDC_MOTOR_NOMINAL_MAX_NM    (450.0f)

/* Dual-circuit air brake minimum safe pressure (kPa) */
#define VDC_AIR_BRAKE_MIN_KPA       (550.0f)

typedef struct {
    vdc_mcu_variant_t variant;
    const char       *name;
    float             overtemp_derate_start_c;
    float             overtemp_cutoff_c;
    uint8_t           pump_pwm_min_pct;
    uint8_t           pump_pwm_max_pct;
    float             pump_full_temp_c;
} vdc_mcu_profile_t;

/*
 * Thermal cutoffs 78 C / 95 C are factory-sourced from C_FD_VehCfg_MCUType_enum
 * (legacy_simulink_vdc_cn.c L123214-L123218). Derate-start ramps are
 * Gen 2 design around those cutoffs (not a separate factory constant).
 */
static inline vdc_mcu_profile_t vdc_get_mcu_profile(vdc_mcu_variant_t variant)
{
    vdc_mcu_profile_t p;
    /* One worldwide image: VendorA and VendorB selected per motor by F010[15..18].
     * Generic and illegal brands stay on the UNKNOWN envelope. */
    if (variant == VDC_MCU_VENDOR_B) {
        p.variant                 = VDC_MCU_VENDOR_B;
        p.name                    = "VendorB_Legacy";
        p.overtemp_derate_start_c = 70.0f;
        p.overtemp_cutoff_c       = 78.0f;
        p.pump_pwm_min_pct        = 60U;
        p.pump_pwm_max_pct        = 90U;
        p.pump_full_temp_c        = 40.0f;
    } else if (variant == VDC_MCU_VENDOR_A) {
        p.variant                 = VDC_MCU_VENDOR_A;
        p.name                    = "VendorA_Std";
        p.overtemp_derate_start_c = 85.0f;
        p.overtemp_cutoff_c       = 95.0f; /* factory MCUType!=0 */
        p.pump_pwm_min_pct        = 20U;
        p.pump_pwm_max_pct        = 100U;
        p.pump_full_temp_c        = 75.0f;
    } else {
        /* UNKNOWN: fail-safe zero envelope — never silently map to VendorA */
        p.variant                 = VDC_MCU_UNKNOWN;
        p.name                    = "UNKNOWN";
        p.overtemp_derate_start_c = 0.0f;
        p.overtemp_cutoff_c       = 0.0f;
        p.pump_pwm_min_pct        = 0U;
        p.pump_pwm_max_pct        = 0U;
        p.pump_full_temp_c        = 0.0f;
    }
    return p;
}

#endif /* VDC_CONFIG_H */
