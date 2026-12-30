/**
 * @file    vdc_types.h
 * @brief   Windrose VDC Gen 2 Core Types & Safe Math Helpers
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Strict C99, MISRA-C:2012-friendly, zero Simulink headers, zero dynamic memory.
 */
#ifndef VDC_TYPES_H
#define VDC_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define VDC_PRODUCTION_BUILD (1U)

typedef enum {
    VDC_GEAR_N = 0U,
    VDC_GEAR_D = 1U,
    VDC_GEAR_R = 2U
} vdc_gear_t;

typedef enum {
    VDC_MODE_ECO   = 0U,  /* Default startup mode */
    VDC_MODE_POWER = 1U
} vdc_drive_mode_t;

typedef enum {
    VDC_MCU_VENDOR_A        = 0U, /* Vendor A (Standard MCU) */
    VDC_MCU_VENDOR_B = 1U, /* Vendor B (Legacy MCU) */
    VDC_MCU_GENERIC          = 2U, /* Extensible generic MCU profile */
    VDC_MCU_UNKNOWN          = 3U  /* Unconfigured/invalid: fail-safe torque isolation */
} vdc_mcu_variant_t;

/* Explicit per-motor brand aliases */
typedef vdc_mcu_variant_t vdc_mcu_brand_t;
#define VDC_MCU_BRAND_VENDOR_A        (VDC_MCU_VENDOR_A)
#define VDC_MCU_BRAND_VENDOR_B (VDC_MCU_VENDOR_B)
#define VDC_MCU_BRAND_GENERIC          (VDC_MCU_GENERIC)
#define VDC_MCU_BRAND_UNKNOWN          (VDC_MCU_UNKNOWN)

/**
 * 5-level deterministic vehicle fault severity hierarchy (L0 = normal .. L5 = emergency HV off).
 */
typedef enum {
    VDC_FAULT_L0_NONE         = 0U, /* Normal operation, 100% torque */
    VDC_FAULT_L1_WARN         = 1U, /* Warning lamp only, 100% torque */
    VDC_FAULT_L2_DERATE_70    = 2U, /* Mild derate: 70% torque */
    VDC_FAULT_L3_DERATE_40    = 3U, /* Limp-home derate: 40% torque */
    VDC_FAULT_L4_TORQUE_ZERO  = 4U, /* Immediate 0 Nm drive torque, HV kept for steering/brakes */
    VDC_FAULT_L5_EMERG_HV_OFF = 5U  /* Immediate 0 Nm + Emergency HV contactor open */
} vdc_fault_level_t;

/* Safe inline float helpers (no NaN/Inf propagation, no divide-by-zero) */
static inline bool vdc_is_finite_f32(float x)
{
    /* IEEE-754 finite check without math.h dependency: NaN fails x == x, Inf fails (x - x) == 0 */
    return (x == x) && ((x - x) == 0.0f);
}

static inline float vdc_abs_f32(float x)
{
    return (x < 0.0f) ? (-x) : x;
}

static inline float vdc_min_f32(float a, float b)
{
    return (a < b) ? a : b;
}

static inline float vdc_max_f32(float a, float b)
{
    return (a > b) ? a : b;
}

static inline float vdc_clamp_f32(float x, float lo, float hi)
{
    if (!vdc_is_finite_f32(x)) {
        return lo;
    }
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline float vdc_safe_div_f32(float num, float den, float fallback)
{
    if (!vdc_is_finite_f32(num) || !vdc_is_finite_f32(den)) {
        return fallback;
    }
    if (vdc_abs_f32(den) < 1.0e-6f) {
        return fallback;
    }
    return num / den;
}

#endif /* VDC_TYPES_H */
