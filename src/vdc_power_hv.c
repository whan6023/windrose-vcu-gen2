/**
 * @file    vdc_power_hv.c
 * @brief   Windrose VDC Gen 2 HV Power-On & Contactor State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_power_hv.h"

static uint16_t hv_sat_add_u16(uint16_t a, uint16_t b)
{
    uint32_t s = (uint32_t)a + (uint32_t)b;
    return (s > 65535UL) ? 65535U : (uint16_t)s;
}

static bool precharge_converged(float pack_v, float bus_v)
{
    float delta;
    if ((!vdc_is_finite_f32(pack_v)) || (!vdc_is_finite_f32(bus_v))) {
        return false;
    }
    if (pack_v < VDC_HV_MIN_BUS_VOLT_V) {
        return false;
    }
    delta = vdc_abs_f32(pack_v - bus_v);
    return (delta <= VDC_HV_PRECHARGE_DELTA_V) ||
           (bus_v >= (pack_v * VDC_HV_PRECHARGE_RATIO_MIN));
}

void vdc_hv_init(vdc_hv_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->state                     = VDC_HV_OFF;
    ctx->precharge_elapsed_ms      = 0U;
    ctx->weld_detect_ms            = 0U;
    ctx->precharge_timeout_latched = false;
    ctx->contactor_weld_latched    = false;
}

void vdc_hv_step(vdc_hv_ctx_t *ctx, const vdc_hv_in_t *in,
                 uint16_t dt_ms, vdc_hv_out_t *out)
{
    bool hard_emerg;
    bool any_contactor_cmd_open;
    bool weld_detected_now;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    hard_emerg = (!in->hvil_closed) ||
                 in->isolation_lv3_fault ||
                 in->emerg_hv_off_req ||
                 (in->fault_level == VDC_FAULT_L5_EMERG_HV_OFF);

    /* Contactor stick/weld detection when contactors are commanded open */
    any_contactor_cmd_open = (ctx->state == VDC_HV_OFF) ||
                             (ctx->state == VDC_HV_LV_WAKE) ||
                             (ctx->state == VDC_HV_EMERG_OFF);
    weld_detected_now = any_contactor_cmd_open &&
                        (in->main_pos_fb_closed || in->main_neg_fb_closed || in->prechg_fb_closed);

    if (weld_detected_now) {
        ctx->weld_detect_ms = hv_sat_add_u16(ctx->weld_detect_ms, dt_ms);
        if (ctx->weld_detect_ms >= VDC_HV_WELD_DETECT_MS) {
            ctx->contactor_weld_latched = true;
        }
    } else {
        ctx->weld_detect_ms = 0U;
    }

    /* Immediate emergency transition from any state */
    if (hard_emerg || ctx->contactor_weld_latched) {
        ctx->state = VDC_HV_EMERG_OFF;
        ctx->precharge_elapsed_ms = 0U;
    } else {
        switch (ctx->state) {
            case VDC_HV_OFF:
                if (in->key_on) {
                    ctx->state = VDC_HV_LV_WAKE;
                }
                break;

            case VDC_HV_LV_WAKE:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                } else if (in->start_req && (!ctx->precharge_timeout_latched)) {
                    ctx->precharge_elapsed_ms = 0U;
                    ctx->state = VDC_HV_PRECHARGE;
                }
                break;

            case VDC_HV_PRECHARGE:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                    ctx->precharge_elapsed_ms = 0U;
                } else {
                    ctx->precharge_elapsed_ms = hv_sat_add_u16(ctx->precharge_elapsed_ms, dt_ms);
                    if (precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->state = (in->fault_level >= VDC_FAULT_L2_DERATE_70)
                                         ? VDC_HV_LIMP
                                         : VDC_HV_READY;
                    } else if (ctx->precharge_elapsed_ms >= VDC_HV_PRECHARGE_TIMEOUT_MS) {
                        ctx->precharge_timeout_latched = true;
                        ctx->state = VDC_HV_EMERG_OFF;
                    }
                }
                break;

            case VDC_HV_READY:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                } else if (in->fault_level >= VDC_FAULT_L2_DERATE_70) {
                    ctx->state = VDC_HV_LIMP;
                }
                break;

            case VDC_HV_LIMP:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                } else if (in->fault_level <= VDC_FAULT_L1_WARN) {
                    ctx->state = VDC_HV_READY;
                }
                break;

            case VDC_HV_EMERG_OFF:
            default:
                /* Require full key-off cycle and cleared faults to leave EMERG_OFF */
                if ((!in->key_on) && (!ctx->contactor_weld_latched)) {
                    ctx->precharge_timeout_latched = false;
                    ctx->state = VDC_HV_OFF;
                }
                break;
        }
    }

    /* Output relay commands strictly from state */
    out->state                   = ctx->state;
    out->cmd_main_pos_close      = false;
    out->cmd_main_neg_close      = false;
    out->cmd_prechg_close        = false;
    out->hv_ready                = false;
    out->precharge_timeout_fault = ctx->precharge_timeout_latched;
    out->contactor_weld_fault    = ctx->contactor_weld_latched;

    if (ctx->state == VDC_HV_PRECHARGE) {
        out->cmd_main_neg_close = true;
        out->cmd_prechg_close   = true;
    } else if ((ctx->state == VDC_HV_READY) || (ctx->state == VDC_HV_LIMP)) {
        out->cmd_main_neg_close = true;
        out->cmd_main_pos_close = true;
        out->hv_ready           = true;
    }
}
