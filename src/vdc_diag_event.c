/**
 * @file    vdc_diag_event.c
 * @brief   Diagnostic event ring buffer
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_diag_event.h"
#include <string.h>

static vdc_diag_event_log_t g_log;
static uint32_t g_stamp_ms;

void vdc_diag_event_init(void)
{
    (void)memset(&g_log, 0, sizeof(g_log));
    g_stamp_ms = 0U;
}

void vdc_diag_event_log(vdc_diag_event_kind_t kind, uint16_t sid_or_motor,
                        uint16_t nrc_or_code, uint32_t detail)
{
    vdc_diag_event_t *e;
    g_stamp_ms += 10U;
    e = &g_log.ring[g_log.head];
    e->kind = kind;
    e->stamp_ms = g_stamp_ms;
    e->sid_or_motor = sid_or_motor;
    e->nrc_or_code = nrc_or_code;
    e->detail = detail;
    g_log.head = (uint16_t)((g_log.head + 1U) % VDC_DIAG_EVENT_CAP);
    if (g_log.count < VDC_DIAG_EVENT_CAP) {
        g_log.count++;
    }
    g_log.total_logged++;
    if ((kind == VDC_DEVT_UDS_NRC) || (kind == VDC_DEVT_UDS_TIMEOUT) ||
        (kind == VDC_DEVT_UDS_SEC_REJECT) || (kind == VDC_DEVT_BRAND_UNKNOWN) ||
        (kind == VDC_DEVT_BRAND_ADAPT_REJECT) || (kind == VDC_DEVT_CHARGE_FAULT) ||
        (kind == VDC_DEVT_EEPROM_FAIL) ||
        (kind == VDC_DEVT_CREEP_HOLD_FAIL)) {
        g_log.fail_logged++;
    }
}

const vdc_diag_event_log_t *vdc_diag_event_get_log(void)
{
    return &g_log;
}

uint32_t vdc_diag_event_fail_count(void)
{
    return g_log.fail_logged;
}
