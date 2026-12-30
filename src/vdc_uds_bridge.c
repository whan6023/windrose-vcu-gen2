/**
 * @file    vdc_uds_bridge.c
 * @brief   Protected UDS Diagnostic & Flashing Bridge Implementation (ISO 15765-2)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-30
 *
 * Implements a zero-heap, non-blocking, ISO-TP-aware UDS diagnostic and flash
 * programming bridge between CAN_CTRL_A (CANFD7) and the downstream powertrain
 * classic CAN buses (CAN_CTRL_D / CAN_CTRL_E / CAN_CTRL_F).
 *
 * Key reliability mechanisms for ~3-minute MCU flash transfers:
 *   1. Strict ISO 15765-2 PCI state tracking per direction (SF / FF / CF / FC).
 *   2. Exact Block Size (BS) and Separation Time (STmin: 0..127 ms and
 *      0xF1..0xF9 100..900 us) enforcement on Consecutive Frames.
 *   3. Flow Control WAIT (FS=1) pauses CF drainage and resets N_Bs up to
 *      WFTmax; Flow Control OVFLW (FS=2) aborts cleanly and flushes stale CFs.
 *   4. Bounded ring buffers with BSW TX backpressure retry (never drops a CF
 *      if the BSW mailbox is momentarily full; retries on the next 1 ms tick).
 *   5. Continuous safety gate enforcement (speed, gear, EPB, drive request)
 *      and 1 ms watchdog servicing with zero busy-wait loops.
 */
#include "vdc_uds_bridge.h"
#include "vdc_diag_uds.h"
#include <string.h>

/* ==================== Allowlisted Powertrain ECU Table ==================== */
/* Source: Windrose ECU Catalog (repo-team/telematics/windrose_software_flasher.py
 * / obd-readonly-pack/uds-addresses.csv). Physical request = 0x18DA{SA}F1,
 * physical response = 0x18DAF1{SA}. VDC (0x27) is intentionally excluded. */
static const vdc_bridge_ecu_desc_t k_allowlist[VDC_BRIDGE_ECU_COUNT] = {
    /* Powertrain Drive Inverters — CAN_CTRL_D (ch 3, PCAN4, 500 kbit/s Classic) */
    { 0x01U, 0x74U, 0x18DA74F1UL, 0x18DAF174UL, VDC_CAN_CTRL_D, true  }, /* MCU1 */
    { 0x02U, 0x75U, 0x18DA75F1UL, 0x18DAF175UL, VDC_CAN_CTRL_D, true  }, /* MCU2 */
    { 0x03U, 0x76U, 0x18DA76F1UL, 0x18DAF176UL, VDC_CAN_CTRL_D, true  }, /* MCU3 */
    { 0x04U, 0x77U, 0x18DA77F1UL, 0x18DAF177UL, VDC_CAN_CTRL_D, true  }, /* MCU4 */
    /* Aux HV & Power Distribution — CAN_CTRL_E (ch 4, PCAN3, 500 kbit/s Classic) */
    { 0x05U, 0x78U, 0x18DA78F1UL, 0x18DAF178UL, VDC_CAN_CTRL_E, true  }, /* PDU */
    { 0x06U, 0x6FU, 0x18DA6FF1UL, 0x18DAF16FUL, VDC_CAN_CTRL_E, true  }, /* DCDC1 */
    /* DCDC2: catalog SA is 0x70 while cyclic telemetry uses 0x180127D6; mark
     * sa_verified=false until bench-verified on a physical truck. */
    { 0x07U, 0x70U, 0x18DA70F1UL, 0x18DAF170UL, VDC_CAN_CTRL_E, false }, /* DCDC2 */
    /* Battery Pack Cell Monitoring Units — CAN_CTRL_F (ch 5, PCAN2, 500 kbit/s Classic) */
    { 0x08U, 0x68U, 0x18DA68F1UL, 0x18DAF168UL, VDC_CAN_CTRL_F, true  }, /* CMU1 */
    { 0x09U, 0x69U, 0x18DA69F1UL, 0x18DAF169UL, VDC_CAN_CTRL_F, true  }, /* CMU2 */
    { 0x0AU, 0x6AU, 0x18DA6AF1UL, 0x18DAF16AUL, VDC_CAN_CTRL_F, true  }, /* CMU3 */
    { 0x0BU, 0x6BU, 0x18DA6BF1UL, 0x18DAF16BUL, VDC_CAN_CTRL_F, true  }, /* CMU4 */
    { 0x0CU, 0x6CU, 0x18DA6CF1UL, 0x18DAF16CUL, VDC_CAN_CTRL_F, true  }, /* CMU5 */
    { 0x0DU, 0x6DU, 0x18DA6DF1UL, 0x18DAF16DUL, VDC_CAN_CTRL_F, true  }  /* CMU6 */
};

/* ==================== ISO 15765-2 Direction State ====================
 *
 * State transition diagram per direction (Host->Target and Target->Host):
 *
 *   [TP_DIR_IDLE]
 *        |  TX First Frame (FF, 0x1x) with payload_in_ff < total_len
 *        v
 *   [TP_DIR_WAIT_FC] <--- (BS > 0 and block_rem reaches 0 after CF TX) ---+
 *        |  RX Flow Control FS=0 (CTS): load BS, STmin, reset WFT/N_Bs    |
 *        |  RX Flow Control FS=1 (WAIT): reset N_Bs, wft++ (abort >WFTmax)|
 *        |  RX Flow Control FS=2 (OVFLW) or N_Bs >= 1000 ms: abort->IDLE  |
 *        v                                                                |
 *   [TP_DIR_SEND_CF] -- TX CF (0x2x) when stmin_accum_us >= stmin_us -----+
 *        |  sent_bytes >= total_len (final CF transmitted)
 *        v
 *   [TP_DIR_IDLE]
 *
 * Physical units:
 *   - Vehicle speed gate : km/h (standstill <= 0.5 km/h)
 *   - Lease & N_Bs timer : milliseconds [ms], stepped by 1 ms scheduler
 *   - STmin pacing       : microseconds [us] (0..127,000 us or 100..900 us)
 */

/** Per-direction ISO-TP multi-frame pacing state. */
typedef enum {
    TP_DIR_IDLE    = 0U, /**< No multi-frame transfer in progress */
    TP_DIR_WAIT_FC = 1U, /**< FF or BS-boundary CF sent; holding CFs until FC(CTS) */
    TP_DIR_SEND_CF = 2U  /**< FC(CTS) active; pacing CFs per BS and STmin */
} tp_dir_state_t;

/** Bounded FIFO for one forwarding direction. */
typedef struct {
    vdc_can_frame_t items[VDC_BRIDGE_FIFO_DEPTH];
    uint8_t         head;
    uint8_t         tail;
    uint8_t         count;
} bridge_fifo_t;

/** ISO-TP pacing context for one forwarding direction. */
typedef struct {
    tp_dir_state_t state;
    uint32_t       total_len;       /**< Total payload bytes declared in FF */
    uint32_t       sent_bytes;      /**< Payload bytes forwarded so far */
    uint8_t        block_size;      /**< Negotiated BS (0 = unlimited) */
    uint8_t        block_rem;       /**< CFs remaining in current block */
    uint32_t       stmin_us;        /**< Negotiated STmin [us] */
    uint32_t       stmin_accum_us;  /**< Elapsed time since last CF TX [us] */
    uint16_t       fc_wait_ms;      /**< N_Bs timer waiting for FC [ms] */
    uint8_t        wft_count;       /**< Consecutive FS=1 WAIT frames received */
    uint8_t        expect_sn;       /**< Expected next CF sequence number (0..15) */
} tp_dir_ctx_t;

/* ==================== Module Static State ==================== */

static vdc_bridge_stats_t          g_stats;
static vdc_bridge_safety_t         g_safety;
static const vdc_bridge_ecu_desc_t *g_target;
static bool                        g_host_uses_canfd;
static bridge_fifo_t               g_q_to_target; /**< CAN_CTRL_A -> Powertrain CAN */
static bridge_fifo_t               g_q_to_host;   /**< Powertrain CAN -> CAN_CTRL_A */
static tp_dir_ctx_t                g_tp_to_target;
static tp_dir_ctx_t                g_tp_to_host;
static vdc_bridge_wdg_cb_t         g_wdg_cb;

/* ==================== FIFO Helpers ==================== */

static void fifo_reset(bridge_fifo_t *q)
{
    q->head  = 0U;
    q->tail  = 0U;
    q->count = 0U;
}

static bool fifo_push(bridge_fifo_t *q, const vdc_can_frame_t *f)
{
    if (q->count >= VDC_BRIDGE_FIFO_DEPTH) {
        return false;
    }
    q->items[q->tail] = *f;
    q->tail = (uint8_t)((q->tail + 1U) & (VDC_BRIDGE_FIFO_DEPTH - 1U));
    q->count++;
    return true;
}

static const vdc_can_frame_t *fifo_peek(const bridge_fifo_t *q)
{
    if (q->count == 0U) {
        return NULL;
    }
    return &q->items[q->head];
}

static void fifo_pop(bridge_fifo_t *q)
{
    if (q->count == 0U) {
        return;
    }
    q->head = (uint8_t)((q->head + 1U) & (VDC_BRIDGE_FIFO_DEPTH - 1U));
    q->count--;
}

/** Flush queued Consecutive Frames (0x2x) after an ISO-TP abort (FS=2 / N_Bs / WFTmax). */
static void fifo_drop_pending_cfs(bridge_fifo_t *q)
{
    while (q->count > 0U) {
        const vdc_can_frame_t *front = fifo_peek(q);
        if ((front != NULL) && (front->dlc >= 1U) && ((front->data[0] & 0xF0U) == 0x20U)) {
            fifo_pop(q);
        } else {
            break;
        }
    }
}

/* ==================== ISO 15765-2 Helpers ==================== */

static void tp_dir_reset(tp_dir_ctx_t *tp)
{
    (void)memset(tp, 0, sizeof(*tp));
    tp->state     = TP_DIR_IDLE;
    tp->expect_sn = 1U;
}

/**
 * Decode ISO 15765-2 Table 18 STmin byte into microseconds.
 *   - 0x00..0x7F : 0..127 ms
 *   - 0xF1..0xF9 : 100..900 us
 *   - Reserved   : clamped to 127 ms per ISO 15765-2 safety rule
 */
static uint32_t decode_stmin_us(uint8_t raw)
{
    if (raw <= 0x7FU) {
        return (uint32_t)raw * 1000UL;
    }
    if ((raw >= 0xF1U) && (raw <= 0xF9U)) {
        return (uint32_t)(raw - 0xF0U) * 100UL;
    }
    return 127000UL; /* ISO 15765-2: reserved values treated as maximum 127 ms */
}

/**
 * Parse First Frame total payload length and bytes carried inside the FF itself.
 * Supports both Classic 12-bit FF (length 8..4095) and CAN-FD 32-bit FF (pci_lo==0, b1==0).
 */
static void parse_ff_lengths(const vdc_can_frame_t *f, uint32_t *out_total, uint32_t *out_in_ff)
{
    uint32_t len12 = (uint32_t)(((uint32_t)(f->data[0] & 0x0FU) << 8U) | f->data[1]);
    if ((len12 == 0UL) && (f->dlc >= 6U)) {
        /* ISO 15765-2 32-bit First Frame escape sequence (bytes 2..5 big-endian) */
        *out_total = ((uint32_t)f->data[2] << 24U) |
                     ((uint32_t)f->data[3] << 16U) |
                     ((uint32_t)f->data[4] << 8U)  |
                     (uint32_t)f->data[5];
        *out_in_ff = (f->dlc > 6U) ? (uint32_t)(f->dlc - 6U) : 0UL;
    } else {
        *out_total = len12;
        *out_in_ff = (f->dlc > 2U) ? (uint32_t)(f->dlc - 2U) : 0UL;
    }
}

/**
 * Apply an incoming Flow Control frame (0x3x) to the OPPOSITE direction's
 * multi-frame sender context.
 */
static void tp_apply_rx_fc(tp_dir_ctx_t *sender_tp, bridge_fifo_t *sender_q, const vdc_can_frame_t *fc)
{
    uint8_t fs;
    if (fc->dlc < 3U) {
        return;
    }
    fs = (uint8_t)(fc->data[0] & 0x0FU);
    if (fs == 0x00U) {
        /* FS = 0: ContinueToSend (CTS) */
        g_stats.fc_cts_count++;
        if (sender_tp->state != TP_DIR_IDLE) {
            sender_tp->block_size     = fc->data[1];
            sender_tp->block_rem      = fc->data[1]; /* 0 = unlimited */
            sender_tp->stmin_us       = decode_stmin_us(fc->data[2]);
            /* Allow first CF of the new block immediately upon CTS arrival */
            sender_tp->stmin_accum_us = sender_tp->stmin_us;
            sender_tp->fc_wait_ms     = 0U;
            sender_tp->wft_count      = 0U;
            sender_tp->state          = TP_DIR_SEND_CF;
        }
    } else if (fs == 0x01U) {
        /* FS = 1: WAIT — hold CFs and refresh N_Bs timer up to WFTmax */
        g_stats.fc_wait_count++;
        if (sender_tp->state != TP_DIR_IDLE) {
            sender_tp->fc_wait_ms = 0U;
            sender_tp->wft_count++;
            sender_tp->state = TP_DIR_WAIT_FC;
            if (sender_tp->wft_count > VDC_BRIDGE_WFT_MAX_DEFAULT) {
                g_stats.wft_overflow_count++;
                tp_dir_reset(sender_tp);
                fifo_drop_pending_cfs(sender_q);
            }
        }
    } else if (fs == 0x02U) {
        /* FS = 2: Overflow (OVFLW) — abort active multi-frame transfer cleanly */
        g_stats.fc_ovflw_count++;
        tp_dir_reset(sender_tp);
        fifo_drop_pending_cfs(sender_q);
    }
}

/** Check whether the current vehicle safety snapshot permits bridge operation. */
static vdc_uds_bridge_abort_t check_safety_interlocks(void)
{
    if (vdc_abs_f32(g_safety.veh_speed_kmh) > VDC_BRIDGE_MAX_SPEED_KMH) {
        return VDC_BRIDGE_ABORT_SAFETY_SPEED;
    }
    if (g_safety.logic_gear != VDC_GEAR_N) {
        return VDC_BRIDGE_ABORT_SAFETY_GEAR;
    }
    if (!g_safety.epb_applied) {
        return VDC_BRIDGE_ABORT_SAFETY_EPB;
    }
    if (g_safety.drive_requested) {
        return VDC_BRIDGE_ABORT_SAFETY_DRIVE;
    }
    return VDC_BRIDGE_ABORT_NONE;
}

/**
 * Drain up to VDC_BRIDGE_MAX_TX_PER_1MS frames from one FIFO onto dst_ctrl,
 * honoring ISO-TP FF->WAIT_FC, BS, STmin, and BSW TX queue backpressure.
 */
static void drain_direction_1ms(bridge_fifo_t *q,
                                tp_dir_ctx_t *tp,
                                vdc_can_ctrl_t dst_ctrl,
                                uint32_t *tx_counter)
{
    uint8_t sent_this_tick = 0U;

    /* Advance timers by 1 ms (1,000 us) */
    if (tp->state == TP_DIR_WAIT_FC) {
        if (tp->fc_wait_ms < 60000U) {
            tp->fc_wait_ms++;
        }
        if (tp->fc_wait_ms >= VDC_BRIDGE_N_BS_TIMEOUT_MS) {
            /* Receiver failed to send Flow Control within N_Bs -> abort cleanly */
            g_stats.n_bs_timeout_count++;
            tp_dir_reset(tp);
            fifo_drop_pending_cfs(q);
        }
    } else if (tp->state == TP_DIR_SEND_CF) {
        if (tp->stmin_accum_us < 1000000UL) {
            tp->stmin_accum_us += 1000UL;
        }
    }

    while ((q->count > 0U) && (sent_this_tick < VDC_BRIDGE_MAX_TX_PER_1MS)) {
        const vdc_can_frame_t *f = fifo_peek(q);
        uint8_t pci_type;
        if ((f == NULL) || (f->dlc < 1U)) {
            fifo_pop(q);
            continue;
        }
        pci_type = (uint8_t)(f->data[0] & 0xF0U);

        if (pci_type == 0x20U) {
            /* Consecutive Frame: strictly gated by FC(CTS), BS, and STmin */
            if (tp->state != TP_DIR_SEND_CF) {
                break; /* Hold CF until FC(CTS) arrives */
            }
            if ((tp->stmin_us > 0UL) && (tp->stmin_accum_us < tp->stmin_us)) {
                break; /* Wait for STmin separation time */
            }
        }

        /* Attempt BSW / CAN controller transmit; keep frame in FIFO on backpressure */
        if (!vdc_can_if_tx(dst_ctrl, f)) {
            g_stats.tx_retry_count++;
            break;
        }

        /* Frame successfully handed off to CAN controller */
        sent_this_tick++;
        (*tx_counter)++;

        if (pci_type == 0x10U) {
            /* First Frame sent -> enter WAIT_FC for receiver Flow Control */
            uint32_t total = 0UL;
            uint32_t in_ff = 0UL;
            parse_ff_lengths(f, &total, &in_ff);
            tp_dir_reset(tp);
            tp->total_len  = total;
            tp->sent_bytes = in_ff;
            tp->state      = (in_ff < total) ? TP_DIR_WAIT_FC : TP_DIR_IDLE;
        } else if (pci_type == 0x20U) {
            /* Consecutive Frame sent -> advance byte count, STmin, and BS counter */
            uint32_t payload = (f->dlc > 1U) ? (uint32_t)(f->dlc - 1U) : 0UL;
            tp->sent_bytes += payload;
            tp->expect_sn   = (uint8_t)((tp->expect_sn + 1U) & 0x0FU);
            tp->stmin_accum_us = 0UL;

            if (tp->sent_bytes >= tp->total_len) {
                /* Multi-frame transfer complete */
                tp_dir_reset(tp);
            } else if (tp->block_size > 0U) {
                if (tp->block_rem > 0U) {
                    tp->block_rem--;
                }
                if (tp->block_rem == 0U) {
                    /* End of block reached -> pause until next FC(CTS) */
                    tp->state      = TP_DIR_WAIT_FC;
                    tp->fc_wait_ms = 0U;
                }
            }
        } else if (pci_type == 0x00U) {
            /* Single Frame resets any stale multi-frame context */
            tp_dir_reset(tp);
        }

        fifo_pop(q);
    }
}

/* ==================== Public API ==================== */

void vdc_uds_bridge_init(void)
{
    (void)memset(&g_stats, 0, sizeof(g_stats));
    (void)memset(&g_safety, 0, sizeof(g_safety));
    g_stats.state            = VDC_BRIDGE_ST_IDLE;
    g_stats.last_abort       = VDC_BRIDGE_ABORT_NONE;
    g_stats.lease_timeout_ms = VDC_BRIDGE_DEFAULT_LEASE_MS;
    g_safety.logic_gear      = VDC_GEAR_N;
    g_safety.epb_applied     = false; /* Fail-safe: require explicit parked state */
    g_target                 = NULL;
    g_host_uses_canfd        = true;
    g_wdg_cb                 = NULL;
    fifo_reset(&g_q_to_target);
    fifo_reset(&g_q_to_host);
    tp_dir_reset(&g_tp_to_target);
    tp_dir_reset(&g_tp_to_host);
}

void vdc_uds_bridge_set_wdg_callback(vdc_bridge_wdg_cb_t cb)
{
    g_wdg_cb = cb;
}

void vdc_uds_bridge_update_safety(const vdc_bridge_safety_t *safety)
{
    if (safety == NULL) {
        return;
    }
    g_safety = *safety;
    if (g_stats.state == VDC_BRIDGE_ST_ACTIVE) {
        vdc_uds_bridge_abort_t ab = check_safety_interlocks();
        if (ab != VDC_BRIDGE_ABORT_NONE) {
            vdc_uds_bridge_disable(ab);
        }
    }
}

const vdc_bridge_ecu_desc_t *vdc_uds_bridge_lookup_ecu(uint8_t target_code)
{
    uint32_t i;
    /* Explicitly reject VDC's own SA (0x27) and 0x00 */
    if ((target_code == 0x00U) || (target_code == 0x27U)) {
        return NULL;
    }
    for (i = 0U; i < VDC_BRIDGE_ECU_COUNT; i++) {
        if ((k_allowlist[i].index == target_code) || (k_allowlist[i].sa == target_code)) {
            return &k_allowlist[i];
        }
    }
    return NULL;
}

bool vdc_uds_bridge_enable(uint8_t target_code,
                           bool session_ext,
                           bool sec_unlocked,
                           uint16_t lease_s,
                           uint8_t *out_nrc)
{
    const vdc_bridge_ecu_desc_t *ecu;
    vdc_uds_bridge_abort_t safety_err;
    uint32_t lease_ms;

    if (out_nrc != NULL) {
        *out_nrc = 0x00U;
    }

    /* Gate 1: Extended Diagnostic Session required (ISO 14229 NRC 0x7E) */
    if (!session_ext) {
        if (out_nrc != NULL) { *out_nrc = 0x7EU; }
        return false;
    }

    /* Gate 2: UDS Security Access Level >= 1 required (ISO 14229 NRC 0x33) */
    if (!sec_unlocked) {
        if (out_nrc != NULL) { *out_nrc = 0x33U; }
        return false;
    }

    /* Gate 3: Target ECU must be on the explicit powertrain allowlist (NRC 0x31) */
    ecu = vdc_uds_bridge_lookup_ecu(target_code);
    if (ecu == NULL) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }

    /* Gate 4: Vehicle must be at standstill, Neutral, EPB applied, no drive req (NRC 0x22) */
    safety_err = check_safety_interlocks();
    if (safety_err != VDC_BRIDGE_ABORT_NONE) {
        if (out_nrc != NULL) { *out_nrc = 0x22U; }
        return false;
    }

    /* Compute bounded lease timeout */
    if (lease_s == 0U) {
        lease_ms = VDC_BRIDGE_DEFAULT_LEASE_MS;
    } else {
        uint16_t clamped = lease_s;
        if (clamped < VDC_BRIDGE_MIN_LEASE_S) { clamped = VDC_BRIDGE_MIN_LEASE_S; }
        if (clamped > VDC_BRIDGE_MAX_LEASE_S) { clamped = VDC_BRIDGE_MAX_LEASE_S; }
        lease_ms = (uint32_t)clamped * 1000UL;
    }

    /* Activate bridge and reset queues / ISO-TP state */
    g_target                 = ecu;
    g_stats.state            = VDC_BRIDGE_ST_ACTIVE;
    g_stats.last_abort       = VDC_BRIDGE_ABORT_NONE;
    g_stats.target_index     = ecu->index;
    g_stats.target_sa        = ecu->sa;
    g_stats.target_ctrl      = ecu->target_ctrl;
    g_stats.lease_timeout_ms = lease_ms;
    g_stats.idle_elapsed_ms  = 0UL;
    fifo_reset(&g_q_to_target);
    fifo_reset(&g_q_to_host);
    tp_dir_reset(&g_tp_to_target);
    tp_dir_reset(&g_tp_to_host);
    return true;
}

void vdc_uds_bridge_disable(vdc_uds_bridge_abort_t reason)
{
    g_stats.state           = VDC_BRIDGE_ST_IDLE;
    g_stats.last_abort      = reason;
    g_stats.target_index    = 0U;
    g_stats.target_sa       = 0U;
    g_stats.idle_elapsed_ms = 0UL;
    g_target                = NULL;
    fifo_reset(&g_q_to_target);
    fifo_reset(&g_q_to_host);
    tp_dir_reset(&g_tp_to_target);
    tp_dir_reset(&g_tp_to_host);
}

void vdc_uds_bridge_on_tester_present(void)
{
    if (g_stats.state == VDC_BRIDGE_ST_ACTIVE) {
        g_stats.idle_elapsed_ms = 0UL;
    }
}

bool vdc_uds_bridge_on_can_rx(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame)
{
    vdc_can_frame_t fwd;

    if ((g_stats.state != VDC_BRIDGE_ST_ACTIVE) || (g_target == NULL) || (frame == NULL)) {
        return false;
    }

    /* NEVER hijack VDC's own UDS physical or functional IDs */
    if ((frame->id == VDC_UDS_REQ_PHYS_ID) ||
        (frame->id == VDC_UDS_RESP_ID) ||
        (frame->id == VDC_UDS_REQ_FUNC_ID)) {
        return false;
    }

    /* Direction 1: Host Tester (CAN_CTRL_A) -> Target Powertrain ECU */
    if ((ctrl == VDC_CAN_CTRL_A) && (frame->id == g_target->req_id) && frame->extended) {
        uint8_t pci_type;
        g_stats.idle_elapsed_ms = 0UL;
        g_host_uses_canfd       = frame->canfd;

        /* All downstream powertrain buses (PCAN2/3/4) are Classic 8-byte Extended CAN */
        (void)memset(&fwd, 0, sizeof(fwd));
        fwd.id       = g_target->req_id;
        fwd.extended = true;
        fwd.canfd    = false;
        fwd.dlc      = (frame->dlc > 8U) ? 8U : frame->dlc;
        (void)memcpy(fwd.data, frame->data, fwd.dlc);

        pci_type = (fwd.dlc >= 1U) ? (uint8_t)(fwd.data[0] & 0xF0U) : 0xFFU;
        if (pci_type == 0x30U) {
            /* Tester sent Flow Control for Target -> Host multi-frame response */
            tp_apply_rx_fc(&g_tp_to_host, &g_q_to_host, &fwd);
        }

        if (!fifo_push(&g_q_to_target, &fwd)) {
            g_stats.dropped_frames++;
        }
        return true;
    }

    /* Direction 2: Target Powertrain ECU -> Host Tester (CAN_CTRL_A) */
    if ((ctrl == g_target->target_ctrl) && (frame->id == g_target->resp_id) && frame->extended) {
        uint8_t pci_type;
        g_stats.idle_elapsed_ms = 0UL;

        (void)memset(&fwd, 0, sizeof(fwd));
        fwd.id       = g_target->resp_id;
        fwd.extended = true;
        fwd.canfd    = g_host_uses_canfd;
        fwd.dlc      = (frame->dlc > 8U) ? 8U : frame->dlc;
        (void)memcpy(fwd.data, frame->data, fwd.dlc);

        pci_type = (fwd.dlc >= 1U) ? (uint8_t)(fwd.data[0] & 0xF0U) : 0xFFU;
        if (pci_type == 0x30U) {
            /* Target ECU sent Flow Control for Host -> Target multi-frame request */
            tp_apply_rx_fc(&g_tp_to_target, &g_q_to_target, &fwd);
        }

        if (!fifo_push(&g_q_to_host, &fwd)) {
            g_stats.dropped_frames++;
        }
        return true;
    }

    return false;
}

void vdc_uds_bridge_step_1ms(void)
{
    vdc_uds_bridge_abort_t safety_err;

    if ((g_stats.state != VDC_BRIDGE_ST_ACTIVE) || (g_target == NULL)) {
        return;
    }

    /* 1. Service watchdog on every 1 ms tick during sustained ~3-minute transfers */
    g_stats.watchdog_kicks++;
    if (g_wdg_cb != NULL) {
        g_wdg_cb();
    }

    /* 2. Continuous safety interlock check (immediate abort if truck moves or gear shifts) */
    safety_err = check_safety_interlocks();
    if (safety_err != VDC_BRIDGE_ABORT_NONE) {
        vdc_uds_bridge_disable(safety_err);
        return;
    }

    /* 3. Lease inactivity auto-fallback */
    if (g_stats.idle_elapsed_ms < 0xFFFFFFFFUL) {
        g_stats.idle_elapsed_ms++;
    }
    if (g_stats.idle_elapsed_ms >= g_stats.lease_timeout_ms) {
        vdc_uds_bridge_disable(VDC_BRIDGE_ABORT_TIMEOUT);
        return;
    }

    /* 4. Pace & drain both directions (non-blocking, BS/STmin/FS=1/backpressure safe) */
    drain_direction_1ms(&g_q_to_target, &g_tp_to_target, g_target->target_ctrl,
                        &g_stats.host_to_target_tx);
    drain_direction_1ms(&g_q_to_host, &g_tp_to_host, VDC_CAN_CTRL_A,
                        &g_stats.target_to_host_tx);
}

bool vdc_uds_bridge_is_active(void)
{
    return (g_stats.state == VDC_BRIDGE_ST_ACTIVE);
}

void vdc_uds_bridge_get_stats(vdc_bridge_stats_t *out)
{
    if (out != NULL) {
        *out = g_stats;
    }
}

uint8_t vdc_uds_bridge_format_status(uint8_t *out, uint8_t max_len)
{
    if ((out == NULL) || (max_len < 3U)) {
        return 0U;
    }
    out[0] = (uint8_t)g_stats.state;
    out[1] = g_stats.target_index;
    out[2] = (uint8_t)g_stats.last_abort;
    return 3U;
}
