/**
 * @file    vdc_can_if.c
 * @brief   6-Controller CAN / CAN-FD Transport & Bus-Off Recovery Implementation
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_can_if.h"
#include "vdc_can_passthrough.h"
#include "vdc_uds_bridge.h"
#include <string.h>

#ifdef VDC_TARGET_TC297B_BSW
#include "Abstraction_CAN.h"
extern uint8 F_Servece_CAN_Transmit(CanControllerIdType channel, CANMsgElement_t *messageObj);
extern uint8 F_ASW_GetCANTxDisFlg(CanControllerIdType channel);
#endif

static vdc_can_ctrl_state_t g_can_state[VDC_CAN_CTRL_COUNT];
static bool                 g_can_tx_busy[VDC_CAN_CTRL_COUNT];

uint8_t vdc_canfd_len_to_dlc(uint8_t len)
{
    if (len <= 8U)  { return len; }
    if (len <= 12U) { return 9U;  }
    if (len <= 16U) { return 10U; }
    if (len <= 20U) { return 11U; }
    if (len <= 24U) { return 12U; }
    if (len <= 32U) { return 13U; }
    if (len <= 48U) { return 14U; }
    return 15U;
}

void vdc_can_if_init(void)
{
    (void)memset(g_can_state, 0, sizeof(g_can_state));
    (void)memset(g_can_tx_busy, 0, sizeof(g_can_tx_busy));
}

bool vdc_can_if_tx(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame)
{
    uint32_t i;
    if ((ctrl >= VDC_CAN_CTRL_COUNT) || (frame == NULL)) {
        return false;
    }
    if (g_can_state[ctrl].bus_off || g_can_tx_busy[ctrl]) {
        return false;
    }
    if ((!frame->canfd && (frame->dlc > 8U)) || (frame->dlc > VDC_CAN_MAX_DATA_LEN)) {
        return false;
    }

#ifdef VDC_TARGET_TC297B_BSW
    {
        CanControllerIdType ch = (CanControllerIdType)ctrl;
        uint8 tx_ok;
        if (F_ASW_GetCANTxDisFlg(ch) == 1U) {
            return false;
        }
        if (!frame->canfd) {
            CANMsgElement_t msg;
            (void)memset(&msg, 0, sizeof(msg));
            msg.id       = frame->id;
            msg.extended = frame->extended ? 1U : 0U;
            msg.length   = frame->dlc;
            (void)memcpy(msg.data, frame->data, frame->dlc);
            tx_ok = F_Servece_CAN_Transmit(ch, &msg);
        } else {
            /* U0122-87 root-cause fix: BSW CANFDMsgElement_t requires ISO 11898-1
             * DLC code (0..15), fastBitRate=1 (BRS on 500k/2M CANFD7), and extend flag.
             * Leaving DLC=0 caused TC297 MultiCAN+ to drop/zero-length all CAN-FD
             * periodic TX frames (0x18011727, 0x18F00F27, 0x18FF1A27, 0x18F01127). */
            CANFDMsgElement_t fdmsg;
            (void)memset(&fdmsg, 0, sizeof(fdmsg));
            fdmsg.id          = frame->id;
            fdmsg.extended    = frame->extended ? 1U : 0U;
            fdmsg.extend      = frame->extended ? 1U : 0U;
            fdmsg.remote      = 0U;
            fdmsg.length      = frame->dlc;
            fdmsg.DLC         = vdc_canfd_len_to_dlc(frame->dlc);
            fdmsg.fastBitRate = 1U;
            fdmsg.ESI         = 0U;
            (void)memcpy(fdmsg.data, frame->data, frame->dlc);
            tx_ok = F_Abstr_CANFD_Transmit2Queue(ch, &fdmsg);
        }
        if (tx_ok == 0U) {
            return false; /* Propagate BSW TX queue full for bridge backpressure retry */
        }
    }
#endif

    /* Record latest TX frame per ID in ring for inspection/diagnostics */
    for (i = 0U; i < VDC_CAN_TX_RING_DEPTH; i++) {
        if (!g_can_state[ctrl].tx_valid[i] || (g_can_state[ctrl].tx_buf[i].id == frame->id)) {
            g_can_state[ctrl].tx_buf[i]   = *frame;
            g_can_state[ctrl].tx_valid[i] = true;
            break;
        }
    }
    g_can_state[ctrl].tx_count++;
    vdc_can_pt_on_tx(ctrl, frame);
    return true;
}

bool vdc_can_if_rx_read(vdc_can_ctrl_t ctrl, uint32_t id, vdc_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VDC_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VDC_CAN_RX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].rx_valid[i] && (g_can_state[ctrl].rx_buf[i].id == id)) {
            *out = g_can_state[ctrl].rx_buf[i];
            g_can_state[ctrl].rx_valid[i] = false;
            g_can_state[ctrl].rx_count++;
            return true;
        }
    }
    return false;
}

bool vdc_can_if_rx_pop_any(vdc_can_ctrl_t ctrl, vdc_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VDC_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VDC_CAN_RX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].rx_valid[i]) {
            *out = g_can_state[ctrl].rx_buf[i];
            g_can_state[ctrl].rx_valid[i] = false;
            g_can_state[ctrl].rx_count++;
            return true;
        }
    }
    return false;
}

void vdc_can_if_step_10ms(void)
{
    uint32_t c;
    for (c = 0U; c < (uint32_t)VDC_CAN_CTRL_COUNT; c++) {
        vdc_can_ctrl_state_t *st = &g_can_state[c];
#ifdef VDC_TARGET_TC297B_BSW
        if (F_Abstr_CAN_GetErrorState((CanControllerIdType)c) == CAN_ErrorState_BusOff) {
            st->bus_off = true;
        }
#endif
        if (st->bus_off) {
            uint16_t target_ms = (st->busoff_retries < VDC_BUSOFF_FAST_RETRIES)
                                     ? VDC_BUSOFF_FAST_MS
                                     : VDC_BUSOFF_SLOW_MS;
            if (st->busoff_timer_ms < 60000U) {
                st->busoff_timer_ms = (uint16_t)(st->busoff_timer_ms + 10U);
            }
            if (st->busoff_timer_ms >= target_ms) {
#ifdef VDC_TARGET_TC297B_BSW
                (void)F_Abstr_CAN_RecoverBusOff((CanControllerIdType)c);
#endif
                st->bus_off         = false;
                st->busoff_timer_ms = 0U;
                if (st->busoff_retries < 255U) {
                    st->busoff_retries++;
                }
            }
        }
    }
}

bool vdc_can_if_rx_push(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame)
{
    uint32_t i;
    if ((ctrl >= VDC_CAN_CTRL_COUNT) || (frame == NULL)) {
        return false;
    }
    if (vdc_uds_bridge_on_can_rx(ctrl, frame)) {
        g_can_state[ctrl].rx_count++;
        return true; /* Consumed by protected UDS diagnostic/flashing bridge */
    }
    vdc_can_pt_on_rx(ctrl, frame);
    for (i = 0U; i < VDC_CAN_RX_RING_DEPTH; i++) {
        if (!g_can_state[ctrl].rx_valid[i] || (g_can_state[ctrl].rx_buf[i].id == frame->id)) {
            g_can_state[ctrl].rx_buf[i]   = *frame;
            g_can_state[ctrl].rx_valid[i] = true;
            return true;
        }
    }
    return false;
}

bool vdc_can_if_tx_peek_last(vdc_can_ctrl_t ctrl, uint32_t id, vdc_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VDC_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VDC_CAN_TX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].tx_valid[i] && (g_can_state[ctrl].tx_buf[i].id == id)) {
            *out = g_can_state[ctrl].tx_buf[i];
            return true;
        }
    }
    return false;
}

uint32_t vdc_can_if_get_tx_count(vdc_can_ctrl_t ctrl)
{
    if (ctrl >= VDC_CAN_CTRL_COUNT) {
        return 0UL;
    }
    return g_can_state[ctrl].tx_count;
}

void vdc_can_if_set_busoff(vdc_can_ctrl_t ctrl, bool bus_off)
{
    if (ctrl < VDC_CAN_CTRL_COUNT) {
        g_can_state[ctrl].bus_off = bus_off;
        if (!bus_off) {
            g_can_state[ctrl].busoff_timer_ms = 0U;
        }
    }
}

void vdc_can_if_set_tx_busy(vdc_can_ctrl_t ctrl, bool busy)
{
    if (ctrl < VDC_CAN_CTRL_COUNT) {
        g_can_tx_busy[ctrl] = busy;
    }
}

void vdc_can_pack_u16_le(uint8_t *buf, uint8_t byte_offset, uint16_t val)
{
    if ((buf == NULL) || (byte_offset > 62U)) {
        return;
    }
    buf[byte_offset]      = (uint8_t)(val & 0xFFU);
    buf[byte_offset + 1U] = (uint8_t)((val >> 8U) & 0xFFU);
}

uint16_t vdc_can_unpack_u16_le(const uint8_t *buf, uint8_t byte_offset)
{
    if ((buf == NULL) || (byte_offset > 62U)) {
        return 0U;
    }
    return (uint16_t)((uint16_t)buf[byte_offset] | ((uint16_t)buf[byte_offset + 1U] << 8U));
}

uint8_t vdc_can_xor_checksum(const uint8_t *buf, uint8_t start_byte, uint8_t end_byte)
{
    uint8_t i;
    uint8_t x = 0U;
    if ((buf == NULL) || (start_byte > end_byte) || (end_byte >= VDC_CAN_MAX_DATA_LEN)) {
        return 0U;
    }
    for (i = start_byte; i <= end_byte; i++) {
        x ^= buf[i];
    }
    return x;
}
