/**
 * @file    vdc_sched.c
 * @brief   Windrose VDC Gen 2 Deterministic Task Scheduler
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_sched.h"

void vdc_sched_init(vdc_sched_t *sched)
{
    uint32_t i;
    if (sched == NULL) {
        return;
    }
    sched->enabled = false;
    sched->sys_tick_ms = 0U;
    for (i = 0U; i < (uint32_t)VDC_TASK_COUNT; i++) {
        sched->run_count[i]     = 0U;
        sched->overrun_count[i] = 0U;
        sched->in_progress[i]   = false;
        sched->callbacks[i]     = NULL;
    }
}

void vdc_sched_set_enable(vdc_sched_t *sched, bool enable)
{
    if (sched != NULL) {
        sched->enabled = enable;
    }
}

bool vdc_sched_register(vdc_sched_t *sched, vdc_task_id_t id, vdc_task_fn_t fn)
{
    if ((sched == NULL) || ((uint32_t)id >= (uint32_t)VDC_TASK_COUNT)) {
        return false;
    }
    sched->callbacks[id] = fn;
    return true;
}

void vdc_sched_dispatch(vdc_sched_t *sched, vdc_task_id_t id)
{
    if ((sched == NULL) || ((uint32_t)id >= (uint32_t)VDC_TASK_COUNT)) {
        return;
    }
    if (id == VDC_TASK_H1MS) {
        sched->sys_tick_ms++;
    }
    if (!sched->enabled) {
        return;
    }
    if (sched->in_progress[id]) {
        sched->overrun_count[id]++;
        return;
    }
    sched->in_progress[id] = true;
    sched->run_count[id]++;
    if (sched->callbacks[id] != NULL) {
        sched->callbacks[id]();
    }
    sched->in_progress[id] = false;
}

uint32_t vdc_sched_get_ms(const vdc_sched_t *sched)
{
    return (sched != NULL) ? sched->sys_tick_ms : 0U;
}
