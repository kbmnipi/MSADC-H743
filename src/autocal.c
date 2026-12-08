/*
 * autocal.c — Шаг 2.5b: прогрев и плановая автокалибровка (Auto-Zero + фоновый
 * REF-CHECK), разнесённые по фазе.
 *
 * Канон API — src/autocal.h; последовательности реле — docs/08_ANALOG_BOARD_MAP.md 1,
 * break-before-make и установление — src/relays.c (через FSM src/decimation.c).
 *
 * Планирование: до истечения AUTOCAL_WARMUP_MS (10 минут от HAL_GetTick()) автозапусков
 * нет (статус WARMUP). На первом проходе после прогрева изначальные сроки считаются
 * от текущего момента: Auto-Zero сразу, REF-CHECK через AUTOCAL_REF_PHASE_MS
 * (половина периода AUTOCAL_PERIOD_MS). Далее каждый запуск передвигает свой срок на
 * полный период, поэтому циклы Auto-Zero и REF-CHECK остаются сдвинутыми по фазе и
 * не накладываются.
 *
 * Занятость: запуск выдаётся только когда дециматор находится в DEC_PHASE_WINDOW и
 * ни Auto-Zero, ни REF-CHECK не выполняются. Если окно занято (ручная калибровка из
 * меню), автозапуск откладывается на AUTOCAL_RETRY_MS и учитывается счётчиком skipped
 * (тихих пропусков нет).
 *
 * Арифметика сроков — разность беззнаковых тиков с приведением к int32_t:
 * (int32_t)(now - due) >= 0 корректна и при переполнении HAL_GetTick().
 */
#include "autocal.h"

#include "decimation.h"

typedef struct {
    uint8_t enabled;
    uint8_t warmup_done;
    uint8_t scheduled;
    uint32_t az_due;
    uint32_t ref_due;
    uint32_t az_triggers;
    uint32_t ref_triggers;
    uint32_t skipped;
    uint32_t errors;
} autocal_state_t;

static autocal_state_t s_ac __attribute__((section(".dtcm_bss")));

static uint32_t due_left(uint32_t now, uint32_t due)
{
    if ((int32_t)(now - due) >= 0) {
        return 0UL;
    }
    return due - now;
}

void autocal_init(uint32_t now)
{
    s_ac.enabled = 1U;
    s_ac.warmup_done = 0U;
    s_ac.scheduled = 0U;
    s_ac.az_due = now;
    s_ac.ref_due = now;
    s_ac.az_triggers = 0UL;
    s_ac.ref_triggers = 0UL;
    s_ac.skipped = 0UL;
    s_ac.errors = 0UL;
}

void autocal_set_enabled(uint8_t on)
{
    s_ac.enabled = (on != 0U) ? 1U : 0U;
    if (s_ac.enabled == 0U) {
        s_ac.scheduled = 0U; /* при возврате к ON сроки считаются заново */
    }
}

uint8_t autocal_enabled(void)
{
    return s_ac.enabled;
}

uint8_t autocal_warmup(void)
{
    return (uint8_t)(s_ac.warmup_done == 0U);
}

uint32_t autocal_warmup_remain_ms(uint32_t now)
{
    if (s_ac.warmup_done != 0U) {
        return 0UL;
    }
    return due_left(now, AUTOCAL_WARMUP_MS);
}

uint8_t autocal_run(uint32_t now)
{
    decimation_status_t st;

    if (now >= AUTOCAL_WARMUP_MS) {
        s_ac.warmup_done = 1U;
    }
    if (s_ac.enabled == 0U) {
        return 0U;
    }
    if (s_ac.warmup_done == 0U) {
        return 0U;
    }
    if (s_ac.scheduled == 0U) {
        s_ac.az_due = now;
        s_ac.ref_due = now + AUTOCAL_REF_PHASE_MS;
        s_ac.scheduled = 1U;
    }

    decimation_get_status(&st);
    if ((st.phase != DEC_PHASE_WINDOW) || (st.az_active != 0U) || (st.ref_active != 0U)) {
        return 0U; /* идёт измерение другого рода или калибровка: перенести сроки */
    }

    if ((int32_t)(now - s_ac.az_due) >= 0) {
        if (decimation_start_auto_zero(false) == 0U) {
            s_ac.az_triggers++;
            s_ac.az_due = now + AUTOCAL_PERIOD_MS;
            return 1U;
        }
        s_ac.skipped++;
        s_ac.az_due = now + AUTOCAL_RETRY_MS;
    }

    if ((int32_t)(now - s_ac.ref_due) >= 0) {
        if (decimation_start_ref_check_quick() == 0U) {
            s_ac.ref_triggers++;
            s_ac.ref_due = now + AUTOCAL_PERIOD_MS;
            return 2U;
        }
        s_ac.skipped++;
        s_ac.ref_due = now + AUTOCAL_RETRY_MS;
    }

    return 0U;
}

uint32_t autocal_az_due_ms(uint32_t now)
{
    if ((s_ac.enabled == 0U) || (s_ac.warmup_done == 0U) || (s_ac.scheduled == 0U)) {
        return 0xFFFFFFFFUL;
    }
    return due_left(now, s_ac.az_due);
}

uint32_t autocal_ref_due_ms(uint32_t now)
{
    if ((s_ac.enabled == 0U) || (s_ac.warmup_done == 0U) || (s_ac.scheduled == 0U)) {
        return 0xFFFFFFFFUL;
    }
    return due_left(now, s_ac.ref_due);
}

uint32_t autocal_az_triggers(void)
{
    return s_ac.az_triggers;
}

uint32_t autocal_ref_triggers(void)
{
    return s_ac.ref_triggers;
}

uint32_t autocal_skipped(void)
{
    return s_ac.skipped;
}

uint32_t autocal_errors(void)
{
    return s_ac.errors;
}
