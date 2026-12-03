/*
 * autocal.h — Шаг 2.5b: прогрев и автокалибровка.
 *
 * Канон: docs/01_SYSTEM_STRATEGY.md 6-7, docs/04_MCU_ARCHITECTURE.md 5-6.
 *
 * Прогрев: первые AUTOCAL_WARMUP_MS (10 минут от HAL_GetTick()) показывается
 * статус WARMUP; автокалибровка (Auto-Zero и фоновый REF-CHECK) не запускается.
 * Ручные запуски из меню при этом доступны — ограничение только на автозапуск.
 *
 * После прогрева, при AUTOCAL ON, каждые AUTOCAL_PERIOD_MS (~45 с, диапазон
 * 40..60 с) запускаются:
 *   Auto-Zero    : DA3 off -> DA4 on -> M = 80 -> DA4 off -> DA3 on
 *   REF-CHECK    : DA3 off -> DA9 on -> N = 80 (100 мс) -> DA9 off -> DA3 on
 * разнесённо по фазе: REF-CHECK стартует на половине периода позже Auto-Zero,
 * поэтому калибровочные процедуры не накладываются и между ними остаётся окно
 * измерения. Фоновый REF-CHECK обновляет K только в DTCM и зеркале Backup SRAM
 * (без записей во Flash).
 *
 * Модуль не содержит ISR и задержек: autocal_run(now) вызывается из главного цикла
 * и только выдаёт запросы в decimation (FSM реле и установление — там и в relays.c).
 */
#ifndef AUTOCAL_H
#define AUTOCAL_H

#include <stdint.h>

#define AUTOCAL_WARMUP_MS 600000U /* 10 минут прогрева */
#define AUTOCAL_PERIOD_MS 45000U  /* цикл автокалибровки: 40..60 с */
#define AUTOCAL_REF_PHASE_MS 22500U /* сдвиг REF-CHECK внутри цикла (половина периода) */
#define AUTOCAL_RETRY_MS 5000U    /* повторить запуск, если decimation занята */

/* Сброс состояния и планирования; now = HAL_GetTick() на старте приложения.
   AUTO CAL по умолчанию ON. */
void autocal_init(uint32_t now);

/* Переключатель меню AUTO CAL: ON/OFF (по умолчанию ON) */
void autocal_set_enabled(uint8_t on);
uint8_t autocal_enabled(void);

/* 1 = идёт прогрев (первые AUTOCAL_WARMUP_MS) */
uint8_t autocal_warmup(void);
uint32_t autocal_warmup_remain_ms(uint32_t now);

/* Плановые запуски. now = HAL_GetTick(). 0 = ничего не запущено,
   1 = запущен Auto-Zero, 2 = запущен фоновый REF-CHECK. */
uint8_t autocal_run(uint32_t now);

uint32_t autocal_az_due_ms(uint32_t now);  /* мс до следующего планового Auto-Zero */
uint32_t autocal_ref_due_ms(uint32_t now); /* мс до следующего планового REF-CHECK */
uint32_t autocal_az_triggers(void);
uint32_t autocal_ref_triggers(void);
uint32_t autocal_skipped(void);   /* пропуски из-за занятости decimation */
uint32_t autocal_errors(void);

#endif /* AUTOCAL_H */
