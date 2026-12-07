/*
 * relays.h — Шаг 2.5b: управление тремя реле аналоговой платы (PLA140).
 *
 * Канон: docs/HARDWARE_CONNECTIONS.md 3, docs/08_ANALOG_BOARD_MAP.md 1
 * (матрица состояний реле по режимам).
 *
 *   PE9 = AD6 -> DA3 (входной ключ U_in -> 1—1′)   LOW = вход подключён
 *   PE7 = AD7 -> DA4 (авто-нуль 1—1′ на «мекку»)   LOW = замкнуто
 *   PE8 = AD8 -> DA9 (U_ион через R17 = 1.0000 кОм)  LOW = замкнуто
 * Все — GPIO Output push-pull, активный LOW (оптореле открыто при HIGH).
 *
 * ИНВАРИАНТ: одновременно LOW может быть только одно из трёх реле. Смена
 * режима выполняется строго break-before-make неблокирующим FSM:
 *   1) все три пина -> HIGH (разомкнуто), пауза >= RELAYS_BREAK_MS (15 мс);
 *   2) замыкается целевое реле, пауза установления >= RELAYS_SETTLE_MS (100 мс);
 *   3) relays_ready() = 1 — можно потреблять отсчёты.
 * relays_run() вызывается из главного цикла (модуль не содержит ISR); замеры
 * во время переключения запрещены (relays_switching() / relays_ready()).
 *
 * Стартовое состояние: PE9 = LOW (вход подключён) сразу, PE7/PE8 = HIGH до
 * перевода в Output — реле не замыкаются в момент инициализации GPIO.
 */
#ifndef RELAYS_H
#define RELAYS_H

#include <stdint.h>

#define RELAYS_BREAK_MS  15U  /* пауза "все разомкнуто" при смене режима */
#define RELAYS_SETTLE_MS 100U /* установление после замыкания целевого реле */

typedef enum {
    RELAYS_OFF = 0,     /* все разомкнуты (служебное состояние, не режим измерения) */
    RELAYS_MEASURE = 1, /* DA3 = LOW: U_in -> 1—1′ (штатное измерение) */
    RELAYS_ZERO = 2,    /* DA4 = LOW: 1—1′ на «мекку» (Auto-Zero) */
    RELAYS_REF = 3,     /* DA9 = LOW: U_ион -> R17 -> 1—1′ (REF-CHECK) */
    RELAYS_MODE_COUNT = 4
} relays_mode_t;

/* 0 = OK; 1 = ошибка (счётчик relays_errors()) */
uint8_t relays_init(void);

/* Запрос целевого режима. 0 = принято, 1 = неверный режим. */
uint8_t relays_request(relays_mode_t mode);

/* Неблокирующий шаг FSM (вызывать на каждом проходе главного цикла). */
void relays_run(void);

relays_mode_t relays_requested(void); /* целевой режим */
relays_mode_t relays_active(void);    /* какое реле реально замкнуто (RELAYS_OFF = ни одно) */
uint8_t relays_switching(void);       /* 1 = идёт break или установление */
uint8_t relays_ready(void);           /* 1 = целевой режим установлен, замер разрешён */
uint32_t relays_switch_ms(void);      /* мс, прошедшие с начала перехода */

/* Телеметрия уровней: бит0 = PE9 (DA3) LOW, бит1 = PE7 (DA4) LOW, бит2 = PE8 (DA9) LOW.
   Штатное измерение -> 0b001 (PE9 LOW, PE7 HIGH, PE8 HIGH). */
uint8_t relays_levels(void);

uint32_t relays_transitions(void);
uint32_t relays_lock_violations(void); /* случаев "два реле LOW одновременно" по IDR = 0 */
uint32_t relays_errors(void);

#endif /* RELAYS_H */
