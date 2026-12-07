/*
 * keypad.h — Шаг 2.5b: клавиатура 4x4, неблокирующее сканирование с антидребезгом.
 *
 * Канон: docs/HARDWARE_CONNECTIONS.md 2, docs/04_MCU_ARCHITECTURE.md 6.
 *   Row 0..3 = PC0, PC1, PC2, PC3 — GPIO Output push-pull (выходы сканирования)
 *   Col 0..3 = PB0, PB1, PC4, PC5 — GPIO Input с внутренним Pull-up
 * Нажатие замыкает Row на Col: на сканируемой строке (LOW) колонка читается LOW.
 *
 * Раскладка (классическая матрица 4x4):
 *            Col0  Col1  Col2  Col3
 *   Row0      1     2     3      A
 *   Row1      4     5     6      B
 *   Row2      7     8     9      C
 *   Row3      *     0     #      D
 * Возвращаемые коды: '0'..'9', '*', '#', 'A'..'D'; 0 = клавиша не нажата.
 *
 * Сканирование неблокирующее: keypad_scan(now) обходит 4 строки не чаще
 * KEYPAD_SCAN_MS (10 мс), антидребезг KEYPAD_DEBOUNCE_MS (30 мс) — состояние
 * клавиши принимается, только если сырое чтение не изменилось за это время.
 * Событие нажатия (переход "не нажато -> нажато) кладётся в кольцо KEYPAD_EVT_SIZE;
 * авто-повтора нет. Модуль не содержит ISR: вызывается из главного цикла.
 * Две и более одновременно нажатые клавиши — неоднозначность: состояние
 * считается "нет клавиши", счётчик keypad_ambiguous() растёт (тихих сбоев нет).
 */
#ifndef KEYPAD_H
#define KEYPAD_H

#include <stdint.h>

#define KEYPAD_DEBOUNCE_MS 30U
#define KEYPAD_SCAN_MS     10U
#define KEYPAD_EVT_SIZE    8U

/* 0 = OK; 1 = ошибка инициализации GPIO (счётчик keypad_errors()) */
uint8_t keypad_init(void);

/* Неблокирующий опрос матрицы + антидребезг. Вызывать на каждом проходе цикла. */
void keypad_scan(uint32_t now);

/* Стабильно нажатая клавиша ('0'..'9','*','#','A'..'D') или 0. */
char keypad_key(void);
uint8_t keypad_pressed(void);
/* Длительность текущего нажатия, мс (0, если клавиша не нажата). */
uint32_t keypad_hold_ms(uint32_t now);

typedef struct {
    char ch;        /* '0'..'9', '*','#', 'A'..'D' */
    uint8_t row;    /* 0..3 -> PC0, PC1, PC2, PC3 */
    uint8_t col;    /* 0..3 -> PB0, PB1, PC4, PC5 */
} keypad_event_t;

/* Следующее событие нажатия из кольца вместе с сырой позицией матрицы;
   1 = событие получено, 0 = событий нет. Читает по одному. Сырые row/col
   главный цикл обязан печатать в USART3 ("KEY r=%u c=%u ch='%c'") — по ним на
   стенде проверяется фактическая распиновка шлейфа клавиатуры: если ch не
   соответствует нажатой клавише, строки/колонки перепутаны или шлейф сдвинут. */
uint8_t keypad_pop_event(keypad_event_t *out);

uint32_t keypad_events(void);    /* всего зафиксированных нажатий */
uint32_t keypad_ambiguous(void); /* нажатия 2+ клавиш одновременно */
uint32_t keypad_errors(void);

#endif /* KEYPAD_H */
