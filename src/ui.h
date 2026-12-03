/*
 * ui.h — Шаг 2.5b: экранный интерфейс ST7735 (альбом 160x128) + неблокирующее меню.
 *
 * Канон: docs/04_MCU_ARCHITECTURE.md 6 (UI/клавиатура), src/st7735.h (драйвер).
 *
 * Экран измерения:
 *   y 0..7    строка статуса: цветные бейджи N, WIN/AZ/REF, WARMUP, AUTO, FLT;
 *   y 12..33  крупно U_out (масштаб x3 до 8 символов включительно, иначе x2);
 *   y 34      разделитель;
 *   y 38..77  параметры в 2 колонки: B, K, SIG, DG/ST, REL | Vcal, Km, SEQ/AZ, E, W;
 *   y 84..123 нижняя полоса: план автокалибровки и подсказки клавиш либо 5 строк меню
 *             (1 N, 2 AUTO CAL, 3 AUTO-ZERO, 4 REF-CHECK, 5 SET VREF, 7 CLEAR CAL);
 *   y 127     контрольная линия окна (диапазон CASET 0..159 / RASET 0..127).
 *
 * Во время Auto-Zero / REF-CHECK значение U_out на экране не меняется (держится
 * последнее измеренное), меняется только бейдж WIN/AZ/REF и цвет строки.
 *
 * Клавиши: D — вход/выход из меню (и отмена ввода), A — быстрый цикл N,
 * 1..5 и 7 — пункты меню, 0..9 и * — набор V_cal, # — сохранить в Flash.
 * Модуль не обращается к HAL и регистрам периферии: только st7735_* (кадр) и
 * decimation_window_periods(). Нажатие клавиши возвращает команду UI_CMD_*,
 * которую выполняет главный цикл (модуль не вызывает калибровку сам).
 */
#ifndef UI_H
#define UI_H

#include <stdint.h>

#include "decimation.h"
#include "spi_comm.h"

typedef enum {
    UI_CMD_NONE = 0,
    UI_CMD_WINDOW_NEXT,     /* цикл N: 32 -> 80 -> 256 -> 320 -> 32 */
    UI_CMD_AUTOCAL_TOGGLE,  /* AUTO CAL ON/OFF */
    UI_CMD_AUTO_ZERO,       /* AUTO-ZERO NOW */
    UI_CMD_REF_CHECK,       /* ручной REF-CHECK: N = 320 x 4 с записью в Flash */
    UI_CMD_VREF_SAVE,       /* сохранить введённое V_cal (ui_vref_uv()) в журнал Flash */
    UI_CMD_CAL_CLEAR        /* сброс калибровки в номинал + запись CLEARED */
} ui_cmd_t;

typedef struct {
    uint32_t lcd;       /* st7735_errors() */
    uint32_t lcd_cfg;   /* st7735_cfg_retries() */
    uint32_t iwdg;      /* iwdg_errors() */
    uint32_t key;       /* keypad_errors() + keypad_ambiguous() */
    uint32_t relay;     /* relays_errors() */
    uint32_t auto_skip; /* autocal_skipped() */
} ui_err_t;

typedef struct {
    const decimation_status_t *dec;
    const spi_comm_stats_t *spi;
    const ui_err_t *err;
    uint32_t cal_seq;      /* cal_store: seq последней записи журнала */
    uint8_t relay_levels;  /* relays_levels(): бит0 = DA3(PE9) LOW, бит1 = DA4(PE7), бит2 = DA9(PE8) */
    uint8_t auto_on;       /* AUTO CAL */
    uint8_t warmup;        /* 1 = прогрев (первые 10 минут) */
    uint32_t az_due_ms;    /* 0xFFFFFFFF = плановый Auto-Zero не запланирован */
    uint32_t ref_due_ms;   /* 0xFFFFFFFF = плановый REF-CHECK не запланирован */
} ui_input_t;

void ui_init(void);

/* Синхронизация отображаемого образцового напряжения (мкВ) с cal_store. */
void ui_set_vref_uv(uint32_t v_cal_uv);
uint32_t ui_vref_uv(void); /* значение после UI_CMD_VREF_SAVE */

/* Перерисовка кадра по снимку состояния (затем главный цикл вызывает st7735_flush_step). */
void ui_draw(const ui_input_t *in);

/* Обработка нажатия: команда для главного цикла (или UI_CMD_NONE). */
ui_cmd_t ui_key(char key);

uint8_t ui_menu_open(void);
uint8_t ui_vref_edit(void);
uint32_t ui_ignored_keys(void);

#endif /* UI_H */
