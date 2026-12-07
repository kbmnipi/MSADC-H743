/*
 * keypad.c — Шаг 2.5b/2.5c: клавиатура 4x4 (PC0..PC3 / PB0, PB1, PC4, PC5).
 *
 * Канон API и раскладки — src/keypad.h; пины — docs/HARDWARE_CONNECTIONS.md 2.
 * Шаг 2.5c: вместе с кодом клавиши событие несёт сырые индексы матрицы (row 0..3 =
 * PC0..PC3, col 0..3 = PB0/PB1/PC4/PC5) — главный цикл печатает их в USART3 для
 * проверки фактической распиновки шлейфа.
 *
 * МЕТОД. Строки — выходы push-pull, в покое все HIGH; колонки — входы с внутренним
 * pull-up. Для сканирования одна строка кратковременно замывается в LOW: если
 * клавиша на этой строке нажата, её колонка через замкнутый контакт притянута
 * к LOW. Остальные строки остаются HIGH, поэтому ложных "гостевых" обнаружений
 * одиночное нажатие не даёт; 2+ одновременно нажатых клавиш — неоднозначность,
 * она учитывается счётчиком и не превращается в нажатие клавиши.
 *
 * Времена: обход 4 строк не чаще KEYPAD_SCAN_MS (10 мс); на каждую строку —
 * выдержка ~5 мкс (RC переход колонки с pull-up), затем чтение IDR. Антидребезг
 * KEYPAD_DEBOUNCE_MS (30 мс): сырое состояние принимается как стабильное, только
 * если не менялось все 30 мс. Событие нажатия формируется на переходе
 * "не нажато -> нажато", авто-повтора нет (docs/04 6: 20..40 мс антидребезг).
 *
 * Модуль не содержит ISR и не трогает периферию, кроме GPIOB/GPIOC.
 */
#include "keypad.h"

#include "stm32h7xx_hal.h"

#include <stddef.h>

#define KP_ROW_PORT GPIOC
#define KP_ROW_MASK (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3)
#define KP_COLC_MASK (GPIO_PIN_4 | GPIO_PIN_5)  /* Col2, Col3 */
#define KP_COLB_MASK (GPIO_PIN_0 | GPIO_PIN_1)  /* Col0, Col1 */

static const uint32_t s_row_pin[4] = {
    (uint32_t)GPIO_PIN_0, (uint32_t)GPIO_PIN_1, (uint32_t)GPIO_PIN_2, (uint32_t)GPIO_PIN_3
};

/* Раскладка под фактическую разводку шлейфа (BUG-2 Шага 2.5c): два полных прохода
   клавиш в USART3 ("KEY r= c= ch=") дали на физический порядок 1 2 3 A / 4 5 6 B /
   7 8 9 C / * 0 # D координаты (3,3) (3,2) (3,1) (3,0) (2,3) ... (0,0), т.е. и строки,
   и колонки шлейфа подключены наоборот (матрица повёрнута на 180 градусов). Пины
   (Row0..3 = PC0..PC3, Col0..3 = PB0, PB1, PC4, PC5) не менялись — повернута только
   таблица соответствия. Проверка на стенде: нажатие физической "1" должно печатать
   r=3 c=3 ch='1'. */
static const char s_map[4][4] = {
    { 'D', '#', '0', '*' },
    { 'C', '9', '8', '7' },
    { 'B', '6', '5', '4' },
    { 'A', '3', '2', '1' }
};

static char s_raw;                    /* сырое состояние матрицы (0 = нет клавиши) */
static char s_key;                    /* стабильное состояние после антидребезга */
static uint32_t s_change_ms;
static uint32_t s_press_ms;
static uint32_t s_last_scan_ms;
static uint32_t s_events;
static uint32_t s_ambiguous;
static uint32_t s_errors;
static uint8_t s_inited;

static char s_evt[KEYPAD_EVT_SIZE];
static uint8_t s_evt_row[KEYPAD_EVT_SIZE];
static uint8_t s_evt_col[KEYPAD_EVT_SIZE];
static uint8_t s_evt_w;
static uint8_t s_evt_r;
static uint8_t s_evt_n;

/* Выдержка после замыкания строки в LOW: RC-переход колонки (pull-up 40 кОм) */
static void kp_settle(void)
{
    volatile uint32_t n = 600UL;

    while (n != 0UL) {
        n--;
    }
}

/* Биты 0..3 = колонки 0..3, замкнутые на текущую (LOW) строку. */
static uint8_t kp_read_cols(void)
{
    uint32_t b = GPIOB->IDR;
    uint32_t c = GPIOC->IDR;
    uint8_t m = 0U;

    if ((b & GPIO_PIN_0) == 0UL) {
        m |= 0x01U;
    }
    if ((b & GPIO_PIN_1) == 0UL) {
        m |= 0x02U;
    }
    if ((c & GPIO_PIN_4) == 0UL) {
        m |= 0x04U;
    }
    if ((c & GPIO_PIN_5) == 0UL) {
        m |= 0x08U;
    }
    return m;
}

/* Одна строка в LOW -> карта нажатий -> строка обратно в HIGH.
   *count — сколько клавиш обнаружено суммарно (0, 1, >1); *col — номер колонки
   (0..3) последней обнаруженной на этой строке клавиши (без изменения, если
   клавиш нет). Возвращается код единственной клавиши или 0. */
static char kp_scan_row(uint8_t row, uint8_t *count, uint8_t *col)
{
    uint8_t m;
    uint8_t bit;
    char key = 0;

    KP_ROW_PORT->BSRR = s_row_pin[row] << 16U; /* LOW */
    kp_settle();
    m = kp_read_cols();
    KP_ROW_PORT->BSRR = s_row_pin[row];        /* HIGH (покой) */

    for (bit = 0U; bit < 4U; bit++) {
        if ((m & (uint8_t)(1U << bit)) != 0U) {
            (*count)++;
            key = s_map[row][bit];
            *col = bit;
        }
    }
    return key;
}

static char kp_scan_matrix(uint8_t *ambiguous, uint8_t *row_out, uint8_t *col_out)
{
    uint8_t count = 0U;
    uint8_t col = 0U;
    char key = 0;
    uint8_t row;

    *row_out = 0xFFU;
    *col_out = 0xFFU;

    for (row = 0U; row < 4U; row++) {
        char k = kp_scan_row(row, &count, &col);

        if (k != 0) {
            key = k;
            *row_out = row;
            *col_out = col;
        }
    }

    *ambiguous = (count > 1U) ? 1U : 0U;
    return (count == 1U) ? key : 0;
}

static void kp_push_event(char key, uint8_t row, uint8_t col)
{
    if (s_evt_n >= KEYPAD_EVT_SIZE) {
        s_errors++; /* кольцо событий переполнено: нажатие не потеряется молча */
        return;
    }
    s_evt[s_evt_w] = key;
    s_evt_row[s_evt_w] = row;
    s_evt_col[s_evt_w] = col;
    s_evt_w = (uint8_t)((s_evt_w + 1U) % KEYPAD_EVT_SIZE);
    s_evt_n++;
}

uint8_t keypad_init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Строки заранее HIGH, затем Output: ни одна колонка не притянута в момент
       переключения режима пинов. */
    KP_ROW_PORT->BSRR = (uint32_t)KP_ROW_MASK;
    init.Pin = KP_ROW_MASK;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(KP_ROW_PORT, &init);

    init.Pin = KP_COLC_MASK;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KP_ROW_PORT, &init);

    init.Pin = KP_COLB_MASK;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &init);

    s_raw = 0;
    s_key = 0;
    s_events = 0UL;
    s_ambiguous = 0UL;
    s_errors = 0UL;
    s_evt_w = 0U;
    s_evt_r = 0U;
    s_evt_n = 0U;
    s_last_scan_ms = 0UL;
    s_change_ms = HAL_GetTick();
    s_press_ms = 0UL;
    s_inited = 1U;

    /* Диагностика без останова: колонка LOW в покое = залипший контакт или
       ненажатая клавиша на старте; фиксируется счётчиком. */
    if ((kp_read_cols() & 0x0FU) != 0U) {
        s_errors++;
    }
    return 0U;
}

void keypad_scan(uint32_t now)
{
    uint8_t ambiguous = 0U;
    uint8_t row = 0xFFU;
    uint8_t col = 0xFFU;
    char raw;

    if (s_inited == 0U) {
        s_errors++;
        return;
    }
    if ((now - s_last_scan_ms) < KEYPAD_SCAN_MS) {
        return;
    }
    s_last_scan_ms = now;

    raw = kp_scan_matrix(&ambiguous, &row, &col);
    if (ambiguous != 0U) {
        s_ambiguous++;
        raw = 0;
    }

    if (raw != s_raw) {
        s_raw = raw;
        s_change_ms = now;
        return;
    }

    if ((now - s_change_ms) >= KEYPAD_DEBOUNCE_MS) {
        if (raw != s_key) {
            s_key = raw;
            if (s_key != 0) {
                s_press_ms = s_change_ms;
                s_events++;
                kp_push_event(s_key, row, col);
            }
        }
    }
}

char keypad_key(void)
{
    return s_key;
}

uint8_t keypad_pressed(void)
{
    return (uint8_t)(s_key != 0);
}

uint32_t keypad_hold_ms(uint32_t now)
{
    if (s_key == 0) {
        return 0UL;
    }
    return now - s_press_ms;
}

uint8_t keypad_pop_event(keypad_event_t *out)
{
    if (out == NULL || s_evt_n == 0U) {
        return 0U;
    }
    out->ch = s_evt[s_evt_r];
    out->row = s_evt_row[s_evt_r];
    out->col = s_evt_col[s_evt_r];
    s_evt_r = (uint8_t)((s_evt_r + 1U) % KEYPAD_EVT_SIZE);
    s_evt_n--;
    return 1U;
}

uint32_t keypad_events(void)
{
    return s_events;
}

uint32_t keypad_ambiguous(void)
{
    return s_ambiguous;
}

uint32_t keypad_errors(void)
{
    return s_errors;
}
