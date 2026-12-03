/*
 * ui.c — Шаг 2.5b: экранный интерфейс ST7735 (альбом 160x128) и неблокирующее меню.
 *
 * Канон API — src/ui.h; драйвер и палитра — src/st7735.h; форматы величин —
 * docs/02_MATHEMATICAL_MODEL.md 2, docs/04_MCU_ARCHITECTURE.md 5-6.
 *
 * ФОРМАТИРОВАНИЕ. newlib-nano без %f: каждое значение приводится к длинному целому
 * с фиксированным числом знаков (ui_fixed) и печатается %ld / %0Nld (ширины заданы
 * литерально, "*"-ширина не используется). Промежуточные строки собираются в
 * отдельных буферах: snprintf() с перекрывающимся src/dst не вызывается.
 *
 * РАЗМЕТКА (160 x 128, шрифт 5x7, ячейка scale=1 -> 6 x 7 пикселей, 26 символов
 * в строку и 12 символов в колонку):
 *   y 0..7    бейджи статуса: N, WIN/AZ/REF, WARMUP, AUTO/MAN, FLT
 *   y 8       контрольные пиксели краёв CASET (x=0 -> адрес 1, x=159 -> адрес 160)
 *   y 12..33  крупное U_out: x3 если строка <= 8 символов, иначе x2 (12 символов = 144 пикселя)
 *   y 34      разделитель
 *   y 38..76  параметры в 2 колонки: B, K, SIG, DG/ST, REL | Vcal, Km, SEQ/AZ, E, W
 *   y 84..122 нижняя полоса: план автокалибровки и подсказки / 5 строк меню / 5 строк ввода VREF
 *   y 127     контрольная линия окна (последний адрес RASET = 129)
 *
 * МЕТКИ ОКНА нужны для визуальной сверки смещений green tab в альбомном режиме
 * (CASET 1..160, RASET 2..129): нижняя линия во всю ширину и пиксели в верхних
 * углах рабочей области. Если смещения верны, метки видны целиком и 2-пиксельной
 * мёртвой полосы по краям нет.
 *
 * Модуль не обращается к HAL и регистрам периферии: только st7735_* (кадр) и
 * decimation_window_periods(). Калибровочные действия возвращаются командами
 * UI_CMD_* и выполняются главным циклом.
 */
#include "ui.h"

#include "cal_store.h"

#include "st7735.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define UI_STATUS_Y   0U
#define UI_STATUS_H   8U
#define UI_MARK_TOP_Y (UI_STATUS_Y + UI_STATUS_H)
#define UI_VALUE_Y    12U
#define UI_VALUE_H    22U
#define UI_SEP_Y      34U
#define UI_PARAM_Y0   38U
#define UI_PARAM_STEP 8U
#define UI_PARAM_ROWS 5U
#define UI_COL_L      1U
#define UI_COL_R      82U
#define UI_COL_W      77U
#define UI_STRIP_Y0   84U
#define UI_STRIP_STEP 8U
#define UI_STRIP_ROWS 5U
#define UI_MARK_BOT_Y 127U

#define UI_CELL_W     6U
#define UI_LINE_MAX   26U
#define UI_COL_MAX    12U
#define UI_VBUF_MAX   10U /* 2 + '.' + 6 цифр (запас на некорректный ввод) */

static const uint32_t s_pow10[7] = {1UL, 10UL, 100UL, 1000UL, 10000UL, 100000UL, 1000000UL};

static uint8_t s_menu;
static uint8_t s_vref_edit;
static char s_vbuf[UI_VBUF_MAX + 1U];
static uint8_t s_vlen;
static uint32_t s_vref_uv; /* действующее образцовое напряжение U_ion, мкВ */
static uint32_t s_ignored;

/* scaled = величина * 10^decimals -> "[-]I.FFF..." */
static void ui_fixed(char *out, uint32_t n, long scaled, uint32_t decimals, uint8_t force_plus)
{
    uint32_t p = s_pow10[decimals];
    char num[24];
    uint32_t k = 0UL;
    uint32_t i;
    long a = scaled;

    if (a < 0L) {
        num[k++] = '-';
        a = -a;
    } else if (force_plus != 0U) {
        num[k++] = '+';
    }

    long ip = (long)(a / (long)p);
    long fp = (long)(a % (long)p);
    char dig[16];
    uint32_t d = 0UL;

    if (ip == 0L) {
        dig[d++] = '0';
    } else {
        while (ip > 0L) {
            dig[d++] = (char)('0' + (ip % 10L));
            ip /= 10L;
        }
    }
    while (d > 0UL) {
        num[k++] = dig[--d];
    }
    if (decimals > 0U) {
        num[k++] = '.';
        for (i = decimals; i > 0U; i--) {
            num[k++] = (char)('0' + ((fp / (long)s_pow10[i - 1U]) % 10L));
        }
    }
    num[k] = '\0';

    snprintf(out, n, "%s", num);
}

static void ui_num(char *out, uint32_t n, const char *prefix, long scaled, uint32_t decimals,
                   const char *suffix)
{
    char num[24];

    ui_fixed(num, sizeof(num), scaled, decimals, 0U);
    snprintf(out, n, "%s%s%s", prefix, num, suffix);
}

/* Крупное U_out: |U| >= 1 В -> "+II.IIIII V" (5 знаков), иначе "+III.IIII mV" (4 знака) */
static void ui_fmt_value(char *out, uint32_t n, double u)
{
    char num[24];

    if (fabs(u) >= 1.0) {
        ui_fixed(num, sizeof(num), lround(u * 1.0e5), 5U, 1U);
        snprintf(out, n, "%s V", num);
    } else {
        ui_fixed(num, sizeof(num), lround(u * 1.0e7), 4U, 1U);
        snprintf(out, n, "%s mV", num);
    }
}

static void ui_due(char *out, uint32_t n, uint32_t due_ms)
{
    if (due_ms == 0xFFFFFFFFUL) {
        snprintf(out, n, "--");
        return;
    }
    snprintf(out, n, "%lus", (unsigned long)((due_ms + 500UL) / 1000UL));
}

/* Разбор ввода U_ion ("6", "6.8", "6.818182"): 0 = OK (и *uv в мкВ), 1 = неверно */
static uint8_t vref_parse(const char *buf, uint32_t len, uint32_t *uv)
{
    uint32_t ip = 0UL;
    uint32_t fp = 0UL;
    uint32_t i;
    uint8_t dot = 0U;
    uint8_t ndi = 0U;
    uint8_t ndf = 0U;
    uint32_t v;

    for (i = 0U; i < len; i++) {
        char c = buf[i];

        if (c == '.') {
            if ((dot != 0U) || (ndi >= 2U)) {
                return 1U;
            }
            dot = 1U;
            continue;
        }
        if ((c < '0') || (c > '9')) {
            return 1U;
        }
        if (dot == 0U) {
            if (ndi >= 2U) {
                return 1U;
            }
            ip = ip * 10UL + (uint32_t)(c - '0');
            ndi++;
        } else if (ndf >= 6U) {
            return 1U;
        } else {
            fp = fp * 10UL + (uint32_t)(c - '0');
            ndf++;
        }
    }

    if ((ndi == 0U) && (ndf == 0U)) {
        return 1U;
    }
    fp *= s_pow10[6U - ndf];
    v = ip * 1000000UL + fp;
    if ((v == 0UL) || (v > CAL_V_CAL_UV_MAX)) {
        return 1U;
    }
    *uv = v;
    return 0U;
}

/* Можно ли добавить символ, не выходя за лимиты разбора */
static uint8_t vref_accept(char c)
{
    uint8_t dot = 0U;
    uint8_t ndi = 0U;
    uint8_t ndf = 0U;
    uint8_t i;

    if (s_vlen >= UI_VBUF_MAX) {
        return 0U;
    }
    for (i = 0U; i < s_vlen; i++) {
        if (s_vbuf[i] == '.') {
            dot = 1U;
        } else if (dot == 0U) {
            ndi++;
        } else {
            ndf++;
        }
    }
    if (c == '*') {
        return (dot == 0U) ? 1U : 0U;
    }
    if (dot == 0U) {
        return (ndi < 2U) ? 1U : 0U;
    }
    return (ndf < 6U) ? 1U : 0U;
}

static void vref_text(uint32_t uv, char *out, uint32_t n)
{
    ui_fixed(out, n, (long)uv, 6U, 0U);
}

/* Цветная плашка с текстом; возвращает x следующего бейджа (или x, если не влезла) */
static uint16_t ui_badge(uint16_t x, const char *text, uint16_t color)
{
    uint16_t w = (uint16_t)(strlen(text) * UI_CELL_W + 4U);

    if ((uint32_t)x + w > ST7735_WIDTH) {
        return x;
    }
    st7735_rect(x, UI_STATUS_Y, w, UI_STATUS_H, color);
    st7735_text((uint16_t)(x + 2U), (uint16_t)(UI_STATUS_Y + 1U), text, 1U, ST7735_BLACK, color);
    return (uint16_t)(x + w + 3U);
}

static void ui_text(uint16_t x, uint16_t y, const char *text, uint16_t color)
{
    st7735_text(x, y, text, 1U, color, ST7735_BLACK);
}

static void ui_line(uint16_t y, const char *text)
{
    ui_text(UI_COL_L, y, text, ST7735_WHITE);
}

static void ui_clear(uint16_t y, uint16_t h)
{
    st7735_rect(0U, y, ST7735_WIDTH, h, ST7735_BLACK);
}

static void ui_draw_status(const ui_input_t *in)
{
    const decimation_status_t *d = in->dec;
    uint8_t flt = (uint8_t)((in->spi->status_byte & SPI_COMM_STATUS_SAT_FAULT) != 0U);
    char text[12];
    uint16_t x = 1U;

    ui_clear(UI_STATUS_Y, UI_STATUS_H);

    snprintf(text, sizeof(text), "N%u", (unsigned)d->n);
    x = ui_badge(x, text, ST7735_CYAN);

    if (d->az_active != 0U) {
        x = ui_badge(x, "AZ", ST7735_YELLOW);
    } else if (d->ref_active != 0U) {
        x = ui_badge(x, "REF", ST7735_MAGENTA);
    } else {
        x = ui_badge(x, "WIN", ST7735_GREEN);
    }

    if (in->warmup != 0U) {
        x = ui_badge(x, "WARMUP", ST7735_ORANGE);
    }
    x = ui_badge(x, (in->auto_on != 0U) ? "AUTO" : "MAN", ST7735_BLUE);
    if (flt != 0U) {
        x = ui_badge(x, "FLT", ST7735_RED);
    }
}

static void ui_draw_value(const ui_input_t *in)
{
    const decimation_status_t *d = in->dec;
    uint8_t flt = (uint8_t)((in->spi->status_byte & SPI_COMM_STATUS_SAT_FAULT) != 0U);
    char value[24];
    uint32_t len;
    uint32_t width;
    uint8_t scale;
    uint16_t x;
    uint16_t color;

    ui_clear(UI_VALUE_Y, UI_VALUE_H);

    /* U_out во время Auto-Zero / REF-CHECK не пересчитывается (decimation держит
       последнее измеренное значение): прочерков нет, меняется только цвет */
    ui_fmt_value(value, sizeof(value), d->u_out);
    len = (uint32_t)strlen(value);
    scale = (len <= 8U) ? 3U : 2U;
    width = len * UI_CELL_W * (uint32_t)scale;
    if (width > ST7735_WIDTH) {
        scale = 2U;
        width = len * UI_CELL_W * (uint32_t)scale;
    }
    if (width > ST7735_WIDTH) {
        width = ST7735_WIDTH; /* штатные 11..12 символов влезают при x2 (144 пикселя) */
    }
    x = (uint16_t)((ST7735_WIDTH - width) / 2U);

    if (flt != 0U) {
        color = ST7735_RED;
    } else if (d->az_active != 0U) {
        color = ST7735_YELLOW;
    } else if (d->ref_active != 0U) {
        color = ST7735_MAGENTA;
    } else {
        color = ST7735_WHITE;
    }
    st7735_text(x, UI_VALUE_Y, value, scale, color, ST7735_BLACK);
}

static void ui_draw_params(const ui_input_t *in)
{
    const decimation_status_t *d = in->dec;
    const ui_err_t *e = in->err;
    char l[UI_COL_MAX + 8U];
    char r[UI_COL_MAX + 8U];
    uint8_t i;

    for (i = 0U; i < UI_PARAM_ROWS; i++) {
        uint16_t y = (uint16_t)(UI_PARAM_Y0 + (uint32_t)i * UI_PARAM_STEP);

        st7735_rect(UI_COL_L, y, UI_COL_W, UI_PARAM_STEP, ST7735_BLACK);
        st7735_rect(UI_COL_R, y, UI_COL_W, UI_PARAM_STEP, ST7735_BLACK);
    }

    /* левая колонка: B, K, SIG, DG/ST, REL; правая: Vcal, Km, SEQ/AZ, E, W */
    ui_num(l, sizeof(l), "B=", lround(d->b * 10.0), 1U, "c");
    ui_num(r, sizeof(r), "Vcal=", lround(decimation_v_cal_eff() * 10000.0), 4U, "V");

    ui_line(UI_PARAM_Y0, l);
    ui_text(UI_COL_R, UI_PARAM_Y0, r, ST7735_WHITE);

    ui_num(l, sizeof(l), "K=", lround(d->k * 1.0e9), 3U, "uV");
    ui_num(r, sizeof(r), "Km=", lround(d->k_meas * 1.0e9), 3U, "uV");
    ui_line((uint16_t)(UI_PARAM_Y0 + UI_PARAM_STEP), l);
    ui_text(UI_COL_R, (uint16_t)(UI_PARAM_Y0 + UI_PARAM_STEP), r, ST7735_WHITE);

    ui_num(l, sizeof(l), "SIG=", lround(d->sigma_z * 100.0), 2U, "c");
    snprintf(r, sizeof(r), "SEQ=%lu", (unsigned long)in->cal_seq);
    ui_line((uint16_t)(UI_PARAM_Y0 + 2U * UI_PARAM_STEP), l);
    ui_text(UI_COL_R, (uint16_t)(UI_PARAM_Y0 + 2U * UI_PARAM_STEP), r, ST7735_WHITE);

    snprintf(l, sizeof(l), "DG=%02lX ST=%02lX", (unsigned long)in->spi->diag_byte,
             (unsigned long)in->spi->status_byte);
    snprintf(r, sizeof(r), "E=%lu/%lu/%lu/%lu", (unsigned long)e->lcd, (unsigned long)d->errors,
             (unsigned long)e->key, (unsigned long)e->iwdg);
    ui_line((uint16_t)(UI_PARAM_Y0 + 3U * UI_PARAM_STEP), l);
    ui_text(UI_COL_R, (uint16_t)(UI_PARAM_Y0 + 3U * UI_PARAM_STEP), r, ST7735_WHITE);

    snprintf(l, sizeof(l), "REL=%u%u%u", (unsigned)(in->relay_levels & 1U),
             (unsigned)((in->relay_levels >> 1) & 1U), (unsigned)((in->relay_levels >> 2) & 1U));
    snprintf(r, sizeof(r), "W=%lums", (unsigned long)((uint32_t)d->n * 1000UL / DECIMATION_FORS_RATE_HZ));
    ui_line((uint16_t)(UI_PARAM_Y0 + 4U * UI_PARAM_STEP), l);
    ui_text(UI_COL_R, (uint16_t)(UI_PARAM_Y0 + 4U * UI_PARAM_STEP), r, ST7735_WHITE);
}

static void ui_draw_strip(const ui_input_t *in)
{
    const decimation_status_t *d = in->dec;
    char text[UI_LINE_MAX + 14U];
    char a[10];
    char b[10];
    uint16_t y = UI_STRIP_Y0;

    ui_clear(UI_STRIP_Y0, UI_STRIP_ROWS * UI_STRIP_STEP);

    if (d->ref_active != 0U) {
        snprintf(text, sizeof(text), "REF-CHECK N=%u window %u/%u", (unsigned)d->n,
                 (unsigned)d->ref_windows,
                 (unsigned)((d->ref_quick != 0U) ? DECIMATION_REF_QUICK_WINDOWS
                                                 : DECIMATION_REF_WINDOWS));
    } else if (d->az_active != 0U) {
        snprintf(text, sizeof(text), "AUTO-ZERO M=%u running", (unsigned)DECIMATION_AZ_M);
    } else if (in->warmup != 0U) {
        snprintf(text, sizeof(text), "WARMUP: auto cal paused");
    } else if (in->auto_on == 0U) {
        snprintf(text, sizeof(text), "AUTO CAL OFF");
    } else {
        ui_due(a, sizeof(a), in->az_due_ms);
        ui_due(b, sizeof(b), in->ref_due_ms);
        snprintf(text, sizeof(text), "AZ in %ss  REF in %ss", a, b);
    }
    ui_line(y, text);

    ui_line((uint16_t)(y + UI_STRIP_STEP), "1 N  2 AUTO  3 AZ  4 REF");
    ui_line((uint16_t)(y + 2U * UI_STRIP_STEP), "5 VREF  7 CLEAR CAL");
    ui_line((uint16_t)(y + 3U * UI_STRIP_STEP), "A:N  D:menu  PC13:AZ");

    snprintf(text, sizeof(text), "AZ=%lu RF=%lu sk=%lu rl=%lu", (unsigned long)d->az_count,
             (unsigned long)d->ref_count, (unsigned long)in->err->auto_skip,
             (unsigned long)in->err->relay);
    ui_line((uint16_t)(y + 4U * UI_STRIP_STEP), text);
}

static void ui_draw_menu(const ui_input_t *in)
{
    char text[UI_LINE_MAX + 14U];
    char cur[16];
    uint16_t y = UI_STRIP_Y0;

    ui_clear(UI_STRIP_Y0, UI_STRIP_ROWS * UI_STRIP_STEP);

    ui_line(y, "MENU  A:N  D:exit");

    snprintf(text, sizeof(text), "1 N=%u  2 AUTO CAL:%s", (unsigned)decimation_window_periods(),
             (in->auto_on != 0U) ? "ON" : "OFF");
    ui_line((uint16_t)(y + UI_STRIP_STEP), text);

    ui_line((uint16_t)(y + 2U * UI_STRIP_STEP), "3 AUTO-ZERO NOW  4 REF NOW");

    ui_line((uint16_t)(y + 3U * UI_STRIP_STEP), "5 SET VREF  7 CLEAR CAL");

    vref_text(s_vref_uv, cur, sizeof(cur));
    snprintf(text, sizeof(text), "U_ion=%s V  5:edit", cur);
    ui_line((uint16_t)(y + 4U * UI_STRIP_STEP), text);
}

static void ui_draw_vref(void)
{
    char text[UI_LINE_MAX + 14U];
    char typed[UI_VBUF_MAX + 2U];
    char cur[16];
    uint32_t uv = 0UL;
    uint16_t y = UI_STRIP_Y0;
    uint8_t i;

    ui_clear(UI_STRIP_Y0, UI_STRIP_ROWS * UI_STRIP_STEP);

    for (i = 0U; i < s_vlen; i++) {
        typed[i] = s_vbuf[i];
    }
    typed[i++] = '_';
    typed[i] = '\0';

    snprintf(text, sizeof(text), "SET VREF  U_ion=%s", typed);
    ui_line(y, text);

    if (vref_parse(s_vbuf, s_vlen, &uv) == 0U) {
        char eff[20];

        ui_fixed(eff, sizeof(eff),
                 lround((double)uv * 1.0e-6 * DECIMATION_R17_DIVIDER * 100000.0), 5U, 0U);
        snprintf(text, sizeof(text), "V_cal_eff=%s V  ok", eff);
    } else {
        snprintf(text, sizeof(text), "V_cal_eff=?  bad input");
    }
    ui_line((uint16_t)(y + UI_STRIP_STEP), text);

    ui_line((uint16_t)(y + 2U * UI_STRIP_STEP), "0-9 digit  * point  # save");
    ui_line((uint16_t)(y + 3U * UI_STRIP_STEP), "range 0.000001..9.990000 V");

    vref_text(s_vref_uv, cur, sizeof(cur));
    snprintf(text, sizeof(text), "now U_ion=%s V  D:abort", cur);
    ui_line((uint16_t)(y + 4U * UI_STRIP_STEP), text);
}

/* Метки крайних адресов окна: CASET 1 и 160, RASET 129 */
static void ui_draw_frame(void)
{
    st7735_rect(0U, UI_MARK_BOT_Y, ST7735_WIDTH, 1U, ST7735_GRAY);
    st7735_rect(0U, UI_MARK_TOP_Y, 1U, 1U, ST7735_GRAY);
    st7735_rect((uint16_t)(ST7735_WIDTH - 1U), UI_MARK_TOP_Y, 1U, 1U, ST7735_GRAY);
}

void ui_init(void)
{
    s_menu = 0U;
    s_vref_edit = 0U;
    s_vlen = 0U;
    s_ignored = 0UL;
    s_vref_uv = cal_store_v_cal_uv();
}

void ui_set_vref_uv(uint32_t v_cal_uv)
{
    s_vref_uv = v_cal_uv;
}

uint32_t ui_vref_uv(void)
{
    return s_vref_uv;
}

uint8_t ui_menu_open(void)
{
    return s_menu;
}

uint8_t ui_vref_edit(void)
{
    return s_vref_edit;
}

uint32_t ui_ignored_keys(void)
{
    return s_ignored;
}

void ui_draw(const ui_input_t *in)
{
    if ((in == NULL) || (in->dec == NULL) || (in->spi == NULL) || (in->err == NULL)) {
        s_ignored++;
        return;
    }

    ui_draw_status(in);
    ui_draw_value(in);
    st7735_rect(0U, UI_SEP_Y, ST7735_WIDTH, 1U, ST7735_GRAY);
    ui_draw_params(in);

    if (s_vref_edit != 0U) {
        ui_draw_vref();
    } else if (s_menu != 0U) {
        ui_draw_menu(in);
    } else {
        ui_draw_strip(in);
    }

    ui_draw_frame();
}

ui_cmd_t ui_key(char key)
{
    if (key == 0) {
        return UI_CMD_NONE;
    }

    if (s_vref_edit != 0U) {
        if ((key >= '0') && (key <= '9')) {
            if (vref_accept(key) != 0U) {
                s_vbuf[s_vlen++] = key;
            } else {
                s_ignored++;
            }
            return UI_CMD_NONE;
        }
        if (key == '*') {
            if (vref_accept(key) != 0U) {
                s_vbuf[s_vlen++] = '.';
            } else {
                s_ignored++;
            }
            return UI_CMD_NONE;
        }
        if (key == '#') {
            uint32_t uv = 0UL;

            if (vref_parse(s_vbuf, s_vlen, &uv) == 0U) {
                s_vref_uv = uv;
                s_vref_edit = 0U;
                s_vlen = 0U;
                s_menu = 0U;
                return UI_CMD_VREF_SAVE;
            }
            s_ignored++; /* ввод не разобран: остаёмся в режиме редактирования */
            return UI_CMD_NONE;
        }
        if (key == 'D') {
            s_vref_edit = 0U;
            s_vlen = 0U;
            return UI_CMD_NONE;
        }
        s_ignored++;
        return UI_CMD_NONE;
    }

    switch (key) {
    case 'D':
        s_menu = (uint8_t)(s_menu ^ 1U);
        return UI_CMD_NONE;
    case 'A':
    case '1':
        return UI_CMD_WINDOW_NEXT;
    case '2':
        return UI_CMD_AUTOCAL_TOGGLE;
    case '3':
        return UI_CMD_AUTO_ZERO;
    case '4':
        return UI_CMD_REF_CHECK;
    case '5':
        s_vref_edit = 1U;
        s_vlen = 0U;
        return UI_CMD_NONE;
    case '7':
        return UI_CMD_CAL_CLEAR;
    default:
        s_ignored++; /* 'B', 'C', '6', '*' и '#' вне режима ввода */
        return UI_CMD_NONE;
    }
}
