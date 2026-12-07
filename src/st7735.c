/*
 * st7735.c — Шаг 2.5a..2.5c: драйвер внешнего TFT 1.8" ST7735 (RGB565), альбом 160x128.
 *
 * Канон API — src/st7735.h; канон инициализации — Adafruit ST7735
 * (Adafruit_ST7735.cpp, профиль INITR_GREENTAB для 1.8" 128x160: Rcmd1 +
 * Rcmd2green + Rcmd3), палитра RGB по решению Шага 2.5 (MADCTL без BGR), INVOFF.
 *
 * ОРИЕНТАЦИЯ (Шаг 2.5c): MADCTL = 0xA0 = MY(0x80)|MV(0x20), без BGR(0x08) —
 * каноническое значение Adafruit setRotation(1) для ST7735 (бит обмена осями —
 * MV = 0x20; портрет rotation 0 = MY|MX = 0xC0). Прежнее значение 0xC0 было
 * MY|MX, то есть портрет с зеркалами без обмена осями, поэтому альбомного
 * разворота не получалось. Обмен осями означает, что CASET соответствует длинной
 * оси панели (160 затворов, смещение rowstart = 1), а RASET — короткой (128
 * источников, смещение colstart = 2): CASET 1..160 = ровно 160 столбцов
 * (WIDTH), RASET 2..129 = ровно 128 строк (HEIGHT). Если на стенде изображение
 * окажется перевёрнутым на 180 градусов, менять только на 0x60 = MX|MV
 * (Adafruit rotation 3), окна остаются теми же.
 * Логические координаты кадра 0..159 (X) и 0..127 (Y) покрывают все активные
 * пиксели панели без 2-пиксельной мёртвой полосы по краю.
 *
 * ШИНА. SPI4 выбрана потому, что её AF5-пины (SCK=PE12, MOSI=PE14) совпадают
 * с гребёнкой экрана; PE11 (ниша SPI4_NSS) и PE13 (ниша SPI4_MISO) работают
 * обычными выходами CS и DC. Режим master SIMPLEX_TX (CFG2.COMM=0b01 — по
 * LL/HAL это transmit-only; 0b10 — receive-only) — MISO
 * экраном не возвращается, RX-тракт SPI4 не участвует. Ядро D2PCLK2 = 120 МГц,
 * MBR=/16 -> SCK 7.5 МГц (Mode 0: CPOL=CPHA=0 после сброса CFG2). SPI1 (ПЛИС)
 * не затрагивается: этот модуль не содержит ISR и работает только из main loop.
 *
 * ТРАНЗАКЦИЯ (по RM0433, процедура запуска мастера при TSIZE>0, та же, что
 * проверена в spi_comm.c): CR2.TSIZE=len -> SPE=1 -> выждать TXP и записать
 * первый байт в TXDR -> CSTART -> дальше байты пишутся, пока TXP=1 ->
 * выждать EOT (при TSIZE>0 EOT дублирует TXC) -> снять флаги IFCR, SPE=0.
 * Каждый вызов = отдельный цикл SPE (0->1->0); CS поднимается/опускается вокруг
 * команды, внутри одного CS допускаются несколько транзакций (команда, затем
 * данные с переключением DC).
 *
 * КАДР. s_fb 160*128 uint16_t = 40 960 Б в AXI SRAM (секция .axi_sram NOLOAD,
 * проверена в ld/stm32h743vit6_msadc.ld). Строка отправляется одним RAMWR на
 * окно CASET 1..160 / RASET (y+2) — смещения green tab 1/2 применяются к окнам,
 * логические координаты вызовов — 0..159 / 0..127.
 *
 * ЗАДЕРЖКИ ИНИЦИАЛИЗАЦИИ: выдержка после NRST >= 150 мс (HAL_Delay перед
 * первой командой) плюс SWRESET 150 мс + SLPOUT 500 мс + NORON 10 мс +
 * DISPON 100 мс из таблицы; блокирующая инициализация выполняется до запуска
 * IWDG, поэтому эти ~0.9 с не требуют подкормки.
 */
#include "st7735.h"

#include "iwdg.h"

#include "stm32h7xx_hal.h"

#include <stddef.h>

#define LCD_PORT GPIOE
#define LCD_BL_PIN  GPIO_PIN_10
#define LCD_CS_PIN  GPIO_PIN_11
#define LCD_SCK_PIN GPIO_PIN_12
#define LCD_DC_PIN  GPIO_PIN_13
#define LCD_SDA_PIN GPIO_PIN_14

#define LCD_BL_LOW()  (LCD_PORT->BSRR = (uint32_t)LCD_BL_PIN << 16U)
#define LCD_BL_HIGH() (LCD_PORT->BSRR = (uint32_t)LCD_BL_PIN)
#define LCD_CS_LOW()  (LCD_PORT->BSRR = (uint32_t)LCD_CS_PIN << 16U)
#define LCD_CS_HIGH() (LCD_PORT->BSRR = (uint32_t)LCD_CS_PIN)
#define LCD_DC_LOW()  (LCD_PORT->BSRR = (uint32_t)LCD_DC_PIN << 16U)
#define LCD_DC_HIGH() (LCD_PORT->BSRR = (uint32_t)LCD_DC_PIN)

/* D2PCLK2 = 120 МГц (AHB/APB /2 в SystemClock_Config), /16 -> 7.5 МГц. */
#define LCD_SPI4_PRESCALER SPI_BAUDRATEPRESCALER_16

/* Смещения окна green tab 1.8" в альбомном режиме (обмен осями):
   X/CASET = длинная ось панели (160 затворов, rowstart = 1),
   Y/RASET = короткая ось панели (128 источников, colstart = 2). */
#define LCD_XSTART 1U
#define LCD_YSTART 2U

/* Коды ST7735 (Adafruit_ST7735.h / ST7735R datasheet commands) */
#define LCD_CMD_SWRESET 0x01U
#define LCD_CMD_SLPOUT  0x11U
#define LCD_CMD_NORON   0x13U
#define LCD_CMD_INVOFF  0x20U
#define LCD_CMD_DISPON  0x29U
#define LCD_CMD_CASET   0x2AU
#define LCD_CMD_RASET   0x2BU
#define LCD_CMD_RAMWR   0x2CU
#define LCD_CMD_MADCTL  0x36U
#define LCD_CMD_COLMOD  0x3AU
#define LCD_CMD_FRMCTR1 0xB1U
#define LCD_CMD_FRMCTR2 0xB2U
#define LCD_CMD_FRMCTR3 0xB3U
#define LCD_CMD_INVCTR  0xB4U
#define LCD_CMD_PWCTR1  0xC0U
#define LCD_CMD_PWCTR2  0xC1U
#define LCD_CMD_PWCTR3  0xC2U
#define LCD_CMD_PWCTR4  0xC3U
#define LCD_CMD_PWCTR5  0xC4U
#define LCD_CMD_VMCTR1  0xC5U
#define LCD_CMD_GMCTRP1 0xE0U
#define LCD_CMD_GMCTRN1 0xE1U

#define LCD_DELAY_MAX 255U /* маркер Adafruit: 255 = 500 мс */

/* Формат таблиц как в Adafruit: [кол-во команд] {cmd, args|0x80-флаг задержки,
   [задержка], args...}. Значения перенесены дословно из Rcmd1/Rcmd2green/Rcmd3,
   кроме MADCTL: 0xA0 = MY|MV без BGR (альбомный режим = Adafruit rotation 1) и
   окон CASET/RASET: они переставлены под обмен осями (CASET = 160 столбцов,
   RASET = 128 строк). */
static const uint8_t s_init_r1[] = {
    15U,
    LCD_CMD_SWRESET, 0x80U, 150U,
    LCD_CMD_SLPOUT, 0x80U, LCD_DELAY_MAX,
    LCD_CMD_FRMCTR1, 3U, 0x01U, 0x2CU, 0x2DU,
    LCD_CMD_FRMCTR2, 3U, 0x01U, 0x2CU, 0x2DU,
    LCD_CMD_FRMCTR3, 6U, 0x01U, 0x2CU, 0x2DU, 0x01U, 0x2CU, 0x2DU,
    LCD_CMD_INVCTR, 1U, 0x07U,
    LCD_CMD_PWCTR1, 3U, 0xA2U, 0x02U, 0x84U,
    LCD_CMD_PWCTR2, 1U, 0xC5U,
    LCD_CMD_PWCTR3, 2U, 0x0AU, 0x00U,
    LCD_CMD_PWCTR4, 2U, 0x8AU, 0x2AU,
    LCD_CMD_PWCTR5, 2U, 0x8AU, 0xEEU,
    LCD_CMD_VMCTR1, 1U, 0x0EU,
    LCD_CMD_INVOFF, 0U,
    LCD_CMD_MADCTL, 1U, 0xA0U,
    LCD_CMD_COLMOD, 1U, 0x05U,
};

static const uint8_t s_init_r2_green[] = {
    2U,
    LCD_CMD_CASET, 4U, 0x00U, LCD_XSTART, 0x00U, LCD_XSTART + 159U,
    LCD_CMD_RASET, 4U, 0x00U, LCD_YSTART, 0x00U, LCD_YSTART + 127U,
};

static const uint8_t s_init_r3[] = {
    4U,
    LCD_CMD_GMCTRP1, 16U,
    0x02U, 0x1CU, 0x07U, 0x12U, 0x37U, 0x32U, 0x29U, 0x2DU,
    0x29U, 0x25U, 0x2BU, 0x39U, 0x00U, 0x01U, 0x03U, 0x10U,
    LCD_CMD_GMCTRN1, 16U,
    0x03U, 0x1DU, 0x07U, 0x06U, 0x2EU, 0x2CU, 0x29U, 0x2DU,
    0x2EU, 0x2EU, 0x37U, 0x3FU, 0x00U, 0x00U, 0x02U, 0x10U,
    LCD_CMD_NORON, 0x80U, 10U,
    LCD_CMD_DISPON, 0x80U, 100U,
};

/* Шрифт 5x7, ASCII 32..126: 7 строк на глиф, bit4 = левый пиксель. */
static const uint8_t s_font5x7[95][7] = {
    { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000 }, /* ' ' */
    { 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100, 0b00000 }, /* '!' */
    { 0b01010, 0b01010, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000 }, /* '"' */
    { 0b01010, 0b01010, 0b11111, 0b01010, 0b11111, 0b01010, 0b01010 }, /* '#' */
    { 0b00100, 0b01111, 0b10100, 0b01110, 0b00101, 0b11110, 0b00100 }, /* '$' */
    { 0b11000, 0b11000, 0b00010, 0b00100, 0b01000, 0b00011, 0b00011 }, /* '%' */
    { 0b01100, 0b10010, 0b10010, 0b01100, 0b10101, 0b10010, 0b01101 }, /* '&' */
    { 0b00100, 0b00100, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000 }, /* '\'' */
    { 0b00010, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00010 }, /* '(' */
    { 0b01000, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01000 }, /* ')' */
    { 0b00000, 0b01010, 0b00100, 0b11111, 0b00100, 0b01010, 0b00000 }, /* '*' */
    { 0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000 }, /* '+' */
    { 0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00100, 0b01000 }, /* ',' */
    { 0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000 }, /* '-' */
    { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b00000 }, /* '.' */
    { 0b00001, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b10000 }, /* '/' */
    { 0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110 }, /* '0' */
    { 0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 }, /* '1' */
    { 0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111 }, /* '2' */
    { 0b01110, 0b10001, 0b00001, 0b00110, 0b00001, 0b10001, 0b01110 }, /* '3' */
    { 0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010 }, /* '4' */
    { 0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110 }, /* '5' */
    { 0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110 }, /* '6' */
    { 0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000 }, /* '7' */
    { 0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110 }, /* '8' */
    { 0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100 }, /* '9' */
    { 0b00000, 0b00000, 0b00100, 0b00000, 0b00000, 0b00100, 0b00000 }, /* ':' */
    { 0b00000, 0b00000, 0b00100, 0b00000, 0b00000, 0b00100, 0b01000 }, /* ';' */
    { 0b00010, 0b00100, 0b01000, 0b10000, 0b01000, 0b00100, 0b00010 }, /* '<' */
    { 0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000 }, /* '=' */
    { 0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000 }, /* '>' */
    { 0b01110, 0b10001, 0b00010, 0b00100, 0b00000, 0b00100, 0b00000 }, /* '?' */
    { 0b01110, 0b10001, 0b10111, 0b10101, 0b10111, 0b10000, 0b01110 }, /* '@' */
    { 0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001 }, /* 'A' */
    { 0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110 }, /* 'B' */
    { 0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110 }, /* 'C' */
    { 0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100 }, /* 'D' */
    { 0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111 }, /* 'E' */
    { 0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000 }, /* 'F' */
    { 0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111 }, /* 'G' */
    { 0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001 }, /* 'H' */
    { 0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 }, /* 'I' */
    { 0b00111, 0b00100, 0b00100, 0b00100, 0b00100, 0b10100, 0b01000 }, /* 'J' */
    { 0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001 }, /* 'K' */
    { 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111 }, /* 'L' */
    { 0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001 }, /* 'M' */
    { 0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001 }, /* 'N' */
    { 0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110 }, /* 'O' */
    { 0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000 }, /* 'P' */
    { 0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101 }, /* 'Q' */
    { 0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001 }, /* 'R' */
    { 0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110 }, /* 'S' */
    { 0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100 }, /* 'T' */
    { 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110 }, /* 'U' */
    { 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100 }, /* 'V' */
    { 0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001 }, /* 'W' */
    { 0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001 }, /* 'X' */
    { 0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100 }, /* 'Y' */
    { 0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111 }, /* 'Z' */
    { 0b01110, 0b01000, 0b01000, 0b01000, 0b01000, 0b01000, 0b01110 }, /* '[' */
    { 0b10000, 0b10000, 0b01000, 0b00100, 0b00010, 0b00001, 0b00001 }, /* '\\' */
    { 0b01110, 0b00010, 0b00010, 0b00010, 0b00010, 0b00010, 0b01110 }, /* ']' */
    { 0b00100, 0b01010, 0b10001, 0b00000, 0b00000, 0b00000, 0b00000 }, /* '^' */
    { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111 }, /* '_' */
    { 0b01000, 0b00100, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000 }, /* '`' */
    { 0b00000, 0b00000, 0b01110, 0b00001, 0b01111, 0b10001, 0b01111 }, /* 'a' */
    { 0b10000, 0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b11110 }, /* 'b' */
    { 0b00000, 0b00000, 0b01110, 0b10001, 0b10000, 0b10001, 0b01110 }, /* 'c' */
    { 0b00001, 0b00001, 0b00001, 0b01111, 0b10001, 0b10001, 0b01111 }, /* 'd' */
    { 0b00000, 0b00000, 0b01110, 0b10001, 0b11111, 0b10000, 0b01110 }, /* 'e' */
    { 0b00110, 0b01000, 0b01000, 0b11110, 0b01000, 0b01000, 0b01000 }, /* 'f' */
    { 0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110 }, /* 'g' */
    { 0b10000, 0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001 }, /* 'h' */
    { 0b00000, 0b00100, 0b00000, 0b00100, 0b00100, 0b00100, 0b00100 }, /* 'i' */
    { 0b00010, 0b00000, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010 }, /* 'j' */
    { 0b10000, 0b10000, 0b10010, 0b10100, 0b11000, 0b10010, 0b10001 }, /* 'k' */
    { 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 }, /* 'l' */
    { 0b00000, 0b00000, 0b11010, 0b10101, 0b10101, 0b10101, 0b10101 }, /* 'm' */
    { 0b00000, 0b00000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001 }, /* 'n' */
    { 0b00000, 0b00000, 0b01110, 0b10001, 0b10001, 0b10001, 0b01110 }, /* 'o' */
    { 0b00000, 0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000 }, /* 'p' */
    { 0b00000, 0b01111, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001 }, /* 'q' */
    { 0b00000, 0b00000, 0b10110, 0b11000, 0b10000, 0b10000, 0b10000 }, /* 'r' */
    { 0b00000, 0b00000, 0b01111, 0b10000, 0b01110, 0b00001, 0b11110 }, /* 's' */
    { 0b01000, 0b01000, 0b01000, 0b11110, 0b01000, 0b01001, 0b00110 }, /* 't' */
    { 0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b10001, 0b01111 }, /* 'u' */
    { 0b00000, 0b00000, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100 }, /* 'v' */
    { 0b00000, 0b00000, 0b10001, 0b10001, 0b10101, 0b10101, 0b01010 }, /* 'w' */
    { 0b00000, 0b00000, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001 }, /* 'x' */
    { 0b00000, 0b10001, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110 }, /* 'y' */
    { 0b00000, 0b00000, 0b11111, 0b00010, 0b00100, 0b01000, 0b11111 }, /* 'z' */
    { 0b00110, 0b00100, 0b00100, 0b01000, 0b00100, 0b00100, 0b00110 }, /* '{' */
    { 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100 }, /* '|' */
    { 0b01100, 0b00010, 0b00010, 0b00100, 0b00010, 0b00010, 0b01100 }, /* '}' */
    { 0b00000, 0b00000, 0b01001, 0b10110, 0b00000, 0b00000, 0b00000 }, /* '~' */
};

/* Буфер кадра 40 960 Б в AXI SRAM (секция .axi_sram NOLOAD, 0x24000000). */
static uint16_t s_fb[ST7735_HEIGHT * ST7735_WIDTH]
    __attribute__((section(".axi_sram"), aligned(32)));
static uint32_t s_dirty[(ST7735_HEIGHT + 31U) / 32U] __attribute__((aligned(4)));
static uint32_t s_flush_row;
static uint32_t s_errors;
static uint32_t s_cfg_retries;
static uint8_t s_ready;

/* Ожидание условия SR с защитой от зависания (ошибка учитывается s_errors). */
static uint8_t lcd_wait_sr(uint32_t flag, uint32_t cycles)
{
    while ((SPI4->SR & flag) == 0UL) {
        if (--cycles == 0UL) {
            s_errors++;
            return 1U;
        }
    }
    return 0U;
}

/* Очистка флагов SR перед каждой транзакцией и при отказе (RM0433: обработка
   MODF = снять MODFC и перезапустить SPE 0->1 — каждый наш кадр и так циклится SPE) */
#define LCD_IFCR_CLEAR (SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_SUSPC | \
                        SPI_IFCR_OVRC | SPI_IFCR_MODFC | SPI_IFCR_TIFREC | SPI_IFCR_UDRC)

/* Одна транзакция TX: TSIZE=len, SPE, первый байт, CSTART, pump, EOT, SPE=0. */
static uint8_t lcd_xfer(const uint8_t *data, uint32_t len)
{
    uint32_t i;

    SPI4->CR2 = len & SPI_CR2_TSIZE_Msk;
    SPI4->IFCR = LCD_IFCR_CLEAR;
    SET_BIT(SPI4->CR1, SPI_CR1_SPE);
    if (lcd_wait_sr(SPI_SR_TXP, 20000UL) != 0U) {
        CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
        SPI4->IFCR = LCD_IFCR_CLEAR;
        return 1U;
    }
    *((__IO uint8_t *)&SPI4->TXDR) = data[0];
    SET_BIT(SPI4->CR1, SPI_CR1_CSTART);

    for (i = 1U; i < len; i++) {
        if (lcd_wait_sr(SPI_SR_TXP, 2048UL) != 0U) {
            CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
            SPI4->IFCR = LCD_IFCR_CLEAR;
            return 1U;
        }
        *((__IO uint8_t *)&SPI4->TXDR) = data[i];
    }
    if (lcd_wait_sr(SPI_SR_EOT, 20000UL) != 0U) {
        CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
        SPI4->IFCR = LCD_IFCR_CLEAR;
        return 1U;
    }
    SPI4->IFCR = LCD_IFCR_CLEAR;
    CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
    return 0U;
}

/* Команда с аргументами внутри одного окна CS: DC=0 для кода, DC=1 для данных. */
static uint8_t lcd_command(uint8_t cmd, const uint8_t *args, uint8_t nargs)
{
    uint8_t err;

    LCD_CS_LOW();
    LCD_DC_LOW();
    err = lcd_xfer(&cmd, 1U);
    if ((err == 0U) && (nargs != 0U)) {
        LCD_DC_HIGH();
        err = lcd_xfer(args, (uint32_t)nargs);
    }
    LCD_CS_HIGH();
    if (err != 0U) {
        s_errors++;
    }
    return err;
}

/* Данные кадра в текущее окно CASET/RASET: RAMWR + 256 байт строки y. */
static void lcd_write_row(uint16_t y)
{
    const uint16_t *row = &s_fb[(uint32_t)y * ST7735_WIDTH];
    uint8_t ramwr = LCD_CMD_RAMWR;
    uint32_t j;
    uint32_t guard;

    LCD_CS_LOW();
    LCD_DC_LOW();
    if (lcd_xfer(&ramwr, 1U) != 0U) {
        LCD_CS_HIGH();
        return;
    }
    LCD_DC_HIGH();

    SPI4->CR2 = (ST7735_WIDTH * 2U) & SPI_CR2_TSIZE_Msk;
    SPI4->IFCR = LCD_IFCR_CLEAR;
    SET_BIT(SPI4->CR1, SPI_CR1_SPE);
    if (lcd_wait_sr(SPI_SR_TXP, 20000UL) != 0U) {
        CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
        SPI4->IFCR = LCD_IFCR_CLEAR;
        LCD_CS_HIGH();
        s_errors++;
        return;
    }
    *((__IO uint8_t *)&SPI4->TXDR) = (uint8_t)(row[0] >> 8);
    *((__IO uint8_t *)&SPI4->TXDR) = (uint8_t)row[0];
    SET_BIT(SPI4->CR1, SPI_CR1_CSTART);

    for (j = 1U; j < ST7735_WIDTH; j++) {
        if (lcd_wait_sr(SPI_SR_TXP, 2048UL) != 0U) {
            CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
            SPI4->IFCR = LCD_IFCR_CLEAR;
            LCD_CS_HIGH();
            s_errors++;
            return;
        }
        *((__IO uint8_t *)&SPI4->TXDR) = (uint8_t)(row[j] >> 8);
        guard = 2048UL;
        while ((SPI4->SR & SPI_SR_TXP) == 0UL) {
            if (--guard == 0UL) {
                CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
                SPI4->IFCR = LCD_IFCR_CLEAR;
                LCD_CS_HIGH();
                s_errors++;
                return;
            }
        }
        *((__IO uint8_t *)&SPI4->TXDR) = (uint8_t)row[j];
    }
    if (lcd_wait_sr(SPI_SR_EOT, 40000UL) != 0U) {
        CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
        SPI4->IFCR = LCD_IFCR_CLEAR;
        LCD_CS_HIGH();
        return;
    }
    SPI4->IFCR = LCD_IFCR_CLEAR;
    CLEAR_BIT(SPI4->CR1, SPI_CR1_SPE);
    LCD_CS_HIGH();
}

static void lcd_flush_row(uint16_t y)
{
    uint16_t mem = (uint16_t)(y + LCD_YSTART);
    uint8_t caset[4] = { 0x00U, (uint8_t)LCD_XSTART, 0x00U,
                         (uint8_t)(LCD_XSTART + ST7735_WIDTH - 1U) };
    uint8_t raset[4] = { (uint8_t)(mem >> 8), (uint8_t)mem,
                         (uint8_t)(mem >> 8), (uint8_t)mem };

    if (lcd_command(LCD_CMD_CASET, caset, 4U) != 0U) {
        return;
    }
    if (lcd_command(LCD_CMD_RASET, raset, 4U) != 0U) {
        return;
    }
    lcd_write_row(y);
}

static void lcd_display_init(const uint8_t *prog)
{
    uint16_t pos = 1U;
    uint8_t count = prog[0];
    uint8_t i;

    for (i = 0U; i < count; i++) {
        uint8_t cmd = prog[pos++];
        uint8_t argd = prog[pos++];
        uint8_t nargs = argd & 0x7FU;
        uint16_t delay = 0U;

        if ((argd & 0x80U) != 0U) {
            delay = prog[pos++];
            if (delay == LCD_DELAY_MAX) {
                delay = 500U; /* Adafruit: 255 = максимум (500 мс) */
            }
        }
        (void)lcd_command(cmd, nargs != 0U ? &prog[pos] : NULL, nargs);
        pos += nargs;
        if (delay != 0U) {
            iwdg_refresh(); /* IWDG уже запущен; одиночная задержка <= 500 мс */
            HAL_Delay(delay);
        }
    }
}

static void lcd_set_pixel(uint16_t x, uint16_t y, uint16_t color)
{
    if ((x < ST7735_WIDTH) && (y < ST7735_HEIGHT)) {
        s_fb[(uint32_t)y * ST7735_WIDTH + x] = color;
        s_dirty[y >> 5] |= 1UL << (y & 31U);
    }
}

uint8_t st7735_init(void)
{
    GPIO_InitTypeDef init = {0};
    RCC_PeriphCLKInitTypeDef periph = {0};
    uint32_t cfg2;

    s_errors = 0UL;
    s_cfg_retries = 0UL;
    s_ready = 0U;
    s_flush_row = 0UL;

    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* Mode 0 до запуска SPI: SCK=LOW, SDA=LOW; CS HIGH; BL выключена (PE10 HIGH);
       DC LOW. PE12/PE14 временно обычные выходы, затем AF5. */
    HAL_GPIO_WritePin(LCD_PORT, LCD_BL_PIN | LCD_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_PORT, LCD_SCK_PIN | LCD_DC_PIN | LCD_SDA_PIN, GPIO_PIN_RESET);
    init.Pin = LCD_BL_PIN | LCD_CS_PIN | LCD_DC_PIN;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(LCD_PORT, &init);
    init.Pin = LCD_SCK_PIN | LCD_SDA_PIN;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(LCD_PORT, &init);

    /* RST экрана = SYS_RESET: выдержка >= 150 мс перед первой командой.
       IWDG уже запущен (main), каждый сегмент задержек < 500 мс — feeder здесь */
    iwdg_refresh();
    HAL_Delay(150);

    periph.PeriphClockSelection = RCC_PERIPHCLK_SPI45;
    periph.Spi45ClockSelection = RCC_SPI45CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
        s_errors++;
        return (uint8_t)s_errors;
    }
    __HAL_RCC_SPI4_CLK_ENABLE();
    __DSB(); /* периферийный мост должен взять тактирование до первой записи CFG */

    init.Pin = LCD_SCK_PIN | LCD_SDA_PIN;
    init.Mode = GPIO_MODE_AF_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = GPIO_AF5_SPI4;
    HAL_GPIO_Init(LCD_PORT, &init);

    /* CFG1: 8-битные кадры (DSIZE=0b0111), порог TXFIFO 1 данные, MBR /16.
       CFG2: MASTER, COMM=0b01 SIMPLEX_TX (stm32h7xx_ll_spi.h: LL_SPI_SIMPLEX_TX=
       SPI_CFG2_COMM_0; 0b10 — это SIMPLEX_RX, не transmit!), SSM=1 (управление
       CS программно, как SPI_NSS_SOFT у HAL: аппаратный NSS/SPI4.NSS-вход не
       участвует, иначе мастер с NSS=0 сразу выставляет MODF), MSB first,
       Mode 0 (CPOL=CPHA=0). CR1.SSI=1 — внутренний SS активный (требование
       SSM-мастеров). Первая после тактирования запись CFG2 на этой плате
       терялась (проверено вживую): после записи выполняется контрольное
       чтение; расхождение считается самовосстанавливающимся событием —
       повторная запись + счётчик st7735_cfg_retries(), в сбой инициализации
       оно не превращается; повторное расхождение = реальная ошибка s_errors. */
    SPI4->CFG1 = (0x07UL << SPI_CFG1_DSIZE_Pos) | (0x00UL << SPI_CFG1_FTHLV_Pos)
               | LCD_SPI4_PRESCALER;
    cfg2 = SPI_CFG2_MASTER | SPI_CFG2_COMM_0 | SPI_CFG2_SSM;
    SPI4->CFG2 = cfg2;
    __DSB();
    if ((SPI4->CFG2 & (SPI_CFG2_MASTER | SPI_CFG2_COMM | SPI_CFG2_SSM)) != cfg2) {
        s_cfg_retries++;
        SPI4->CFG2 = cfg2;
        __DSB();
        if ((SPI4->CFG2 & (SPI_CFG2_MASTER | SPI_CFG2_COMM | SPI_CFG2_SSM)) != cfg2) {
            s_errors++;
        }
    }
    SPI4->CR1 = SPI_CR1_SSI;
    SPI4->CR2 = 0UL;

    lcd_display_init(s_init_r1);
    lcd_display_init(s_init_r2_green);
    lcd_display_init(s_init_r3);

    s_ready = 1U;
    st7735_fill(ST7735_BLACK);
    st7735_backlight(1U);
    return (uint8_t)s_errors;
}

void st7735_backlight(uint8_t on)
{
    if (on != 0U) {
        LCD_BL_LOW(); /* активный LOW: подсветка включена */
    } else {
        LCD_BL_HIGH();
    }
}

void st7735_fill(uint16_t color)
{
    uint32_t i;
    uint32_t r;

    for (i = 0UL; i < (uint32_t)(ST7735_HEIGHT * ST7735_WIDTH); i++) {
        s_fb[i] = color;
    }
    for (r = 0UL; r < (uint32_t)((ST7735_HEIGHT + 31U) / 32U); r++) {
        s_dirty[r] = 0xFFFFFFFFUL;
    }
    s_flush_row = 0UL;
}

void st7735_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint16_t i;
    uint16_t j;

    if ((x >= ST7735_WIDTH) || (y >= ST7735_HEIGHT)) {
        s_errors++;
        return;
    }
    if ((uint32_t)x + w > ST7735_WIDTH) {
        w = (uint16_t)(ST7735_WIDTH - x);
    }
    if ((uint32_t)y + h > ST7735_HEIGHT) {
        h = (uint16_t)(ST7735_HEIGHT - y);
    }
    for (j = 0U; j < h; j++) {
        for (i = 0U; i < w; i++) {
            lcd_set_pixel((uint16_t)(x + i), (uint16_t)(y + j), color);
        }
    }
}

void st7735_text(uint16_t x, uint16_t y, const char *text, uint8_t scale,
                 uint16_t fg, uint16_t bg)
{
    uint16_t cx = x;
    uint8_t cell_w = (uint8_t)(6U * scale);
    const char *p;

    if ((text == NULL) || (scale == 0U) || (scale > 4U)) {
        s_errors++;
        return;
    }

    for (p = text; *p != '\0'; p++) {
        uint8_t code = (uint8_t)*p;
        const uint8_t *glyph;
        uint8_t r;
        uint8_t b;

        if ((code < 32U) || (code > 126U)) {
            code = 32U;
        }
        glyph = s_font5x7[code - 32U];

        for (r = 0U; r < 7U; r++) {
            for (b = 0U; b < 6U; b++) {
                uint8_t lit = ((b < 5U) && ((glyph[r] & (uint8_t)(0x10U >> b)) != 0U)) ? 1U : 0U;
                uint8_t s;
                for (s = 0U; s < scale; s++) {
                    lcd_set_pixel((uint16_t)(cx + b * scale + s),
                                  (uint16_t)(y + r * scale),
                                  lit != 0U ? fg : bg);
                }
            }
        }
        cx = (uint16_t)(cx + cell_w);
        if (cx + cell_w > ST7735_WIDTH) {
            break;
        }
    }
}

void st7735_flush_step(void)
{
    uint32_t sent = 0UL;

    if (s_ready == 0U) {
        return;
    }
    while ((sent < 2UL) && (s_flush_row < ST7735_HEIGHT)) {
        uint16_t y = (uint16_t)s_flush_row;
        uint32_t bit = 1UL << (s_flush_row & 31U);

        if ((s_dirty[s_flush_row >> 5] & bit) != 0UL) {
            s_dirty[s_flush_row >> 5] &= ~bit;
            lcd_flush_row(y);
            sent++;
        }
        s_flush_row++;
    }
    if (s_flush_row >= ST7735_HEIGHT) {
        s_flush_row = 0UL;
    }
}

uint32_t st7735_errors(void)
{
    return s_errors;
}

uint32_t st7735_cfg_retries(void)
{
    return s_cfg_retries;
}
