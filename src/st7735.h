/*
 * st7735.h — Шаг 2.5a/2.5b: драйвер внешнего TFT 1.8" ST7735 (RGB565),
 * альбомная ориентация 160x128.
 *
 * Канон: docs/HARDWARE_CONNECTIONS.md 3, docs/04_MCU_ARCHITECTURE.md 6.
 * Пины: PE10 = LCD_LED (BL, активный LOW), PE11 = LCD_CS, PE12 = LCD_SCK
 * (AF5 SPI4), PE13 = LCD_DC (обычный выход), PE14 = LCD_SDA (AF5 SPI4 MOSI).
 * RST экрана сидит на SYS_RESET (NRST) — перед первой командой выдержка >= 150 мс.
 *
 * Шина: SPI4 (D2PCLK2 = 120 МГц, MBR /16 -> SCK 7.5 МГц, Mode 0, master TX-only);
 * программный CS на PE11. SPI1 (ПЛИС) драйвер не затрагивает.
 * Инициализация: профиль INITR_GREENTAB (таблица Adafruit ST7735, 1.8" 128x160),
 * палитра RGB (MADCTL без BGR), INVOFF.
 *
 * ОРИЕНТАЦИЯ (Шаг 2.5c). Панель 1.8" green tab: 128 источников (короткая ось,
 * 2 незадействованных отвода -> colstart = 2) и 160 затворов (длинная ось,
 * rowstart = 1). Альбомный режим = row/column exchange, за него отвечает бит
 * MV = 0x20, поэтому ось CASET становится длинной осью (160, смещение rowstart
 * = 1), а ось RASET — короткой (128, смещение colstart = 2):
 *   MADCTL = 0xA0 = MY(0x80)|MV(0x20), без BGR(0x08) — канон Adafruit
 *            setRotation(1); 0xC0 = MY|MX — это портрет rotation 0 (без MV);
 *   CASET = 1..160 (ровно 160 столбцов = ST7735_WIDTH),
 *   RASET = 2..129 (ровно 128 строк = ST7735_HEIGHT).
 * Логические координаты кадра 0..159 / 0..127 покрывают все активные пиксели,
 * 2-пиксельной мёртвой полосы по краю не остаётся. Если картинка окажется
 * перевёрнутой на 180 градусов, значение MADCTL меняется на 0x60 = MX|MV
 * (rotation 3) без изменения окон.
 *
 * Кадр: буфер 160*128 RGB565 (40 960 Б) в AXI SRAM (секция .axi_sram, NOLOAD).
 * st7735_flush_step() отправляет не более 2 изменённых строк за проход (320 Б/строка,
 * 7.5 МГц -> ~341 мкс/строка) и не блокирует главный цикл.
 * Все вызовы — только из главного цикла (модуль не содержит ISR).
 */
#ifndef ST7735_H
#define ST7735_H

#include <stdint.h>

#define ST7735_WIDTH  160U
#define ST7735_HEIGHT 128U

#define ST7735_RGB565(r, g, b)                                                     \
    ((uint16_t)((((uint16_t)(r) & 0xF8U) << 8) |                                  \
                (((uint16_t)(g) & 0xFCU) << 3) |                                  \
                (((uint16_t)(b) & 0xF8U) >> 3)))

#define ST7735_BLACK 0x0000U
#define ST7735_WHITE 0xFFFFU
#define ST7735_CYAN  ST7735_RGB565(0U, 255U, 255U)
#define ST7735_YELLOW ST7735_RGB565(255U, 255U, 0U)
#define ST7735_RED   ST7735_RGB565(255U, 0U, 0U)
#define ST7735_GREEN ST7735_RGB565(0U, 220U, 0U)
#define ST7735_BLUE  ST7735_RGB565(80U, 120U, 255U)
#define ST7735_MAGENTA ST7735_RGB565(230U, 60U, 200U)
#define ST7735_ORANGE ST7735_RGB565(255U, 130U, 0U)
#define ST7735_GRAY  ST7735_RGB565(110U, 110U, 110U)

/* 0 = OK; иначе число ошибок инициализации (GPIO/SPI/транзакции). */
uint8_t st7735_init(void);

/* 1 = подсветка включена (PE10 = LOW, инверсная логика BL), 0 = выключена. */
void st7735_backlight(uint8_t on);

/* Залить кадр буфер (маркирует все строки грязными). */
void st7735_fill(uint16_t color);

/* Прямоугольник w x h с левого верхнего угла (x, y) — под цветные бейджи. */
void st7735_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);

/* Текст ASCII 32..126 шрифтом 5x7 с масштабом scale (1..4); ячейка (5+1)*scale.
   Пробеги фона гарантированно затирают прежние пиксели. */
void st7735_text(uint16_t x, uint16_t y, const char *text, uint8_t scale,
                 uint16_t fg, uint16_t bg);

/* Неблокирующий шаг: выводит до 2 грязных строк кадра по SPI4. */
void st7735_flush_step(void);

/* Накопленные ошибки транзакций SPI4 (проверяется из главного цикла). */
uint32_t st7735_errors(void);

/* Счётчик самовосстановившихся записей CFG2 (первая запись после тактирования
   терялась на плате; повторная запись помогает — диагностика, не сбой). */
uint32_t st7735_cfg_retries(void);

#endif /* ST7735_H */
