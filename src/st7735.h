/*
 * st7735.h — Шаг 2.5a: драйвер внешнего TFT 1.8" ST7735 (128x160, RGB565).
 *
 * Канон: docs/HARDWARE_CONNECTIONS.md 3, docs/04_MCU_ARCHITECTURE.md 6.
 * Пины: PE10 = LCD_LED (BL, активный LOW), PE11 = LCD_CS, PE12 = LCD_SCK
 * (AF5 SPI4), PE13 = LCD_DC (обычный выход), PE14 = LCD_SDA (AF5 SPI4 MOSI).
 * RST экрана сидит на SYS_RESET (NRST) — перед первой командой выдержка >= 150 мс.
 *
 * Шина: SPI4 (D2PCLK2 = 120 МГц, MBR /16 -> SCK 7.5 МГц, Mode 0, master TX-only);
 * программный CS на PE11. SPI1 (ПЛИС) драйвер не затрагивает.
 * Инициализация: профиль INITR_GREENTAB (таблица Adafruit ST7735, 1.8" 128x160,
 * смещения окна CASET 2..129 / RASET 1..160), палитра RGB (MADCTL без BGR),
 * INVOFF. Последовательность и аргументы перенесены из канона без правок.
 *
 * Кадр: буфер 128*160 RGB565 (40 960 Б) в AXI SRAM (секция .axi_sram, NOLOAD).
 * st7735_flush_step() отправляет не более 2 изменённых строк за проход (256 Б/строка,
 * 7.5 МГц -> ~290 мкс/строка) и не блокирует главный цикл.
 * Все вызовы — только из главного цикла (модуль не содержит ISR).
 */
#ifndef ST7735_H
#define ST7735_H

#include <stdint.h>

#define ST7735_WIDTH  128U
#define ST7735_HEIGHT 160U

#define ST7735_RGB565(r, g, b)                                                     \
    ((uint16_t)((((uint16_t)(r) & 0xF8U) << 8) |                                  \
                (((uint16_t)(g) & 0xFCU) << 3) |                                  \
                (((uint16_t)(b) & 0xF8U) >> 3)))

#define ST7735_BLACK 0x0000U
#define ST7735_WHITE 0xFFFFU
#define ST7735_CYAN  ST7735_RGB565(0U, 255U, 255U)
#define ST7735_YELLOW ST7735_RGB565(255U, 255U, 0U)
#define ST7735_RED   ST7735_RGB565(255U, 0U, 0U)

/* 0 = OK; иначе число ошибок инициализации (GPIO/SPI/транзакции). */
uint8_t st7735_init(void);

/* 1 = подсветка включена (PE10 = LOW, инверсная логика BL), 0 = выключена. */
void st7735_backlight(uint8_t on);

/* Залить кадр буфер (маркирует все строки грязными). */
void st7735_fill(uint16_t color);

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
