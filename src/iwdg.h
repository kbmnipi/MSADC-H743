/*
 * iwdg.h — Шаг 2.5a: аппаратный сторожевой таймер IWDG1 (LSI).
 *
 * Канон: docs/04_MCU_ARCHITECTURE.md 6 ("Аппаратный IWDG: таймаут ~1 с,
 * сбрасывается из главного цикла").
 *
 * Таймаут: LSI = 17..47 кГц (typ 32 кГц, RM0433 Section "LSI characteristics"),
 * prescaler /64 -> 265.6..734.4 Гц, reload 800 -> таймаут 1.09..3.01 с
 * (nominal 1.60 с). Главный цикл кормит таймер на каждой итерации; длинная
 * операция стирания Flash-сектора (cal_store) оборачивается iwdg_refresh().
 *
 * Модуль запускается ПОСЛЕ инициализации дисплея (блокирующие ~0.9 с задержки
 * INITR_GREENTAB не должны попадать в окно сторожа) и до входа в while(1).
 * Все вызовы — только из главного цикла.
 */
#ifndef IWDG_H
#define IWDG_H

#include <stdint.h>

/* 0 = запущен; 1 = ошибка (LSI не ready или HAL_IWDG_Init/Refresh сбой). */
uint8_t iwdg_init(void);

/* Перезагрузка счётчика (KR = 0xAAAA). */
void iwdg_refresh(void);

uint32_t iwdg_errors(void);

#endif /* IWDG_H */
