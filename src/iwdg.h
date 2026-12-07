/*
 * iwdg.h — Шаг 2.5a: аппаратный сторожевой таймер IWDG1 (LSI).
 *
 * Канон: docs/04_MCU_ARCHITECTURE.md 6 ("Аппаратный IWDG: таймаут 1.09…3.01 с,
 * сбрасывается из главного цикла и из циклов ожидания Flash").
 *
 * Таймаут: LSI = 17..47 кГц (typ 32 кГц, RM0433 Section "LSI characteristics"),
 * prescaler /64 -> 265.6..734.4 Гц, reload 800 -> таймаут 1.09..3.01 с
 * (nominal 1.60 с). Главный цикл кормит таймер на каждой итерации; длинные
 * ожидания Flash (цикл стирания Sector7 и подготовка Bank2 в cal_store.c) кормятся
 * внутри своих polling-циклов.
 *
 * Модуль запускается в main.c после cal_store_init() и ДО st7735_init(): отказ
 * дисплея должен уходить в сброс сторожа, а не в вечный висяк Error_Handler();
 * сами задержки st7735_init() (< 500 мс на сегмент) кормят сторож из st7735.c
 * (iwdg_refresh()). Вызовы из cal_store_init() (сторож ещё не запущен) безопасны:
 * iwdg_refresh() при s_started = 0 ничего не делает.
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
