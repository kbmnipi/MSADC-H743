/*
 * spi_comm.h — Шаг 2.3: связь MCU STM32H743 <-> ПЛИС EP4CE6 по SPI1.
 *
 * Канон протокола: docs/01_SYSTEM_STRATEGY.md 4, docs/03_FPGA_ARCHITECTURE.md 3-4.
 * Единый владелец SPI1 — ISR-цепочка (EXTI1 = FRONT RDY, приоритет 0; SPI1 = приорит 1).
 * Главный цикл не обращается к SPI1: только spi_comm_request() и spi_comm_get_stats().
 *
 * План обмена (побайтовый, CSN переключается на каждый байт):
 *   горячий путь (5 кадров): 0x80 -> stale, 0xA0 -> LO, 0xC0 -> MID, 0xC0 -> HI, 0x41 CLR_PENDING
 *   STATUS / DIAG (2 кадра): prime (адрес) -> чтение значения primed-адреса
 * Сборка 24-битного знакового C[k] — только через uint32_t (без UB).
 */
#ifndef SPI_COMM_H
#define SPI_COMM_H

#include <stdint.h>

#define SPI_COMM_RING_SIZE 1024U

/* Карта регистров ПЛИС: MOSI[7:5] = адрес, MOSI[4:0] = данные при записи */
#define SPI_COMM_ADDR_NONE       0x00U  /* резерв, читается как 0x00 */
#define SPI_COMM_ADDR_STATUS     0x20U  /* 0b001 R */
#define SPI_COMM_ADDR_CONTROL    0x40U  /* 0b010 W: bit0 = CLR_PENDING */
#define SPI_COMM_ADDR_DIAG       0x60U  /* 0b011 R */
#define SPI_COMM_ADDR_DATA_LO    0x80U  /* 0b100 R */
#define SPI_COMM_ADDR_DATA_MID   0xA0U  /* 0b101 R */
#define SPI_COMM_ADDR_DATA_HI    0xC0U  /* 0b110 R */
#define SPI_COMM_ADDR_DATA_TOP   0xE0U  /* 0b111 R */
#define SPI_COMM_CTRL_CLR_PENDING 0x41U /* CONTROL.CLR_PENDING = 1 */
#define SPI_COMM_FRAME_PRIME     0x00U  /* dummy-кадр для опроса STATUS/DIAG */

#define SPI_COMM_STATUS_PENDING    0x01U
#define SPI_COMM_STATUS_PLL_LOCK   0x02U
#define SPI_COMM_STATUS_SAT_FAULT  0x04U

/* Предел принятия отсчёта: |C| <= 125 000 (docs/01 5); ПЛИС sat_fault при |C| > 120 000 */
#define SPI_COMM_SAMPLE_LIMIT 125000

typedef enum {
    SPI_COMM_REQ_STATUS = 0,
    SPI_COMM_REQ_DIAG = 1
} spi_comm_request_t;

typedef struct {
    uint32_t accepted;      /* принятые отсчёты C[k], записанные в кольцо */
    uint32_t rejected;      /* отсчёты вне допустимого диапазона */
    uint32_t spi_errors;    /* OVR / MODF / FRE / UDR / SUSP / нет события */
    uint32_t late_rdy;      /* фронт RDY при занятой шине */
    uint32_t status_reads;  /* завершённые опросы STATUS */
    uint32_t diag_reads;    /* завершённые опросы DIAG */
    int32_t last_sample;    /* последний принятый C[k] */
    uint8_t status_byte;    /* последний STATUS */
    uint8_t diag_byte;      /* последний DIAG (EDGES) */
} spi_comm_stats_t;

/* 0 = OK; иначе код HAL (HAL_ERROR / HAL_TIMEOUT / HAL_BUSY) */
uint32_t spi_comm_init(void);

/* Запрос опроса в свободном слоте между отсчётами (атомарный флаг, ISR-исполнитель) */
void spi_comm_request(spi_comm_request_t request);

void spi_comm_get_stats(spi_comm_stats_t *out);

/* Доступ к кольцу отсчётов (DTCM) для дециматора (Шаг 2.4) */
uint32_t spi_comm_ring_head(void);
int32_t spi_comm_ring_at(uint32_t index);

#endif /* SPI_COMM_H */
