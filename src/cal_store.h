/*
 * cal_store.h — Шаг 2.4b: хранение и восстановление калибровки {B, K, sigma_z}.
 *
 * Канон: docs/01_SYSTEM_STRATEGY.md 6, docs/04_MCU_ARCHITECTURE.md 2 и 5
 * (Backup SRAM 0x38800000 4K — зеркало; Bank2 Sector7 0x081E0000 128K — журнал).
 *
 * Схема: журнал 64-байтовых записей в Flash-секторе (append-only, следующий свободный
 * слот), зеркало из одной записи в Backup SRAM. Запись выбирается по монотонному seq
 * и контролируется CRC-32 (IEEE 802.3, отражённый, полином 0xEDB88320).
 *
 * Проверенные факты по framework-stm32cubeh7 (STM32H743):
 *   FLASH_NB_32BITWORD_IN_FLASHWORD = 8 -> flash-слово 32 байта;
 *   HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, FlashAddress, DataAddress),
 *     FlashAddress выровнен по 32 байта, DataAddress — 32-битный указатель на буфер;
 *   HAL_FLASHEx_Erase: FLASH_EraseInitTypeDef{TypeErase, Banks, Sector, NbSectors,
 *     VoltageRange} и Banks применяется и при FLASH_TYPEERASE_SECTORS
 *     (stm32h7xx_hal_flash_ex.c:263-284) -> FLASH_BANK_2 + FLASH_SECTOR_7;
 *   __HAL_RCC_BKPRAM_CLK_ENABLE() — бит RCC_AHB4ENR_BKPRAMEN (stm32h7xx_hal_rcc.h:1573).
 *
 * Все вызовы — только из главного цикла: стирание и программирование Flash блокирующие.
 */
#ifndef CAL_STORE_H
#define CAL_STORE_H

#include <stddef.h>
#include <stdint.h>

/* "CAL1" в байтовом порядке; пустая (стёртая) запись имеет magic = 0xFFFFFFFF */
#define CAL_MAGIC 0x314C4143U
#define CAL_VERSION 1U
#define CAL_RECORD_SIZE 64U

/* Журнал в Bank2 Sector7 (линкер: CAL_FLASH, __cal_flash_base) */
#define CAL_FLASH_BASE 0x081E0000U
#define CAL_FLASH_SECTOR_SIZE 0x20000U
#define CAL_FLASH_MAX_RECORDS (CAL_FLASH_SECTOR_SIZE / CAL_RECORD_SIZE) /* 2048 */

/* Зеркало в Backup SRAM (линкер: BKPSRAM, секция .backup_sram) */
#define CAL_BKP_BASE 0x38800000U

/* Флаги записи */
#define CAL_FLAG_CAL_VALID 0x00000001U /* базовая линия B задана (Auto-Zero выполнен) */
#define CAL_FLAG_REF_OK    0x00000002U /* масштаб K принят REF-CHECK */
#define CAL_FLAG_CLEARED   0x00000004U /* калибровка сброшена в номинал */

/* Образцовое напряжение REF-CHECK, мкВ (U_ион на входе DA9, ДО делителя R17/Rc).
   Шагом 2.5b используется резервное поле выровненной вставки (offset 12): запись
   остаётся 64 байта, crc32 — на offset 44, и значение попадает в область CRC.
   Записи Шага 2.4 имеют здесь 0 -> cal_record_v_cal_uv() возвращает номинал. */
#define CAL_V_CAL_UV_DEFAULT 7000000U /* 7.000000 В (LTZ1000ACH, Uоп) */
#define CAL_V_CAL_UV_MAX     9990000U /* потолок ввода 9.990000 В */

typedef enum {
    CAL_SRC_NONE = 0,    /* годной записи нет ни в Backup SRAM, ни в Flash */
    CAL_SRC_BKPRAM = 1,  /* восстановлено из зеркала Backup SRAM */
    CAL_SRC_FLASH = 2    /* восстановлено из журнала Flash */
} cal_source_t;

typedef struct {
    uint32_t magic;       /* CAL_MAGIC */
    uint32_t version;     /* CAL_VERSION */
    uint32_t seq;         /* монотонный номер записи */
    uint32_t v_cal_uv;    /* образцовое напряжение REF-CHECK, мкВ (0 = номинал) */
    double b;             /* базовая линия B, коды */
    double k;             /* масштаб K, В/код */
    double sigma_z;       /* СКО Auto-Zero, коды */
    uint32_t flags;       /* CAL_FLAG_* */
    uint32_t crc32;       /* CRC-32 по первым offsetof(cal_record_t, crc32) байтам */
    uint32_t reserved[4]; /* всегда 0; доводит запись до 64 байт */
} cal_record_t;

typedef struct {
    cal_source_t source;
    uint32_t last_seq;      /* seq восстановленной или последней созданной записи */
    uint32_t next_slot;     /* следующий свободный слот журнала; CAL_FLASH_MAX_RECORDS = сектор полон */
    uint32_t bkp_writes;
    uint32_t bkp_errors;    /* несовпадение контрольного чтения зеркала Backup SRAM */
    uint32_t flash_writes;
    uint32_t flash_erases;
    uint32_t flash_errors;  /* ошибки unlock/erase/program/readback */
    uint32_t bad_records;   /* повреждённые или чужие записи в журнале */
    uint32_t erase_pending; /* 1 = сектор требует стирания перед следующей записью */
} cal_store_stats_t;

/* CRC-32 IEEE 802.3: отражённый, инициализация 0xFFFFFFFF, финальное инвертирование */
uint32_t cal_crc32(const uint8_t *data, uint32_t len);

/* Включает Backup SRAM и зеркало регулятора, читает BKPRAM, затем журнал Flash.
   Возвращает cal_source_t. Также отражает найденную запись в Backup SRAM. */
uint32_t cal_store_init(void);

cal_source_t cal_store_source(void);

/* 1 = есть восстановленная запись (копируется в out, иначе out обнуляется) */
uint8_t cal_store_load(cal_record_t *out);

/* 1 = восстановленная запись годна к применению (CAL_VALID и не CLEARED) */
uint8_t cal_store_is_valid(void);

/* Образцовое напряжение из записи; 0 / 0xFFFFFFFF (старые записи Шага 2.4) -> номинал */
uint32_t cal_record_v_cal_uv(const cal_record_t *rec);

/* Действующее образцовое напряжение REF-CHECK, мкВ: значение, которым штампуется
   каждая новая запись журнала. Инициализируется из восстановленной записи.
   Setter: 0 = принято, 1 = отклонено (0 или > CAL_V_CAL_UV_MAX). */
uint32_t cal_store_v_cal_uv(void);
uint8_t cal_store_set_v_cal_uv(uint32_t v_cal_uv);

/* Быстрое обновление зеркала Backup SRAM (после Auto-Zero) */
uint8_t cal_store_save_bkpram(double b, double k, double sigma_z, uint32_t flags);

/* Append новой записи в журнал Flash + зеркало Backup SRAM (после REF-CHECK).
   Сектор стирается только если он полон или следующий слот повреждён. */
uint8_t cal_store_save_flash(double b, double k, double sigma_z, uint32_t flags);

/* Новая запись с CAL_FLAG_CLEARED в Backup SRAM и в журнале Flash */
uint8_t cal_store_clear(void);

void cal_store_get_stats(cal_store_stats_t *out);

#endif /* CAL_STORE_H */
