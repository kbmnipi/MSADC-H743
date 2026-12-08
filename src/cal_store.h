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
 *   HAL_FLASH_Unlock()/HAL_FLASH_Lock() работают сразу с обоими банками (KEYR2 и
 *     CR2.LOCK — stm32h7xx_hal_flash.c:867-935), т.е. доступ к CR2/SR2/CCR2 только
 *     между ними;
 *   раскладка CR2/SR2 совпадает с CR1/SR1, макросы имени банка не несут:
 *     FLASH_CR_SER (bit2), FLASH_CR_PSIZE_Pos = 4, FLASH_CR_START (bit7),
 *     FLASH_CR_SNB_Pos = 8 (stm32h743xx.h:10709-10728); HAL применяет те же макросы
 *     к FLASH->CR2 (stm32h7xx_hal_flash_ex.c:1218-1231), FLASH_VOLTAGE_RANGE_3 =
 *     FLASH_CR_PSIZE_1 = x32 (stm32h7xx_hal_flash_ex.h:217), FLASH_SECTOR_7 = 7U
 *     (stm32h7xx_hal_flash.h:355);
 *   флаги банка 2 = FLASH_SR_x | 0x80000000 (stm32h7xx_hal_flash.h:210-236),
 *     читаются из FLASH->SR2 и снимаются записью в FLASH->CCR2
 *     (__HAL_FLASH_GET_FLAG_BANK2 — там же:644, __HAL_FLASH_CLEAR_FLAG_BANK2 — :693);
 *   HAL ждёт окончания операции по QW и сидит в цикле до FLASH_TIMEOUT_VALUE =
 *     50000 мс (stm32h7xx_hal_flash.c:105, 1076-1102) — больше таймаута IWDG
 *     (1.09..3.01 с), поэтому и стирание сектора, и программирование flash-слова
 *     (BUG-1 и BUG-3 Шага 2.5e) ведут собственный цикл ожидания SR2 с
 *     iwdg_refresh() внутри; HAL_FLASH_Program() не применяется: тот же
 *     FLASH_WaitForLastOperation() стоит и в нём (stm32h7xx_hal_flash.c:185-300);
 *   PSIZE для программирования HAL не выставляет (в stm32h7xx_hal_flash.c макроса
 *     FLASH_CR_PSIZE нет вовсе; PSIZE ставит только путь стирания в
 *     stm32h7xx_hal_flash_ex.c:1118-1232), поэтому собственный программатор сам
 *     выставляет FLASH_VOLTAGE_RANGE_3 = x32 перед записью 8 слов и снимает PSIZE
 *     после операции;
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
#define CAL_V_CAL_UV_DEFAULT 7093000U /* 7.093000 В (фактический U_ион на входе DA9) */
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
    uint32_t last_wait_ms;  /* ожидание свободы Bank2 в cal_store_init(), мс */
    uint32_t last_erase_ms; /* длительность последнего стирания Sector7, мс */
    uint32_t last_clear_ms; /* длительность последнего cal_store_clear(), мс */
    uint32_t erase_timeouts;    /* ожидание Bank2 вышло за CAL_FLASH_TIMEOUT_MS */
    uint32_t erase_error_flags; /* значение SR2 при ошибке стирания (для отладки) */
    uint32_t last_prog_ms;      /* длительность программирования 2 flash-слов последней записи, мс */
    uint32_t program_timeouts;  /* ожидание Bank2 вышло за CAL_FLASH_TIMEOUT_MS при записи */
    uint32_t program_error_flags; /* значение SR2 при ошибке программирования */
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
   Сектор стирается только если он полон или следующий слот повреждён; стирание
   Sector7 — собственным циклом ожидания SR2 с iwdg_refresh() внутри, длительность
   попадает в stats.last_erase_ms. */
uint8_t cal_store_save_flash(double b, double k, double sigma_z, uint32_t flags);

/* Новая запись с CAL_FLAG_CLEARED в Backup SRAM и в журнале Flash.
   Полная длительность — в stats.last_clear_ms (печатается в строке "CAL cleared t=.."). */
uint8_t cal_store_clear(void);

/* Диагностика BUG-3 (Шаг 2.5e): поэтапный трекер записи журнала. Колбэк назначает
   главный цикл; вызовы трека — только из главного цикла (не из ISR). По ним видно,
   на каком этапе главный цикл не вернулся (в живом логе сброс IWDG случается ровно
   здесь). stage — CAL_STG_*, sr2 — снимок FLASH->SR2 в момент этапа, ms — HAL_GetTick(). */
#define CAL_STG_SAVE_START   1U  /* cal_store_save_flash() начата */
#define CAL_STG_ERASE_DONE   2U  /* стирание Sector7 завершено (если требовалось) */
#define CAL_STG_WORD1_DONE   3U  /* первое flash-слово записано и банк свободен */
#define CAL_STG_WORD2_DONE   4U  /* второе flash-слово записано и банк свободен */
#define CAL_STG_READBACK_OK  5U  /* контрольное чтение журнала совпало */
#define CAL_STG_MIRROR_DONE  6U  /* зеркало Backup SRAM обновлено */
#define CAL_STG_SAVE_DONE    7U  /* сохранение завершено успешно */
#define CAL_STG_READBACK_BAD 8U  /* контрольное чтение журнала НЕ совпало */
#define CAL_STG_WORD1_FAIL   9U  /* ошибка/таймаут первого flash-слова */
#define CAL_STG_WORD2_FAIL  10U  /* ошибка/таймаут второго flash-слова */
#define CAL_STG_ERASE_FAIL  11U  /* ошибка/таймаут стирания Sector7 */
#define CAL_STG_READ_BEGIN  12U  /* началось снятие строк DCache перед контрольным чтением */
#define CAL_STG_READ_GO     13U  /* DCache снят, начинается чтение журнала из Flash */
#define CAL_STG_READ_BACK   14U  /* чтение журнала вернулось, начинается сравнение */

void cal_store_set_trace(void (*fn)(uint32_t stage, uint32_t sr2, uint32_t ms));

void cal_store_get_stats(cal_store_stats_t *out);

#endif /* CAL_STORE_H */
