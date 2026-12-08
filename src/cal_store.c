/*
 * cal_store.c — Шаг 2.4b: хранение и восстановление калибровки {B, K, sigma_z}.
 *
 * Канон API — src/cal_store.h. Размещение — docs/04_MCU_ARCHITECTURE.md 2 и 5 и
 * ld/stm32h743vit6_msadc.ld: журнал в Bank2 Sector7 (0x081E0000 128K, область
 * CAL_FLASH, символы __cal_flash_base / __cal_flash_end), зеркало в Backup SRAM
 * (0x38800000 4K, секция .backup_sram NOLOAD — держится от VBAT).
 *
 * ПОЧЕМУ ЖУРНАЛ APPEND-ONLY. Flash-слово (32 байта: FLASH_NB_32BITWORD_IN_FLASHWORD
 * = 8 в stm32h743xx.h) можно программировать только в стёртой (0xFF) области: запись
 * в уже занятый слот без стирания даёт побитовое И старого и нового содержимого, то
 * есть молча портит запись и разрушает её CRC. Поэтому каждая калибровка — новый
 * слот, а восстановление выбирает запись с максимальным seq и проверяет CRC-32:
 * полузаписанные и чужие записи просто отбрасываются, журнал переживает обрыв
 * питания в любой момент, кроме самого момента стирания сектора.
 *
 * ПОЧЕМУ СТИРАНИЕ ТОЛЬКО ПРИ ПОЛНОМ ИЛИ ПОВРЕЖДЁННОМ СЕКТОРЕ. Стирание — единственная
 * операция, уничтожающая историю калибровок: оно выполняется только когда слоты
 * кончились (next_slot == CAL_FLASH_MAX_RECORDS или выставлен erase_pending) либо
 * когда в журнале найдена не пустая и не валидная запись (bad_records). До тех пор
 * журнал только растёт.
 *
 * ПОЧЕМУ СТИРАНИЕ ВЕДЁТСЯ СВОИМ ЦИКЛОМ, А НЕ HAL_FLASHEx_Erase (BUG-1 Шага 2.5c).
 * В живом логе (запись 13:31..13:44 по местному времени стенда, msadc_k2.log) два
 * сброса IWDG (RST=IWDG) стоят ровно в конце пути CAL_CLEAR: последний нормальный
 * отчёт 16:35:42.851 -> баннер 16:35:44.742 (разрыв 1.89 с) и UI key='7' cmd=6
 * 16:36:08.670 -> баннер 16:36:10.295 (разрыв 1.62 с); строка "CAL cleared" ни в
 * одном случае не напечатана, но зеркало Backup SRAM уже создано (после ребута
 * CAL src=BKPRAM seq=45 и seq=47). Причина: HAL_FLASHEx_Erase ждёт окончания через
 * FLASH_WaitForLastOperation(FLASH_TIMEOUT_VALUE) с FLASH_TIMEOUT_VALUE = 50000 мс
 * (stm32h7xx_hal_flash_ex.c:103, stm32h7xx_hal_flash.c:105), то есть главный цикл
 * может висеть внутри HAL до 50 с, а IWDG (LSI/64, reload 800) срабатывает через
 * 1.09..3.01 с. Подкормка iwdg_refresh() ДО и ПОСЛЕ вызова HAL этого не покрывает:
 * внутри polling-цикла HAL кормить сторож нечем. Здесь — собственный цикл: ожидание
 * свободы Bank2 по SR2 (BSY/QW) с iwdg_refresh() каждые CAL_IWDG_REFRESH_MS и
 * собственным пределом CAL_FLASH_TIMEOUT_MS; длительность стирания замеряется через
 * HAL_GetTick() и печатается ("CAL cleared t=... er=...").
 *
 * ПОЧЕМУ ПРОГРАММИРОВАНИЕ ВЕДЁТСЯ СВОИМ ЦИКЛОМ, А НЕ HAL_FLASH_Program (BUG-3 Шага
 * 2.5e). Тот же 50-секундный polling стоит в HAL_FLASH_Program() дважды: перед
 * выставлением PG и после записи 8 слов (stm32h7xx_hal_flash.c:185-300), и ждёт он
 * снятия FLASH_FLAG_QW_BANK2 (stm32h7xx_hal_flash.c:1076-1102). В живом логе
 * msadc_live3.log ручной REF-CHECK (клавиша '4') завис ровно там: последний отчёт
 * 11:57:48.637 -> баннер 11:57:50.498 RST=IWDG (разрыв 1.861 с), "REF q=0 ..." не
 * напечатана, при этом запись seq=71 в журнале целая (после ребута CAL seq=71
 * nxt=11, bad=0, ep=0) — программирование дошло до конца, а главный цикл не вернулся
 * из ожидания. Дополнительно: PSIZE для программирования HAL не выставляет вовсе
 * (в stm32h7xx_hal_flash.c макроса FLASH_CR_PSIZE нет; PSIZE ставит только путь
 * стирания), а для 256-битного flash-слова при VDD 3.3 В он обязан быть x32.
 *
 * ВОССТАНОВЛЕНИЕ ПОСЛЕ ОБРЫВА СТИРАНИЯ. Сброс посреди стирания оставляет во Flash-
 * контроллере незавершённую операцию и установленные биты CR2 (SER/SNB/START) и
 * флаги SR2; первое же обращение к журналу (чтение Bank2 при занятом банке или
 * HAL_FLASH_Program с SER=1) ушло бы в то же самое 50-секундное ожидание. Поэтому
 * cal_store_init() перед сканированием журнала разблокирует CR, ждёт свободу Bank2
 * с подкормкой IWDG и снимает остатки (CR2 -> 0 в части PG/SER/BER/SNB/PSIZE/START,
 * флаги SR2 — записью в CCR2), как это делает HAL после своей операции.
 *
 * ФАКТЫ ПО РЕГИСТРАМ (проверено по установленному framework-stm32cubeh7):
 *   CR1 и CR2 имеют одинаковую раскладку, CMSIS-имена без суффикса банка:
 *     FLASH_CR_SER (bit2), FLASH_CR_PSIZE_Pos=4 (FLASH_VOLTAGE_RANGE_3 =
 *     FLASH_CR_PSIZE_1, x32 — stm32h7xx_hal_flash_ex.h:217), FLASH_CR_START (bit7),
 *     FLASH_CR_SNB_Pos=8/Msk 0x7 (stm32h743xx.h:10709-10728); HAL сам применяет эти
 *     макросы к FLASH->CR2 (stm32h7xx_hal_flash_ex.c:1218-1231);
 *   флаги банка 2 несут маркер банка в bit31 и маскируются при доступе:
 *     FLASH_FLAG_BSY_BANK2/QW_BANK2/EOP_BANK2/ALL_ERRORS_BANK2 = FLASH_SR_x | 0x80000000
 *     (stm32h7xx_hal_flash.h:210-236); __HAL_FLASH_GET_FLAG_BANK2 читает FLASH->SR2
 *     со снятием mask 0x7FFFFFFF (там же:644), __HAL_FLASH_CLEAR_FLAG_BANK2 пишет
 *     FLASH->CCR2 (там же:693);
 *   HAL ждёт окончания по флагу QW, а не BSY (stm32h7xx_hal_flash.c:1076-1102),
 *     после чего снимает EOP/ошибки через CCR2 и гасит SER|SNB в CR2
 *     (stm32h7xx_hal_flash_ex.c:272-283);
 *   HAL_FLASH_Unlock()/HAL_FLASH_Lock() открывают и закрывают ОБА банка
 *     (KEYR2/CR2.LOCK — stm32h7xx_hal_flash.c:867-935), поэтому запись в CR2/SR2
 *     возможна только между ними.
 *
 * ПРОГРАММИРОВАНИЕ БАНКА 2 ПРИ ИСПОЛНЕНИИ КОДА ИЗ БАНКА 1. Код и .isr_vector лежат в
 * Bank1 (исполняемая область FLASH = 1920K = Bank1 Sector0..7 + Bank2 Sector0..6,
 * ASSERT в .ld не даёт коду задевать сектор калибровки), журнал — в Bank2 Sector7.
  * Это штатный двухбанковый случай H743: программирование и стирание Bank2 не мешают
  * выборке инструкций из Bank1. ISR SPI1/EXTI1 работают только с DTCM-кольцом и регистрами
 * периферии и к Flash не обращаются вовсе, поэтому их латентность от операции не
 * зависит; все вызовы модуля — из главного цикла.
 *
 * ЗАЧЕМ SCB_InvalidateDCache_by_Addr ПЕРЕД КОНТРОЛЬНЫМ ЧТЕНИЕМ. Cortex-M7 имеет
 * DCache (write-back, write-allocate): если строка уже была в кэше, контрольное
 * чтение вернуло бы устаревшие данные, а не то, что реально записано во Flash.
 * В текущей сборке system_stm32h7xx.c кэши не включает, поэтому обращение к DCISW
 * делается только при реально включённом DCache (проверка SCB->CCR DC) и служит
 * страховкой на случай включения SCB_EnableDCache вместе с MPU на Шаге 2.5.
 */
#include "cal_store.h"

#include "iwdg.h"

#include "stm32h7xx_hal.h"

#include <string.h>

_Static_assert(sizeof(cal_record_t) == CAL_RECORD_SIZE, "cal_record_t must be 64 bytes");
_Static_assert(offsetof(cal_record_t, crc32) == 44U, "crc32 must sit at offset 44");
_Static_assert(offsetof(cal_record_t, v_cal_uv) == 12U, "v_cal_uv must sit in the aligned insertion at offset 12");
_Static_assert(CAL_FLASH_MAX_RECORDS == 2048U, "sector must hold 2048 records");

/* Символы ld/stm32h743vit6_msadc.ld. Абсолютные линкер-символы объявлены массивами
   слов: адрес берётся приведением, размеры областей проверяются в cal_store_init().
   CAL_CAL_END - CAL_CAL_ADDR + 1U — размер в байтах (это байтовые адреса, а не
   разность указателей на uint32_t). */
extern uint32_t _sbackup_sram[];
extern uint32_t _ebackup_sram[];
extern uint32_t __cal_flash_base[];
extern uint32_t __cal_flash_end[];

#define CAL_BKP_ADDR ((uint32_t)_sbackup_sram)
#define CAL_BKP_END  ((uint32_t)_ebackup_sram)
#define CAL_CAL_ADDR ((uint32_t)__cal_flash_base)
#define CAL_CAL_END  ((uint32_t)__cal_flash_end)

#define CAL_RECORD_WORDS (CAL_RECORD_SIZE / 4U) /* 16 слов на запись */
#define CAL_FLASHWORD_BYTES (FLASH_NB_32BITWORD_IN_FLASHWORD * 4U) /* 32 */
#define CAL_FLASHWORD_WORDS FLASH_NB_32BITWORD_IN_FLASHWORD /* 8 слов по 32 бита */

/* Зеркало калибровки. Секция .backup_sram (NOLOAD): startup и приложение её не
   обнуляют, содержимое переживает сброс и питание от VBAT. Обращение к нему —
   пословно через CAL_BKP_ADDR; сам объект резервирует слот в секции, а ссылка на
   него в bkp_mirror_addr() удерживает секцию от --gc-sections (в .ld нет KEEP для
   .backup_sram). Атрибут used убирает 'defined but not used'. */
static cal_record_t s_bkp __attribute__((section(".backup_sram"), aligned(64), used));

/* Состояние модуля — в DTCM (.dtcm_bss), вне Backup SRAM и вне Flash. */
static cal_store_stats_t s_stats __attribute__((section(".dtcm_bss")));
static cal_record_t s_last __attribute__((section(".dtcm_bss")));
static uint8_t s_have_record __attribute__((section(".dtcm_bss")));
static uint8_t s_valid __attribute__((section(".dtcm_bss")));
/* Действующее образцовое напряжение (мкВ), которым штампуется каждая новая запись. */
static uint32_t s_v_cal_uv __attribute__((section(".dtcm_bss")));

/* Колбэк поэтапной диагностики (BUG-3) — назначается главным циклом, вызывается только
   из главного цикла. NULL = трек выключен (например, до cal_store_set_trace()). */
static void (*s_trace)(uint32_t stage, uint32_t sr2, uint32_t ms) __attribute__((section(".dtcm_bss")));

void cal_store_set_trace(void (*fn)(uint32_t stage, uint32_t sr2, uint32_t ms))
{
    s_trace = fn;
}

static void cal_trace(uint32_t stage)
{
    if (s_trace != NULL) {
        s_trace(stage, FLASH->SR2, HAL_GetTick());
    }
}

/*
 * CRC-32 IEEE 802.3: отражённый, полином 0xEDB88320, init 0xFFFFFFFF,
 * финальное инвертирование, побитово, без таблицы.
 * Проверочное значение стандартизованного CRC-32 (реализация проверена вне сборки
 * эквивалентным алгоритмом; тестовый файл в проекте не создаётся):
 *   cal_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926
 */
uint32_t cal_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t i;
    uint32_t bit;

    for (i = 0U; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (bit = 0U; bit < 8U; bit++) {
            if ((crc & 1U) != 0U) {
                crc = (crc >> 1) ^ 0xEDB88320U;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

static uint32_t record_crc(const cal_record_t *rec)
{
    return cal_crc32((const uint8_t *)rec, (uint32_t)offsetof(cal_record_t, crc32));
}

static uint8_t record_valid(const cal_record_t *rec)
{
    return (uint8_t)((rec->magic == CAL_MAGIC) &&
                     (rec->version == CAL_VERSION) &&
                     (rec->crc32 == record_crc(rec)));
}

static uint8_t record_blank(const cal_record_t *rec)
{
    return (uint8_t)((rec->magic == 0xFFFFFFFFU) &&
                     (rec->version == 0xFFFFFFFFU) &&
                     (rec->crc32 == 0xFFFFFFFFU));
}

static uint8_t flags_apply(uint32_t flags)
{
    return (uint8_t)(((flags & CAL_FLAG_CAL_VALID) != 0U) &&
                     ((flags & CAL_FLAG_CLEARED) == 0U));
}

static void build_record(cal_record_t *rec, uint32_t seq, double b, double k,
                         double sigma_z, uint32_t flags)
{
    memset(rec, 0, sizeof(*rec)); /* v_cal_uv ниже, reserved[4] — гарантированно 0 */
    rec->magic = CAL_MAGIC;
    rec->version = CAL_VERSION;
    rec->seq = seq;
    rec->v_cal_uv = s_v_cal_uv;
    rec->b = b;
    rec->k = k;
    rec->sigma_z = sigma_z;
    rec->flags = flags;
    rec->crc32 = record_crc(rec);
}

/* Образцовое напряжение из записи. Записи Шага 2.4 держали здесь 0 (резерв),
   стёртое поле читается как 0xFFFFFFFF -> в обоих случаях возвращается номинал. */
uint32_t cal_record_v_cal_uv(const cal_record_t *rec)
{
    if ((rec == NULL) || (rec->v_cal_uv == 0UL) || (rec->v_cal_uv == 0xFFFFFFFFUL) ||
        (rec->v_cal_uv > CAL_V_CAL_UV_MAX)) {
        return CAL_V_CAL_UV_DEFAULT;
    }
    return rec->v_cal_uv;
}

uint32_t cal_store_v_cal_uv(void)
{
    return s_v_cal_uv;
}

uint8_t cal_store_set_v_cal_uv(uint32_t v_cal_uv)
{
    if ((v_cal_uv == 0UL) || (v_cal_uv > CAL_V_CAL_UV_MAX)) {
        return 1U;
    }
    s_v_cal_uv = v_cal_uv;
    return 0U;
}

/* Пословное чтение 64 байт по абсолютному адресу (BKPSRAM или Flash). Чтение через
   __IO uint32_t * — компилятор не схлопывает и не переставляет доступы. Копирование
   в запись — memcpy, чтобы не обращаться к struct через uint32_t. */
static void read_record(uint32_t addr, cal_record_t *out)
{
    const __IO uint32_t *src = (const __IO uint32_t *)addr;
    uint32_t words[CAL_RECORD_WORDS];
    uint32_t i;

    for (i = 0U; i < CAL_RECORD_WORDS; i++) {
        words[i] = src[i];
    }
    memcpy(out, words, CAL_RECORD_SIZE);
}

/*
 * Одиночное отражение записи в зеркало Backup SRAM. seq НЕ меняется: зеркало —
 * копия уже созданной записи и не двигает монотонный номер журнала.
 * 0 = зеркало совпало с контрольным чтением, 1 = несовпадение (bkp_errors).
 */
static uint8_t write_bkpram(const cal_record_t *rec)
{
    __IO uint32_t *dst = (__IO uint32_t *)CAL_BKP_ADDR;
    const __IO uint32_t *src = (const __IO uint32_t *)CAL_BKP_ADDR;
    uint32_t words[CAL_RECORD_WORDS];
    uint32_t back[CAL_RECORD_WORDS];
    uint32_t i;

    memcpy(words, rec, CAL_RECORD_SIZE);
    for (i = 0U; i < CAL_RECORD_WORDS; i++) {
        dst[i] = words[i];
    }
    for (i = 0U; i < CAL_RECORD_WORDS; i++) {
        back[i] = src[i];
    }
    if (memcmp(back, rec, CAL_RECORD_SIZE) != 0) {
        s_stats.bkp_errors++;
        return 1U;
    }
    s_stats.bkp_writes++;
    return 0U;
}

/*
 * Адрес объекта зеркала, полученный через volatile-копию. Две цели:
 * 1) ссылка на s_bkp не даёт --gc-sections выбросить секцию .backup_sram (в .ld нет
 *    KEEP для неё; без ссылки _sbackup_sram и _ebackup_sram указывали бы на пустую
 *    область, и проверка размера ниже это обнаружила бы, но модуль не работал бы);
 * 2) GCC считает &s_bkp и _sbackup_sram адресами разных объектов и сворачивает прямое
 *    сравнение в константу, поэтому адрес возвращается через volatile-локал и
 *    сравнивается уже в cal_store_init(). К памяти Backup SRAM здесь не обращаемся.
 */
static uint32_t bkp_mirror_addr(void)
{
    volatile uint32_t addr = (uint32_t)&s_bkp;

    return addr;
}

/* Предел ожидания свободы Bank2 (стирание/программирование) и шаг подкормки IWDG.
   CAL_FLASH_TIMEOUT_MS заведомо больше типичного стирания сектора 128K (единицы
   секунд) и в 4 раза меньше HAL-ного FLASH_TIMEOUT_VALUE = 50000 мс; главное — что
   IWDG кормится внутри цикла, поэтому сторож не успевает сработать (1.09..3.01 с). */
#define CAL_FLASH_TIMEOUT_MS  12000U
#define CAL_IWDG_REFRESH_MS   100U

/* Выдержка перед контрольным чтением Bank2 после программирования (BUG-3 Шага 2.5e).
   В живых логах зависание трижды случилось ровно на первом обращении к банку после
   записи (msadc_live3.log: 11:57:48.637 -> 11:57:50.498 RST=IWDG; msadc_live4.log:
   12:13:16.813 -> 12:13:18.849 и 12:22:00.504 stg=4 -> 12:22:02.137), при том что
   SR2 уже был 0 (BSY2/QW2/WBNE2 сняты) и оба flash-слова в журнале оказались целыми.
   В msadc_live5.log (12:27:19) между окончанием записи слова (stg=4) и чтением (stg=13)
   появилось ~5 мс другой работы (печать этапов) — и весь путь stg=1..7 + "REF q=0
   N=320 ... ok=1" прошёл без сброса.    Вывод: внутреннее программирование страницы (ECC и высоковольтная часть)
   продолжается после снятия BSY/QW, и читать тот же банк нужно не сразу.
   Выдержка вынесена в явный цикл с подкормкой IWDG. */
#define CAL_READ_SETTLE_MS 10U

/* Ошибки в SR2 (раскладка SR1/SR2 одинакова, имена без суффикса банка). */
#define CAL_SR_ERRORS (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | \
                       FLASH_SR_INCERR | FLASH_SR_OPERR  | FLASH_SR_RDPERR  | \
                       FLASH_SR_RDSERR | FLASH_SR_SNECCERR | FLASH_SR_DBECCERR)
#define CAL_SR_BUSY   (FLASH_SR_BSY | FLASH_SR_QW)

/*
 * Ожидание свободы банка 2 (BSY2 = 0 и QW2 = 0) с подкормкой IWDG.
 * Bank1 в проекте не программируется и не стирается (код в Bank1, журнал в Bank2
 * Sector7), операции над банками по RM0433 независимы, поэтому ждём только Bank2.
 * 0 = банк свободен, 1 = превышен CAL_FLASH_TIMEOUT_MS. waited_ms (если не NULL)
 * получает длительность ожидания в мс.
 */
static uint8_t cal_bank2_wait_free(uint32_t *waited_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t last = t0;

    while ((FLASH->SR2 & CAL_SR_BUSY) != 0U) {
        uint32_t now = HAL_GetTick();

        if ((now - t0) > CAL_FLASH_TIMEOUT_MS) {
            if (waited_ms != NULL) {
                *waited_ms = now - t0;
            }
            return 1U;
        }
        if ((now - last) >= CAL_IWDG_REFRESH_MS) {
            last = now;
            iwdg_refresh();
        }
    }

    if (waited_ms != NULL) {
        *waited_ms = HAL_GetTick() - t0;
    }
    return 0U;
}

/*
 * Снятие остатков операции в Bank2: биты CR2 (PG/SER/BER/SNB/PSIZE/START) и флаги
 * SR2 записью в CCR2 — ровно то, что делает HAL после своей операции
 * (stm32h7xx_hal_flash_ex.c:272-283, stm32h7xx_hal_flash.c:1104-1152). Нужен
 * разблокированный CR2 (вызывать между HAL_FLASH_Unlock/HAL_FLASH_Lock).
 */
static void cal_bank2_clear_residual(void)
{
    CLEAR_BIT(FLASH->CR2, FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_BER |
                          FLASH_CR_SNB | FLASH_CR_PSIZE | FLASH_CR_START);
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_EOP_BANK2 | FLASH_FLAG_ALL_ERRORS_BANK2);
}

/*
 * Приведение Bank2 в исходное состояние перед первым чтением журнала: ожидание
 * свободы (с подкормкой IWDG) и снятие остатков после сброса посреди стирания.
 * 0 = банк свободен и очищен, 1 = unlock не прошёл или ожидание вышло за предел.
 */
static uint8_t cal_bank2_prepare(uint32_t *waited_ms)
{
    uint8_t err;

    if (waited_ms != NULL) {
        *waited_ms = 0U;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return 1U;
    }

    err = cal_bank2_wait_free(waited_ms);
    cal_bank2_clear_residual();
    (void)HAL_FLASH_Lock();

    return err;
}

/*
 * Стирание Sector7 банка 2 (0x081E0000..0x081FFFFF) без HAL_FLASHEx_Erase.
 * Последовательность по RM0433 3.3.4 (Sector erase): убедиться, что банк свободен;
 * погасить остатки; выставить SER + PSIZE + SNB; затем отдельной записью START;
 * ждать снятия BSY/QW с подкормкой IWDG; проверить флаги ошибок SR2; снять EOP и
 * SER|SNB. erase_ms получает длительность от START до освобождения банка.
 * 0 = сектор стёрт, 1 = ошибка (учтена в s_stats).
 */
static uint8_t cal_erase_sector7(uint32_t *erase_ms)
{
    uint32_t waited;
    uint32_t t0;
    uint32_t last;
    uint32_t sr;

    if (erase_ms != NULL) {
        *erase_ms = 0U;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) {
        s_stats.flash_errors++;
        return 1U;
    }

    if (cal_bank2_wait_free(&waited) != 0U) {
        s_stats.flash_errors++;
        s_stats.erase_timeouts++;
        (void)HAL_FLASH_Lock();
        return 1U;
    }
    cal_bank2_clear_residual();

    SET_BIT(FLASH->CR2, FLASH_CR_SER | FLASH_VOLTAGE_RANGE_3 |
                        (FLASH_SECTOR_7 << FLASH_CR_SNB_Pos));
    __DSB(); /* START — отдельной записью после SER/PSIZE/SNB */
    SET_BIT(FLASH->CR2, FLASH_CR_START);

    t0 = HAL_GetTick();
    last = t0;
    while ((FLASH->SR2 & CAL_SR_BUSY) != 0U) {
        uint32_t now = HAL_GetTick();

        if ((now - t0) > CAL_FLASH_TIMEOUT_MS) {
            if (erase_ms != NULL) {
                *erase_ms = now - t0;
            }
            s_stats.flash_errors++;
            s_stats.erase_timeouts++;
            s_stats.erase_pending = 1U; /* следующая запись — после повторной подготовки */
            (void)HAL_FLASH_Lock();
            return 1U;
        }
        if ((now - last) >= CAL_IWDG_REFRESH_MS) {
            last = now;
            iwdg_refresh();
        }
    }
    if (erase_ms != NULL) {
        *erase_ms = HAL_GetTick() - t0;
    }

    sr = FLASH->SR2;
    if ((sr & CAL_SR_ERRORS) != 0U) {
        s_stats.erase_error_flags = sr;
        s_stats.flash_errors++;
        cal_bank2_clear_residual();
        (void)HAL_FLASH_Lock();
        return 1U;
    }
    if ((sr & FLASH_SR_EOP) != 0U) {
        __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_EOP_BANK2);
    }

    CLEAR_BIT(FLASH->CR2, FLASH_CR_SER | FLASH_CR_SNB);
    (void)HAL_FLASH_Lock();
    iwdg_refresh(); /* стирание закончено: полный остаток таймаута на следующие шаги */

    return 0U;
}

/*
 * Программирование одного flash-слова банка 2 (32 байта = 8 слов по 32 бита) без
 * HAL_FLASH_Program (BUG-3 Шага 2.5e). В живом логе msadc_live3.log ручной REF-CHECK
 * (клавиша '4', N = 320, 4 окна) оборвался на 4-м окне: последний отсчёт 11:57:48.637,
 * баннер 11:57:50.498 RST=IWDG (разрыв 1.861 с), строка "REF q=0 ..." не напечатана,
 * но запись seq=71 в журнале осталась целой (после ребута CAL seq=71 nxt=11, bad=0) —
 * то есть сами два программирования отработали, а главный цикл завис в ожидании
 * окончания внутри HAL: HAL_FLASH_Program() перед записью и после неё вызывает
 * FLASH_WaitForLastOperation(FLASH_TIMEOUT_VALUE = 50000 мс, FLASH_BANK_2) с polling
 * по FLASH_FLAG_QW_BANK2 (stm32h7xx_hal_flash.c:185-300, 1076-1102) и ничем не кормит
 * IWDG. Порядок операции по RM0433 3.3.3 (Program): убедиться, что банк свободен; снять
 * остатки; выставить PG и PSIZE = x32 (для 256-битного flash-слова при VDD 3.3 В);
 * записать 8 слов 32 бита; ждать снятия BSY/QW с подкормкой IWDG; проверить SR2.
 * prog_ms получает суммарную длительность обоих ожиданий слова (до и после записи).
 * 0 = слово записано, 1 = ошибка или таймаут (учтено в s_stats, слот помечен
 * erase_pending, потому что он мог остаться полузаписанным).
 */
static uint8_t cal_program_flashword(uint32_t addr, const uint32_t *data, uint32_t *prog_ms)
{
    uint32_t pre_ms = 0U;
    uint32_t post_ms = 0U;
    uint32_t sr;
    uint32_t i;

    if (prog_ms != NULL) {
        *prog_ms = 0U;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) {
        s_stats.flash_errors++;
        return 1U;
    }

    if (cal_bank2_wait_free(&pre_ms) != 0U) {
        s_stats.flash_errors++;
        s_stats.program_timeouts++;
        (void)HAL_FLASH_Lock();
        if (prog_ms != NULL) {
            *prog_ms = pre_ms;
        }
        return 1U;
    }
    cal_bank2_clear_residual();

    /* PSIZE = x32 выставляет сам модуль: HAL_FLASH_Program этого не делает */
    SET_BIT(FLASH->CR2, FLASH_CR_PG | FLASH_VOLTAGE_RANGE_3);
    __DSB();

    for (i = 0U; i < CAL_FLASHWORD_WORDS; i++) {
        *(__IO uint32_t *)(addr + (i * 4U)) = data[i];
    }
    __ISB();
    __DSB();

    if (cal_bank2_wait_free(&post_ms) != 0U) {
        s_stats.flash_errors++;
        s_stats.program_timeouts++;
        s_stats.erase_pending = 1U;
        CLEAR_BIT(FLASH->CR2, FLASH_CR_PG | FLASH_CR_PSIZE);
        (void)HAL_FLASH_Lock();
        if (prog_ms != NULL) {
            *prog_ms = pre_ms + post_ms;
        }
        return 1U;
    }

    sr = FLASH->SR2;
    if ((sr & CAL_SR_ERRORS) != 0U) {
        s_stats.program_error_flags = sr;
        s_stats.flash_errors++;
        s_stats.erase_pending = 1U;
        cal_bank2_clear_residual();
        CLEAR_BIT(FLASH->CR2, FLASH_CR_PG | FLASH_CR_PSIZE);
        (void)HAL_FLASH_Lock();
        if (prog_ms != NULL) {
            *prog_ms = pre_ms + post_ms;
        }
        return 1U;
    }
    if ((sr & FLASH_SR_EOP) != 0U) {
        __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_EOP_BANK2);
    }

    CLEAR_BIT(FLASH->CR2, FLASH_CR_PG | FLASH_CR_PSIZE);
    (void)HAL_FLASH_Lock();
    iwdg_refresh(); /* программирование закончено: полный остаток таймаута на дальше */

    if (prog_ms != NULL) {
        *prog_ms = pre_ms + post_ms;
    }

    return 0U;
}

/*
 * Ожидание свободы Bank2 и выдержка CAL_READ_SETTLE_MS (BUG-3). Применяется там, где
 * за регистраной операцией сразу следует обращение к массиву Flash того же банка:
 * контрольное чтение после программирования и программирование после стирания.
 * Сначала собственный polling SR2 с подкормкой IWDG (cal_bank2_wait_free), затем
 * выдержка, за которую завершается внутреннее программирование/стирание страницы.
 * 1 = ожидание свободы вышло за CAL_FLASH_TIMEOUT_MS.
 */
static uint8_t cal_bank2_settle(void)
{
    uint32_t waited = 0U;
    uint32_t t0;
    uint8_t err;

    err = cal_bank2_wait_free(&waited);
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < CAL_READ_SETTLE_MS) {
    }
    iwdg_refresh();

    return err;
}

/*
 * Включение Backup SRAM и зеркала регулятора, чтение зеркала, затем сканирование
 * журнала Flash. Возвращает cal_source_t.
 */
uint32_t cal_store_init(void)
{
    cal_record_t rec;
    cal_record_t best;
    cal_record_t mirror;
    uint8_t have_flash = 0U;
    uint8_t mirror_ok = 0U;
    uint8_t link_ok;
    uint32_t best_seq = 0U;
    uint32_t waited = 0U;
    uint32_t slot;

    HAL_PWR_EnableBkUpAccess();
    HAL_PWREx_EnableBkUpReg();
    __HAL_RCC_BKPRAM_CLK_ENABLE();

    memset(&s_stats, 0, sizeof(s_stats));
    memset(&s_last, 0, sizeof(s_last));
    memset(&best, 0, sizeof(best));
    s_have_record = 0U;
    s_valid = 0U;
    s_v_cal_uv = CAL_V_CAL_UV_DEFAULT;

    /* Анти-галлюцинация по адресам: линкер-символы обязаны совпасть с константами
       cal_store.h, область .backup_sram обязана покрывать запись и содержать зеркало,
       CAL_FLASH — весь сектор 128K. */
    link_ok = (uint8_t)((CAL_BKP_ADDR == CAL_BKP_BASE) &&
                        (CAL_CAL_ADDR == CAL_FLASH_BASE) &&
                        (((uint32_t)(_ebackup_sram - _sbackup_sram)) * 4U >= CAL_RECORD_SIZE) &&
                        (CAL_CAL_END - CAL_CAL_ADDR + 1U >= CAL_FLASH_SECTOR_SIZE) &&
                        (bkp_mirror_addr() == CAL_BKP_ADDR));
    if (link_ok == 0U) {
        s_stats.flash_errors++;
        s_stats.source = CAL_SRC_NONE;
        s_valid = 0U;
        s_have_record = 0U;
        return (uint32_t)CAL_SRC_NONE; /* ничего не читаем и не пишем */
    }

    /* Подготовка Bank2 до первого чтения журнала (BUG-1 Шага 2.5c): после сброса
       IWDG посреди стирания контроллер может остаться занятым, а CR2 — в режиме
       стирания; чтение занятого банка и HAL_FLASH_Program с SER=1 ушли бы в
       50-секундное ожидание HAL. В main.c cal_store_init() идёт ДО iwdg_init(),
       поэтому подкормка внутри ожидания здесь — no-op (s_started = 0) и работает
       только как страховка при перестановке порядка инициализаций. */
    if (cal_bank2_prepare(&waited) != 0U) {
        s_stats.flash_errors++;
        s_stats.erase_timeouts++;
    }
    s_stats.last_wait_ms = waited;

    /* d) зеркало Backup SRAM — приоритетный источник значения, но журнал Flash
       сканируется ВСЕГДА: next_slot и erase_pending нужны для следующей записи,
       иначе append угодил бы в уже занятый слот и испортил существующую запись. */
    read_record(CAL_BKP_ADDR, &mirror);
    mirror_ok = record_valid(&mirror);

    /* e) сканирование журнала: первый пустой слот + валидная запись с максимальным seq */
    s_stats.next_slot = CAL_FLASH_MAX_RECORDS;
    for (slot = 0U; slot < CAL_FLASH_MAX_RECORDS; slot++) {
        read_record(CAL_CAL_ADDR + slot * CAL_RECORD_SIZE, &rec);
        if (record_blank(&rec) != 0U) {
            if (s_stats.next_slot == CAL_FLASH_MAX_RECORDS) {
                s_stats.next_slot = slot; /* фиксируется один раз */
            }
            continue;
        }
        if (record_valid(&rec) != 0U) {
            if ((have_flash == 0U) || (rec.seq > best_seq)) {
                have_flash = 1U;
                best_seq = rec.seq;
                best = rec;
            }
        } else {
            s_stats.bad_records++;
            s_stats.erase_pending = 1U;
        }
    }

    if (mirror_ok != 0U) {
        /* d) значение берётся из зеркала Backup SRAM (оно уже в BKPSRAM, повторно не
           пишем); seq — максимум из зеркала и журнала, чтобы следующий seq был монотонен */
        s_last = mirror;
        s_v_cal_uv = cal_record_v_cal_uv(&mirror);
        s_last.v_cal_uv = s_v_cal_uv;
        s_have_record = 1U;
        s_valid = flags_apply(mirror.flags);
        s_stats.source = CAL_SRC_BKPRAM;
        s_stats.last_seq = ((have_flash != 0U) && (best_seq > mirror.seq)) ? best_seq : mirror.seq;
        return (uint32_t)s_stats.source;
    }

    if (have_flash != 0U) {
        /* f) найдена валидная flash-запись: восстанавливаем её и отражаем в зеркало */
        s_last = best;
        s_v_cal_uv = cal_record_v_cal_uv(&best);
        s_last.v_cal_uv = s_v_cal_uv;
        s_have_record = 1U;
        s_valid = flags_apply(best.flags);
        s_stats.last_seq = best.seq;
        s_stats.source = CAL_SRC_FLASH;
        (void)write_bkpram(&s_last);
    } else {
        /* g) годной записи нет: seq = максимальный seq валидной flash-записи (0) */
        s_stats.source = CAL_SRC_NONE;
        s_stats.last_seq = best_seq;
        s_valid = 0U;
        s_have_record = 0U;
    }

    return (uint32_t)s_stats.source;
}

cal_source_t cal_store_source(void)
{
    return s_stats.source;
}

uint8_t cal_store_load(cal_record_t *out)
{
    if (out == NULL) {
        return 0U;
    }
    if (s_have_record != 0U) {
        *out = s_last;
        return 1U;
    }
    memset(out, 0, sizeof(*out));
    return 0U;
}

uint8_t cal_store_is_valid(void)
{
    return s_valid;
}

/* Быстрое обновление зеркала Backup SRAM после Auto-Zero: seq = last_seq + 1 */
uint8_t cal_store_save_bkpram(double b, double k, double sigma_z, uint32_t flags)
{
    cal_record_t rec __attribute__((aligned(64)));
    uint32_t seq = s_stats.last_seq + 1U;

    build_record(&rec, seq, b, k, sigma_z, flags);
    if (write_bkpram(&rec) != 0U) {
        return 1U;
    }
    s_last = rec;
    s_have_record = 1U;
    s_valid = flags_apply(flags);
    s_stats.last_seq = seq;
    s_stats.source = CAL_SRC_BKPRAM;
    return 0U;
}

/* Append новой записи в журнал Flash + зеркало Backup SRAM (после REF-CHECK) */
uint8_t cal_store_save_flash(double b, double k, double sigma_z, uint32_t flags)
{
    cal_record_t rec __attribute__((aligned(64))); /* 64 = кратно flash-слову 32 */
    cal_record_t rb;
    uint32_t seq = s_stats.last_seq + 1U;
    uint32_t addr;
    uint32_t prog_ms;
    uint32_t word_ms;

    build_record(&rec, seq, b, k, sigma_z, flags);
    cal_trace(CAL_STG_SAVE_START);

    /* Стирание — только при полном или повреждённом секторе (см. шапку файла),
       своим циклом с подкормкой IWDG внутри ожидания (cal_erase_sector7). */
    if ((s_stats.erase_pending != 0U) || (s_stats.next_slot >= CAL_FLASH_MAX_RECORDS)) {
        uint32_t erase_ms = 0U;

        if (cal_erase_sector7(&erase_ms) != 0U) {
            s_stats.last_erase_ms = erase_ms;
            cal_trace(CAL_STG_ERASE_FAIL);
            return 1U;
        }
        s_stats.last_erase_ms = erase_ms;
        s_stats.flash_erases++;
        s_stats.next_slot = 0U;
        s_stats.erase_pending = 0U;
        cal_trace(CAL_STG_ERASE_DONE);
        /* после стирания тоже выдержка перед первым программированием того же банка */
        (void)cal_bank2_settle();
        /* bad_records не обнуляется: это накопительный счётчик состояния журнала */
    }

    /* Слот 64 байта -> адрес кратен 32 (CAL_FLASHWORD_BYTES), два flash-слова.
       Программирует собственный цикл cal_program_flashword() (BUG-3): подкормка IWDG
       внутри ожидания окончания, PSIZE = x32, предел CAL_FLASH_TIMEOUT_MS. */
    addr = CAL_CAL_ADDR + s_stats.next_slot * CAL_RECORD_SIZE;
    prog_ms = 0U;
    word_ms = 0U;

    if (cal_program_flashword(addr, (const uint32_t *)&rec, &word_ms) != 0U) {
        s_stats.last_prog_ms = word_ms;
        cal_trace(CAL_STG_WORD1_FAIL);
        return 1U;
    }
    prog_ms = word_ms;
    cal_trace(CAL_STG_WORD1_DONE);

    if (cal_program_flashword(addr + CAL_FLASHWORD_BYTES,
                              (const uint32_t *)((const uint8_t *)&rec + CAL_FLASHWORD_BYTES),
                              &word_ms) != 0U) {
        s_stats.last_prog_ms = prog_ms + word_ms;
        cal_trace(CAL_STG_WORD2_FAIL);
        return 1U;
    }
    s_stats.last_prog_ms = prog_ms + word_ms;
    cal_trace(CAL_STG_WORD2_DONE);

    /* Контрольное чтение: сначала выдержка после программирования (BUG-3), затем
       снятие строк DCache только если DCache реально включён (в текущей сборке
       system_stm32h7xx.c кэши не включает, обращение к DCISW при выключенном кэше
       не делается). */
    (void)cal_bank2_settle();
    cal_trace(CAL_STG_READ_BEGIN);
    if ((SCB->CCR & (uint32_t)SCB_CCR_DC_Msk) != 0U) {
        SCB_InvalidateDCache_by_Addr((void *)addr, (int32_t)CAL_RECORD_SIZE);
    }
    __DSB();
    cal_trace(CAL_STG_READ_GO);
    read_record(addr, &rb);
    cal_trace(CAL_STG_READ_BACK);
    if (memcmp(&rb, &rec, CAL_RECORD_SIZE) != 0) {
        s_stats.flash_errors++;
        s_stats.erase_pending = 1U; /* слот повреждён -> следующая запись после стирания */
        cal_trace(CAL_STG_READBACK_BAD);
        return 1U;
    }
    cal_trace(CAL_STG_READBACK_OK);

    s_stats.flash_writes++;
    s_stats.next_slot++;
    if (s_stats.next_slot >= CAL_FLASH_MAX_RECORDS) {
        s_stats.erase_pending = 1U;
    }
    s_last = rec;
    s_have_record = 1U;
    s_valid = flags_apply(flags);
    s_stats.last_seq = seq;
    s_stats.source = CAL_SRC_FLASH;

    /* Зеркало Backup SRAM той же записью; seq журнала не двигается. */
    (void)write_bkpram(&rec);
    cal_trace(CAL_STG_MIRROR_DONE);
    cal_trace(CAL_STG_SAVE_DONE);
    return 0U;
}

/* Новая запись с CAL_FLAG_CLEARED: сначала зеркало (без движения seq журнала),
   затем append в журнал; зеркало и журнал получают один и тот же seq. */
uint8_t cal_store_clear(void)
{
    cal_record_t rec __attribute__((aligned(64)));
    uint8_t r_bkp;
    uint8_t r_flash;
    uint32_t t0 = HAL_GetTick();

    build_record(&rec, s_stats.last_seq + 1U, 0.0, 0.0, 0.0, CAL_FLAG_CLEARED);
    r_bkp = write_bkpram(&rec);
    if (r_bkp == 0U) {
        s_last = rec;
        s_have_record = 1U;
        s_valid = flags_apply(rec.flags); /* CLEARED -> 0: калибровка не применяется */
    }
    r_flash = cal_store_save_flash(0.0, 0.0, 0.0, CAL_FLAG_CLEARED);
    s_stats.last_clear_ms = HAL_GetTick() - t0;

    return (uint8_t)((r_bkp == 0U) && (r_flash == 0U) ? 0U : 1U);
}

void cal_store_get_stats(cal_store_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_stats;
}
