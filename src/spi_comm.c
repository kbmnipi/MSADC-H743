/*
 * spi_comm.c — Шаг 2.3: побайтовый конвейерный обмен SPI1 с ПЛИС (владелец — ISR).
 *
 * Последовательность сверена с framework-stm32cubeh7 1.13.0 и RM0433 (SPI, разделы
 * transfer/disable procedure):
 *   CFG1/CFG2 пишутся при SPE = 0 (stm32h7xx_hal_spi.c:363, stm32h7xx_ll_spi.c:330-332);
 *   CR2.TSIZE -> SPE=1 -> TXDR (TxFIFO допустимо заполнить до CSTART) -> CR1.CSTART
 *   (stm32h7xx_hal_spi.c:1411/1413/1952/1969);
 *   снятие кадра по RM0433 "Procedure for disabling the SPI" (master, TSIZE>0):
 *   1) EOT=1 (при TSIZE>0 TXC копирует EOT), 2) прочитать RxFIFO (RXDR, byte access),
 *   3) SPE=0; EOT снимается только записью IFCR.EOTC (stm32h7xx_hal_spi.c:2996-2998,
 *   3941-3945). RM0433 прямо рекомендует отключать/включать SPI перед каждой следующей
 *   транзакцией, поэтому каждый байт = отдельный цикл SPE 0->1 (1-байтовый кадр).
 */
#include "spi_comm.h"

#include "stm32h7xx_hal.h"

#define SPI_COMM_CSN_PORT GPIOA
#define SPI_COMM_CSN_PIN  GPIO_PIN_4
#define SPI_COMM_RDY_PORT GPIOA
#define SPI_COMM_RDY_PIN  GPIO_PIN_1
#define SPI_COMM_EXTI_LINE GPIO_PIN_1

/* CSN переключается записью в BSRR (тот же приём, что HAL_GPIO_WritePin,
   stm32h7xx_hal_gpio.c:432/436) — минимум циклов в ISR-пути. */
#define SPI_COMM_CSN_HIGH() (SPI_COMM_CSN_PORT->BSRR = (uint32_t)SPI_COMM_CSN_PIN)
#define SPI_COMM_CSN_LOW()  (SPI_COMM_CSN_PORT->BSRR = (uint32_t)SPI_COMM_CSN_PIN << 16U)

/* Ядро SPI1 = PLL1Q = 120 МГц (main.c: RCC_SPI123CLKSOURCE_PLL).
   SCK = 120 МГц / делитель: SPI_BAUDRATEPRESCALER_16 -> 7.5 МГц (штат, ядро ПЛИС 100 МГц);
   SPI_BAUDRATEPRESCALER_32  -> 3.75 МГц (заглушка ПЛИС 50 МГц). Потолок ПЛИС ~12 МГц. */
#define SPI_COMM_SCK_PRESCALER SPI_BAUDRATEPRESCALER_16

#define SPI_COMM_PRIO_RDY 0U
#define SPI_COMM_PRIO_SPI 1U

#define SEQ_IDLE   0U
#define SEQ_DATA   1U
#define SEQ_STATUS 2U
#define SEQ_DIAG   3U

#define REQ_STATUS 0x01U
#define REQ_DIAG   0x02U

#define DATA_FRAMES 5U
#define ARB_FRAMES  2U

static SPI_HandleTypeDef s_hspi;

static const uint8_t s_tx_data[DATA_FRAMES] = {
    SPI_COMM_ADDR_DATA_LO, SPI_COMM_ADDR_DATA_MID, SPI_COMM_ADDR_DATA_HI,
    SPI_COMM_ADDR_DATA_HI, SPI_COMM_CTRL_CLR_PENDING
};
static const uint8_t s_tx_status[ARB_FRAMES] = { SPI_COMM_ADDR_STATUS, SPI_COMM_FRAME_PRIME };
static const uint8_t s_tx_diag[ARB_FRAMES] = { SPI_COMM_ADDR_DIAG, SPI_COMM_FRAME_PRIME };

static volatile int32_t s_ring[SPI_COMM_RING_SIZE] __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_ring_wr __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_accepted __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_rejected __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_spi_errors __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_late_rdy __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_status_reads __attribute__((section(".dtcm_bss")));
static volatile uint32_t s_diag_reads __attribute__((section(".dtcm_bss")));
static volatile int32_t s_last __attribute__((section(".dtcm_bss")));
static volatile uint8_t s_status_byte __attribute__((section(".dtcm_bss")));
static volatile uint8_t s_diag_byte __attribute__((section(".dtcm_bss")));
static volatile uint8_t s_lo __attribute__((section(".dtcm_bss")));
static volatile uint8_t s_mid __attribute__((section(".dtcm_bss")));
static volatile uint8_t s_frame __attribute__((section(".dtcm_bss")));
static uint8_t s_seq __attribute__((section(".dtcm_bss")));
static uint8_t s_rdy_pending __attribute__((section(".dtcm_bss")));
static uint8_t s_request __attribute__((section(".dtcm_bss")));

static uint8_t spi_comm_claim(uint8_t next_seq)
{
    uint8_t expected = SEQ_IDLE;

    return __atomic_compare_exchange_n(&s_seq, &expected, next_seq, 0,
                                       __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? 1U : 0U;
}

/* 1 = кадр запущен, 0 = TxFIFO не принял данные (ошибка уже учтена) */
static uint8_t spi_comm_arm_frame(uint8_t tx)
{
    uint32_t guard = 16UL;

    SPI_COMM_CSN_LOW();
    MODIFY_REG(SPI1->CR2, SPI_CR2_TSIZE_Msk, 1UL);
    SET_BIT(SPI1->CR1, SPI_CR1_SPE);
    while ((SPI1->SR & SPI_SR_TXP) == 0UL) {
        if (--guard == 0UL) {
            s_spi_errors++;
            SPI_COMM_CSN_HIGH();
            CLEAR_BIT(SPI1->CR1, SPI_CR1_SPE);
            return 0U;
        }
    }
    *((__IO uint8_t *)&SPI1->TXDR) = tx;
    SPI1->IER = SPI_IT_EOT | SPI_IT_OVR | SPI_IT_MODF | SPI_IT_FRE | SPI_IT_UDR;
    SET_BIT(SPI1->CR1, SPI_CR1_CSTART);
    return 1U;
}

static void spi_comm_release_bus(void)
{
    SPI1->IER = 0UL;
    SPI1->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_SUSPC | SPI_IFCR_OVRC |
                 SPI_IFCR_MODFC | SPI_IFCR_TIFREC | SPI_IFCR_UDRC;
    CLEAR_BIT(SPI1->CR1, SPI_CR1_SPE);
    SPI_COMM_CSN_HIGH();
}

static void spi_comm_end_sequence(void)
{
    s_frame = 0U;
    __atomic_store_n(&s_seq, SEQ_IDLE, __ATOMIC_RELEASE);
    spi_comm_release_bus();
}

static void spi_comm_start_data(void)
{
    __atomic_store_n(&s_rdy_pending, 0U, __ATOMIC_RELAXED);
    s_frame = 0U;
    if (spi_comm_arm_frame(s_tx_data[0]) == 0U) {
        spi_comm_end_sequence();
    }
}

static void spi_comm_push_sample(uint8_t hi, uint8_t mid, uint8_t lo)
{
    uint32_t raw = ((uint32_t)hi << 16) | ((uint32_t)mid << 8) | (uint32_t)lo;
    int32_t c;

    if (raw & 0x00800000UL) {
        raw |= 0xFF000000UL;
    }
    c = (int32_t)raw;

    if (c > (int32_t)SPI_COMM_SAMPLE_LIMIT || c < -(int32_t)SPI_COMM_SAMPLE_LIMIT) {
        s_rejected++;
        return;
    }
    s_ring[s_ring_wr & (SPI_COMM_RING_SIZE - 1U)] = c;
    s_ring_wr++;
    s_accepted++;
    s_last = c;
}

static void spi_comm_arbitrate(void);

void EXTI1_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(SPI_COMM_EXTI_LINE) == 0UL) {
        s_spi_errors++;
        return;
    }
    __HAL_GPIO_EXTI_CLEAR_IT(SPI_COMM_EXTI_LINE);

    __atomic_store_n(&s_rdy_pending, 1U, __ATOMIC_RELAXED);
    if (spi_comm_claim(SEQ_DATA) != 0U) {
        spi_comm_start_data();
        return;
    }
    if (__atomic_load_n(&s_seq, __ATOMIC_ACQUIRE) != SEQ_DATA) {
        s_late_rdy++;
    }
}

static void spi_comm_arbitrate(void)
{
    uint8_t req;

    if (__atomic_load_n(&s_rdy_pending, __ATOMIC_ACQUIRE) != 0U) {
        if (spi_comm_claim(SEQ_DATA) != 0U) {
            spi_comm_start_data();
            return;
        }
    }
    req = __atomic_load_n(&s_request, __ATOMIC_ACQUIRE);
    if ((req & REQ_STATUS) != 0U) {
        if (spi_comm_claim(SEQ_STATUS) != 0U) {
            __atomic_fetch_and(&s_request, (uint8_t)(~REQ_STATUS), __ATOMIC_RELAXED);
            s_frame = 0U;
            if (spi_comm_arm_frame(s_tx_status[0]) == 0U) {
                spi_comm_end_sequence();
            }
            return;
        }
    }
    if ((req & REQ_DIAG) != 0U) {
        if (spi_comm_claim(SEQ_DIAG) != 0U) {
            __atomic_fetch_and(&s_request, (uint8_t)(~REQ_DIAG), __ATOMIC_RELAXED);
            s_frame = 0U;
            if (spi_comm_arm_frame(s_tx_diag[0]) == 0U) {
                spi_comm_end_sequence();
            }
        }
    }
}

void SPI1_IRQHandler(void)
{
    uint32_t trig = SPI1->SR & SPI1->IER;
    uint8_t rx;
    uint8_t seq;
    uint8_t frame;
    const uint8_t *tx_table;
    uint8_t frames;

    if ((trig & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_TIFRE | SPI_SR_UDR | SPI_SR_SUSP)) != 0UL) {
        s_spi_errors++;
        spi_comm_end_sequence();
        spi_comm_arbitrate();
        return;
    }
    if ((trig & SPI_SR_EOT) == 0UL) {
        /* вход без активного события (RM0433: при TSIZE>0 TXC копирует EOT) — аномалия */
        s_spi_errors++;
        return;
    }

    rx = *((__IO uint8_t *)&SPI1->RXDR);
    SPI1->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_SUSPC;
    CLEAR_BIT(SPI1->CR1, SPI_CR1_SPE);
    SPI_COMM_CSN_HIGH();

    seq = s_seq;
    frame = s_frame;
    if (seq == SEQ_DATA) {
        if (frame == 1U) {
            s_lo = rx;
        } else if (frame == 2U) {
            s_mid = rx;
        } else if (frame == 3U) {
            spi_comm_push_sample(rx, s_mid, s_lo);
        }
        tx_table = s_tx_data;
        frames = DATA_FRAMES;
    } else if (seq == SEQ_STATUS || seq == SEQ_DIAG) {
        if (frame == 1U) {
            if (seq == SEQ_STATUS) {
                s_status_byte = rx;
                s_status_reads++;
            } else {
                s_diag_byte = rx;
                s_diag_reads++;
            }
        }
        tx_table = (seq == SEQ_STATUS) ? s_tx_status : s_tx_diag;
        frames = ARB_FRAMES;
    } else {
        s_spi_errors++;
        spi_comm_end_sequence();
        return;
    }

    frame++;
    if (frame < frames) {
        s_frame = frame;
        if (spi_comm_arm_frame(tx_table[frame]) == 0U) {
            spi_comm_end_sequence();
            spi_comm_arbitrate();
        }
    } else {
        spi_comm_end_sequence();
        spi_comm_arbitrate();
    }
}

void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
    GPIO_InitTypeDef init = {0};

    if (hspi->Instance != SPI1) {
        return;
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    init.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    init.Mode = GPIO_MODE_AF_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &init);

    HAL_NVIC_SetPriority(SPI1_IRQn, SPI_COMM_PRIO_SPI, 0U);
    HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

uint32_t spi_comm_init(void)
{
    GPIO_InitTypeDef init = {0};
    uint32_t status = 0UL;

    __HAL_RCC_GPIOA_CLK_ENABLE();

    HAL_GPIO_WritePin(SPI_COMM_CSN_PORT, SPI_COMM_CSN_PIN, GPIO_PIN_SET);
    init.Pin = SPI_COMM_CSN_PIN;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SPI_COMM_CSN_PORT, &init);

    s_hspi.Instance = SPI1;
    s_hspi.Init.Mode = SPI_MODE_MASTER;
    s_hspi.Init.Direction = SPI_DIRECTION_2LINES;
    s_hspi.Init.DataSize = SPI_DATASIZE_8BIT;
    s_hspi.Init.CLKPolarity = SPI_POLARITY_LOW;
    s_hspi.Init.CLKPhase = SPI_PHASE_1EDGE;
    s_hspi.Init.NSS = SPI_NSS_SOFT;
    s_hspi.Init.BaudRatePrescaler = SPI_COMM_SCK_PRESCALER;
    s_hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    s_hspi.Init.TIMode = SPI_TIMODE_DISABLE;
    s_hspi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    s_hspi.Init.CRCPolynomial = 7UL;
    s_hspi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    s_hspi.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
    s_hspi.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    s_hspi.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
    s_hspi.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    s_hspi.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    s_hspi.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    s_hspi.Init.IOSwap = SPI_IO_SWAP_DISABLE;
    if (HAL_SPI_Init(&s_hspi) != HAL_OK) {
        return (uint32_t)s_hspi.ErrorCode;
    }

    init.Pin = SPI_COMM_RDY_PIN;
    init.Mode = GPIO_MODE_IT_RISING;
    init.Pull = GPIO_PULLDOWN;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SPI_COMM_RDY_PORT, &init);

    s_seq = SEQ_IDLE;
    s_rdy_pending = 0U;
    s_request = 0U;
    spi_comm_release_bus();

    HAL_NVIC_ClearPendingIRQ(EXTI1_IRQn);
    HAL_NVIC_SetPriority(EXTI1_IRQn, SPI_COMM_PRIO_RDY, 0U);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);

    return status;
}

void spi_comm_request(spi_comm_request_t request)
{
    uint8_t bit = (request == SPI_COMM_REQ_DIAG) ? REQ_DIAG : REQ_STATUS;

    (void)__atomic_fetch_or(&s_request, bit, __ATOMIC_ACQ_REL);
}

void spi_comm_get_stats(spi_comm_stats_t *out)
{
    if (out == NULL) {
        s_spi_errors++;
        return;
    }
    out->accepted = s_accepted;
    out->rejected = s_rejected;
    out->spi_errors = s_spi_errors;
    out->late_rdy = s_late_rdy;
    out->status_reads = s_status_reads;
    out->diag_reads = s_diag_reads;
    out->last_sample = s_last;
    out->status_byte = s_status_byte;
    out->diag_byte = s_diag_byte;
}

uint32_t spi_comm_ring_head(void)
{
    return s_ring_wr;
}

int32_t spi_comm_ring_at(uint32_t index)
{
    return s_ring[index & (SPI_COMM_RING_SIZE - 1U)];
}
