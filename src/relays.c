/*
 * relays.c — Шаг 2.5b: управление тремя реле аналоговой платы (PLA140), FSM
 * break-before-make.
 *
 * Канон API — src/relays.h; матрица состояний по режимам — docs/08_ANALOG_BOARD_MAP.md 1:
 *
 *   режим        DA3 (PE9)  DA4 (PE7)  DA9 (PE8)
 *   Измерение    LOW        HIGH       HIGH
 *   Auto-Zero    HIGH       LOW        HIGH
 *   REF-CHECK    HIGH       HIGH       LOW
 *
 * BREAK-BEFORE-MAKE. Одновременно LOW обязано быть не более одного реле: переход
 * всегда начинается с размыкания всех трёх (BSRR <- все биты), далее пауза
 * RELAYS_BREAK_MS (15 мс), затем замыкается единственное целевое реле и пауза
 * RELAYS_SETTLE_MS (100 мс) до разрешения замера. Ни один переход не выполняется
 * за один вызов relays_run(): модуль не содержит задержек и ISR, поэтому FSM
 * не может ни замкнуть два реле одновременно, ни заблокировать главный цикл.
 *
 * Уровни пинов пишутся напрямую через BSRR (атомарная запись SET/RESET без
 * чтения-модификации ODR): единственный писатель этих пинов — главный цикл.
 * Состояние FSM — в DTCM (.dtcm_bss), обнуляется main.c до relays_init().
 */
#include "relays.h"

#include "stm32h7xx_hal.h"

#define RELAY_PORT      GPIOE
#define RELAY_DA3_PIN   GPIO_PIN_9 /* AD6: вход U_in -> 1—1′ */
#define RELAY_DA4_PIN   GPIO_PIN_7 /* AD7: 1—1′ на «мекку» */
#define RELAY_DA9_PIN   GPIO_PIN_8 /* AD8: U_ион через R17 на 1—1′ */
#define RELAY_ALL_PINS  (RELAY_DA3_PIN | RELAY_DA4_PIN | RELAY_DA9_PIN)

/* Все разомкнуто: все LINE -> HIGH (BSRR set). Замкнуто: BSRR reset (LOW). */
#define RELAYS_OPEN_ALL() (RELAY_PORT->BSRR = (uint32_t)RELAY_ALL_PINS)
#define RELAY_CLOSE(pin)  (RELAY_PORT->BSRR = (uint32_t)(pin) << 16U)

typedef enum {
    RELAY_PHASE_IDLE = 0,   /* состояние устойчиво, замер разрешён */
    RELAY_PHASE_BREAK = 1,  /* все разомкнуто, идёт пауза RELAYS_BREAK_MS */
    RELAY_PHASE_SETTLE = 2  /* целевое реле замкнуто, идёт пауза RELAYS_SETTLE_MS */
} relay_phase_t;

typedef struct {
    relays_mode_t requested;
    relays_mode_t active;
    relay_phase_t phase;
    uint32_t t0;
    uint32_t transitions;
    uint32_t lock_violations;
    uint32_t errors;
    uint8_t inited;
} relay_state_t;

static relay_state_t s_r __attribute__((section(".dtcm_bss")));

/* Проверка блокировки по фактическим уровням пинов (IDR): LOW должно быть не более
   одного реле. Нарушение размыкает всё и поднимает счётчики — тихого КЗ входов нет. */
static uint8_t relays_low_count(void)
{
    uint32_t idr = RELAY_PORT->IDR;
    uint8_t n = 0U;

    if ((idr & RELAY_DA3_PIN) == 0UL) {
        n++;
    }
    if ((idr & RELAY_DA4_PIN) == 0UL) {
        n++;
    }
    if ((idr & RELAY_DA9_PIN) == 0UL) {
        n++;
    }
    return n;
}

static void relays_audit(void)
{
    if (relays_low_count() > 1U) {
        s_r.lock_violations++;
        s_r.errors++;
        RELAYS_OPEN_ALL();
        s_r.active = RELAYS_OFF;
        s_r.phase = RELAY_PHASE_BREAK;
        s_r.t0 = HAL_GetTick();
    }
}

static uint32_t relay_pin(relays_mode_t mode)
{
    switch (mode) {
    case RELAYS_MEASURE:
        return (uint32_t)RELAY_DA3_PIN;
    case RELAYS_ZERO:
        return (uint32_t)RELAY_DA4_PIN;
    case RELAYS_REF:
        return (uint32_t)RELAY_DA9_PIN;
    case RELAYS_OFF:
        return 0UL;
    default:
        return 0xFFFFFFFFUL;
    }
}

uint8_t relays_init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* Уровни выставляются ДО перевода пинов в Output: PE9 (DA3) = LOW — вход
       подключён сразу; PE7 (DA4) и PE8 (DA9) = HIGH — реле разомкнуты. */
    RELAY_PORT->BSRR = (uint32_t)(RELAY_DA4_PIN | RELAY_DA9_PIN);
    RELAY_PORT->BSRR = (uint32_t)RELAY_DA3_PIN << 16U;

    init.Pin = RELAY_ALL_PINS;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(RELAY_PORT, &init);

    s_r.requested = RELAYS_MEASURE;
    s_r.active = RELAYS_MEASURE;
    s_r.phase = RELAY_PHASE_IDLE;
    s_r.t0 = 0UL;
    s_r.inited = 1U;

    if ((RELAY_PORT->IDR & RELAY_ALL_PINS) != (RELAY_DA4_PIN | RELAY_DA9_PIN)) {
        s_r.errors++; /* ODR/IDR разошлись: пин не удерживает требуемый уровень */
        return 1U;
    }
    return 0U;
}

uint8_t relays_request(relays_mode_t mode)
{
    uint32_t pin;

    if (s_r.inited == 0U) {
        s_r.errors++;
        return 1U;
    }
    pin = relay_pin(mode);
    if (pin == 0xFFFFFFFFUL) {
        s_r.errors++;
        return 1U;
    }
    s_r.requested = mode;
    return 0U;
}

void relays_run(void)
{
    uint32_t pin;
    uint32_t now;

    if (s_r.inited == 0U) {
        s_r.errors++;
        return;
    }

    now = HAL_GetTick();

    switch (s_r.phase) {
    case RELAY_PHASE_IDLE:
        if (s_r.requested != s_r.active) {
            /* BREAK: размыкаем всё, целевое ещё не замкнуто */
            RELAYS_OPEN_ALL();
            s_r.active = RELAYS_OFF;
            s_r.phase = RELAY_PHASE_BREAK;
            s_r.t0 = now;
            s_r.transitions++;
        }
        break;

    case RELAY_PHASE_BREAK:
        if ((now - s_r.t0) >= RELAYS_BREAK_MS) {
            pin = relay_pin(s_r.requested);
            if (pin == 0xFFFFFFFFUL) {
                s_r.errors++;
                s_r.requested = RELAYS_MEASURE;
                break;
            }
            if (pin != 0UL) {
                RELAY_CLOSE((uint32_t)pin);
            }
            s_r.active = s_r.requested;
            s_r.phase = (pin == 0UL) ? RELAY_PHASE_IDLE : RELAY_PHASE_SETTLE;
            s_r.t0 = now;
        }
        break;

    case RELAY_PHASE_SETTLE:
        if ((now - s_r.t0) >= RELAYS_SETTLE_MS) {
            s_r.phase = RELAY_PHASE_IDLE;
        }
        break;

    default:
        s_r.errors++;
        s_r.phase = RELAY_PHASE_IDLE;
        break;
    }

    relays_audit();
}

relays_mode_t relays_requested(void)
{
    return s_r.requested;
}

relays_mode_t relays_active(void)
{
    return s_r.active;
}

uint8_t relays_switching(void)
{
    return (uint8_t)(s_r.phase != RELAY_PHASE_IDLE);
}

uint8_t relays_ready(void)
{
    return (uint8_t)((s_r.inited != 0U) &&
                     (s_r.phase == RELAY_PHASE_IDLE) &&
                     (s_r.active == s_r.requested));
}

uint32_t relays_switch_ms(void)
{
    if (s_r.phase == RELAY_PHASE_IDLE) {
        return 0UL;
    }
    return HAL_GetTick() - s_r.t0;
}

uint8_t relays_levels(void)
{
    uint32_t idr = RELAY_PORT->IDR;
    uint8_t bits = 0U;

    if ((idr & RELAY_DA3_PIN) == 0UL) {
        bits |= 0x01U;
    }
    if ((idr & RELAY_DA4_PIN) == 0UL) {
        bits |= 0x02U;
    }
    if ((idr & RELAY_DA9_PIN) == 0UL) {
        bits |= 0x04U;
    }
    return bits;
}

uint32_t relays_transitions(void)
{
    return s_r.transitions;
}

uint32_t relays_lock_violations(void)
{
    return s_r.lock_violations;
}

uint32_t relays_errors(void)
{
    return s_r.errors;
}
