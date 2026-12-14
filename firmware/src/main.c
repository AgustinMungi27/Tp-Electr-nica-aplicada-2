#include "stm32f1xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "usb_cdc.h"
#include <stdint.h>
#include <stddef.h>

/* ================================================================
 * TACOMETRO OPTICO TCRT5000 + STM32F103C8T6 BLUE PILL + FreeRTOS
 * Version corregida v3 (EXTI0 + TIM2 1 MHz + modo PA0 configurable)
 * ================================================================
 * Entrada de pulsos : PA0 / EXTI0 <- OUT_DIGITAL del circuito .asc
 *                     Base de tiempo hardware TIM2 a 1 MHz (1 us)
 *                     Modo PA0 seleccionable: PULL-DOWN / FLOTANTE / PULL-UP
 * USB Device CDC     : micro-USB de Blue Pill (PA11 D-, PA12 D+)
 * USART/UART         : NO SE UTILIZA
 * Rango objetivo     : 100 ... 30000 rpm (referencia VA8030)
 * Actualizacion med. : 50 ms (20 Hz)
 * Actualizacion UI   : 200 ms (5 Hz), sin auto-apagado
 * ================================================================ */

#define MEAS_PERIOD_MS            50UL
#define UI_PERIOD_MS              200UL
#define NO_PULSE_TIMEOUT_US       2000000UL   /* 2.0 s -> mide hasta 30 rpm */

#define RPM_MIN_X10               1000UL      /* 100.0 rpm */
#define RPM_MAX_X10               300000UL    /* 30000.0 rpm */
#define CAL_Q16_ONE               65536UL

/* Ultima pagina de una STM32F103C8 de 64 KiB (pagina de 1 KiB). */
#define SETTINGS_PAGE_ADDR        0x0800FC00UL
#define SETTINGS_MAGIC            0x54414333UL /* 'TAC3' */

typedef enum {
    UNIT_RPM = 0,
    UNIT_RPS = 1
} unit_t;

typedef enum {
    VIEW_LIVE = 0,
    VIEW_HOLD,
    VIEW_MAX,
    VIEW_MIN
} view_t;

typedef enum {
    PA0_PULLDOWN = 0,
    PA0_FLOATING = 1,
    PA0_PULLUP   = 2
} pa0_mode_t;

typedef struct {
    uint32_t raw_rpm_x10;
    uint32_t corrected_rpm_x10;
    uint32_t max_rpm_x10;
    uint32_t min_rpm_x10;
    uint32_t hold_rpm_x10;
    uint32_t cal_q16;
    uint32_t last_period_us;
    uint32_t raw_edges;
    uint32_t rejected_edges;
    uint32_t total_pulses;
    uint16_t pulses_per_rev;
    unit_t unit;
    view_t view;
    pa0_mode_t pa0_mode;
} tach_state_t;

typedef struct {
    uint32_t magic;
    uint32_t cal_q16;
    uint32_t pulses_per_rev;
    uint32_t unit;
    uint32_t pa0_mode;
    uint32_t checksum;
} settings_flash_t;

/* Estado compartido entre EXTI0_IRQHandler, TIM2_IRQHandler y vMeasurementTask.
 * EXTI0_IRQn y TIM2_IRQn tienen prioridad 6 (>= 5): no se preemten entre si
 * y quedan enmascaradas durante taskENTER_CRITICAL(). */
typedef struct {
    volatile uint32_t overflows;
    volatile uint32_t last_capture_us;
    volatile uint32_t last_period_us;
    volatile uint32_t period_sum_us;
    volatile uint32_t pulse_count;
    volatile uint32_t raw_edges;
    volatile uint32_t rejected_edges;
    volatile uint32_t total_pulses;
    volatile uint32_t min_period_us;
    volatile uint32_t recent[3];
    volatile uint8_t  recent_idx;
    volatile uint8_t  recent_fill;
    volatile uint8_t  has_capture;
    volatile uint8_t  valid_streak;
} capture_ctx_t;

static QueueHandle_t xRxQueue = NULL;
static SemaphoreHandle_t xStateMutex = NULL;

static capture_ctx_t g_cap = {
    .overflows = 0U,
    .last_capture_us = 0U,
    .last_period_us = 0U,
    .period_sum_us = 0U,
    .pulse_count = 0U,
    .raw_edges = 0U,
    .rejected_edges = 0U,
    .total_pulses = 0U,
    .min_period_us = 500U,
    .recent = {0U, 0U, 0U},
    .recent_idx = 0U,
    .recent_fill = 0U,
    .has_capture = 0U,
    .valid_streak = 0U
};

static tach_state_t g_state = {
    .raw_rpm_x10 = 0U,
    .corrected_rpm_x10 = 0U,
    .max_rpm_x10 = 0U,
    .min_rpm_x10 = 0U,
    .hold_rpm_x10 = 0U,
    .cal_q16 = CAL_Q16_ONE,
    .last_period_us = 0U,
    .raw_edges = 0U,
    .rejected_edges = 0U,
    .total_pulses = 0U,
    .pulses_per_rev = 1U,
    .unit = UNIT_RPM,
    .view = VIEW_LIVE,
    .pa0_mode = PA0_PULLDOWN
};

/* Buffer de linea para enviar mensajes USB CDC completos en un solo paquete. */
static char g_tx_buf[192];
static size_t g_tx_len = 0U;

/* --------------------------- Prototipos --------------------------- */
static void clock_init_72mhz(void);
static void tim2_timebase_init(void);
static void pa0_apply_mode_unlocked(pa0_mode_t mode);
static void pa0_set_mode(pa0_mode_t mode);
static void pulse_input_init(void);
static void pulse_capture_update_ppr(uint16_t ppr);
static void pulse_capture_reset(void);
static uint32_t tim2_now_us_locked(void);
static uint32_t pa0_read_millivolts(pa0_mode_t restore_mode);
static uint32_t median3_u32(uint32_t a, uint32_t b, uint32_t c);
static const char *pa0_mode_name(pa0_mode_t mode);

static void io_flush(void);
static void io_write_char(char c);
static void io_write_string(const char *s);
static void io_write_u32(uint32_t value);
static void io_write_fixed1(uint32_t value_x10);
static void io_write_factor_q16(uint32_t q16);
static void io_print_speed(uint32_t rpm_x10, unit_t unit);
static void io_print_measurement(const char *label, uint32_t rpm_x10, unit_t unit);
static void print_menu(void);
static void print_status(void);

static void vMeasurementTask(void *pvParameters);
static void vMenuTask(void *pvParameters);

static uint32_t apply_calibration(uint32_t raw_rpm_x10, uint32_t cal_q16);
static uint32_t period_us_to_rpm_x10(uint32_t period_us, uint16_t ppr);
static uint32_t parse_decimal_x10(const char *s, uint8_t *ok);
static uint32_t parse_u32(const char *s, uint8_t *ok);
static void reset_statistics(void);

static uint32_t settings_checksum(const settings_flash_t *s);
static void settings_load(void);
static void settings_save(void);
static void flash_wait_ready(void);
static void flash_unlock(void);
static void flash_lock(void);
static void flash_erase_page(uint32_t address);
static void flash_program_halfword(uint32_t address, uint16_t value);

/* --------------------------- Clock 72 MHz ------------------------- */
static void clock_init_72mhz(void)
{
    /* Si SystemInit() ya dejo SYSCLK en PLL (HSE x9 = 72 MHz),
     * no reescribir PLLSRC/PLLMULL con el PLL encendido. */
    if (((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL) &&
        ((RCC->CR & RCC_CR_HSERDY) != 0U) &&
        ((RCC->CR & RCC_CR_PLLRDY) != 0U)) {
        SystemCoreClockUpdate();
        return;
    }

    uint32_t timeout = 1000000UL;

    RCC->CR |= RCC_CR_HSEON;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        timeout--;
    }

    if (timeout == 0U) {
        for (;;) {
        }
    }

    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;

    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
    }
    RCC->CR &= ~RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {
    }

    RCC->CFGR &= ~(RCC_CFGR_HPRE |
                   RCC_CFGR_PPRE1 |
                   RCC_CFGR_PPRE2 |
                   RCC_CFGR_PLLSRC |
                   RCC_CFGR_PLLXTPRE |
                   RCC_CFGR_PLLMULL);

    RCC->CFGR |= RCC_CFGR_HPRE_DIV1 |
                 RCC_CFGR_PPRE1_DIV2 |
                 RCC_CFGR_PPRE2_DIV1 |
                 RCC_CFGR_PLLSRC |
                 RCC_CFGR_PLLMULL9;

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }

    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }

    SystemCoreClockUpdate();
}

/* ------------------- Base de tiempo TIM2 (1 MHz / 1 us) ----------- */
static void tim2_timebase_init(void)
{
    uint32_t psc;

    RCC->APB1ENR  |=  RCC_APB1ENR_TIM2EN;
    RCC->APB1RSTR |=  RCC_APB1RSTR_TIM2RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM2RST;

    /* TIM2CLK = 72 MHz (APB1 prescaler /2 => timer x2). PSC=71 => 1 tick = 1 us. */
    psc = (SystemCoreClock / 1000000UL);
    if (psc > 0U) {
        psc--;
    }

    TIM2->CR1  = 0U;
    TIM2->PSC  = (uint16_t)psc;
    TIM2->ARR  = 0xFFFFU;
    TIM2->CNT  = 0U;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = 0U;
    TIM2->DIER = TIM_DIER_UIE;

    NVIC_SetPriority(TIM2_IRQn, 6U);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 = TIM_CR1_CEN;
}

static uint32_t tim2_now_us_locked(void)
{
    uint32_t hi = g_cap.overflows;
    uint16_t cnt = (uint16_t)TIM2->CNT;

    if (((TIM2->SR & TIM_SR_UIF) != 0U) && (cnt < 0x8000U)) {
        hi++;
    }

    return (hi << 16) | (uint32_t)cnt;
}

void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & TIM_SR_UIF) != 0U) {
        TIM2->SR = (uint16_t)~TIM_SR_UIF;
        g_cap.overflows++;
    }
}

/* ------------------- Entrada PA0 / EXTI0 + diagnostico ADC -------- */
static const char *pa0_mode_name(pa0_mode_t mode)
{
    switch (mode) {
        case PA0_FLOATING: return "FLOTANTE";
        case PA0_PULLUP:   return "PULL-UP";
        case PA0_PULLDOWN:
        default:           return "PULL-DOWN";
    }
}

static void pa0_apply_mode_unlocked(pa0_mode_t mode)
{
    GPIOA->CRL &= ~(0xFU << 0);
    if (mode == PA0_PULLDOWN) {
        GPIOA->CRL |= (0x8U << 0); /* CNF0=10, MODE0=00 */
        GPIOA->BRR  = (1U << 0);   /* ODR0=0 -> pull-down */
    } else if (mode == PA0_PULLUP) {
        GPIOA->CRL |= (0x8U << 0); /* CNF0=10, MODE0=00 */
        GPIOA->BSRR = (1U << 0);   /* ODR0=1 -> pull-up */
    } else {
        GPIOA->CRL |= (0x4U << 0); /* CNF0=01, MODE0=00 -> flotante */
    }
}

static void pa0_set_mode(pa0_mode_t mode)
{
    taskENTER_CRITICAL();
    EXTI->IMR &= ~EXTI_IMR_MR0;
    pa0_apply_mode_unlocked(mode);
    EXTI->PR = EXTI_PR_PR0;
    EXTI->IMR |= EXTI_IMR_MR0;
    taskEXIT_CRITICAL();
}

static void pulse_capture_update_ppr(uint16_t ppr)
{
    uint32_t min_p;

    if (ppr == 0U) {
        ppr = 1U;
    }

    /* Permite medir hasta ~120000 rpm (sobrado para detectar OL > 30000 rpm)
     * rechazando rebotes de alta frecuencia (< 500 us a 1 pulso/vuelta). */
    min_p = 500UL / (uint32_t)ppr;
    if (min_p < 100UL) {
        min_p = 100UL;
    }

    g_cap.min_period_us = min_p;
}

static void pulse_capture_reset(void)
{
    taskENTER_CRITICAL();
    g_cap.last_period_us = 0U;
    g_cap.period_sum_us = 0U;
    g_cap.pulse_count = 0U;
    g_cap.recent[0] = 0U;
    g_cap.recent[1] = 0U;
    g_cap.recent[2] = 0U;
    g_cap.recent_idx = 0U;
    g_cap.recent_fill = 0U;
    g_cap.has_capture = 0U;
    g_cap.valid_streak = 0U;
    taskEXIT_CRITICAL();
}

static void pulse_input_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;

    pa0_apply_mode_unlocked(g_state.pa0_mode);
    pulse_capture_update_ppr(g_state.pulses_per_rev);

    /* EXTI0 conectado a PA0. */
    AFIO->EXTICR[0] &= ~AFIO_EXTICR1_EXTI0;

    EXTI->EMR  &= ~EXTI_EMR_MR0;
    EXTI->RTSR |=  EXTI_RTSR_TR0;   /* flanco ascendente */
    EXTI->FTSR &= ~EXTI_FTSR_TR0;
    EXTI->PR    =  EXTI_PR_PR0;
    EXTI->IMR  |=  EXTI_IMR_MR0;

    NVIC_SetPriority(EXTI0_IRQn, 6U);
    NVIC_ClearPendingIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_PR_PR0) != 0U) {
        uint32_t now_us;

        EXTI->PR = EXTI_PR_PR0;
        now_us = tim2_now_us_locked();
        g_cap.raw_edges++;

        if (g_cap.has_capture == 0U) {
            g_cap.last_capture_us = now_us;
            g_cap.has_capture = 1U;
            g_cap.valid_streak = 0U;
        } else {
            uint32_t dt = now_us - g_cap.last_capture_us;

            if (dt < g_cap.min_period_us) {
                /* Rebote / glitch rapido: descartar SIN mover last_capture_us. */
                g_cap.rejected_edges++;
            } else if (dt > NO_PULSE_TIMEOUT_US) {
                /* Demasiado tiempo desde el pulso previo: nueva referencia. */
                g_cap.last_capture_us = now_us;
                g_cap.valid_streak = 0U;
                g_cap.recent_fill = 0U;
            } else {
                g_cap.last_capture_us = now_us;
                g_cap.last_period_us = dt;
                g_cap.period_sum_us += dt;
                g_cap.pulse_count++;
                g_cap.total_pulses++;

                if (g_cap.valid_streak < 255U) {
                    g_cap.valid_streak++;
                }

                g_cap.recent[g_cap.recent_idx] = dt;
                g_cap.recent_idx = (uint8_t)((g_cap.recent_idx + 1U) % 3U);
                if (g_cap.recent_fill < 3U) {
                    g_cap.recent_fill++;
                }
            }
        }
    }
}

/* Lee el voltaje aproximado en PA0 (mV) usando ADC1_IN0 solo bajo demanda (comando S). */
static uint32_t pa0_read_millivolts(pa0_mode_t restore_mode)
{
    volatile uint32_t d;
    uint32_t raw = 0U;
    uint32_t timeout = 50000UL;

    /* ADCCLK = 72 MHz / 6 = 12 MHz. */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;

    taskENTER_CRITICAL();
    EXTI->IMR &= ~EXTI_IMR_MR0;
    GPIOA->CRL &= ~(0xFU << 0); /* PA0 = entrada analogica (CNF0=00, MODE0=00) */

    ADC1->CR1 = 0U;
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL;
    ADC1->SMPR2 = (0x5U << 0); /* 55.5 ciclos en canal 0 */
    ADC1->SQR1 = 0U;
    ADC1->SQR3 = 0U;           /* Canal 0 = PA0 */

    for (d = 0U; d < 400U; d++) {
        __NOP();
    }

    ADC1->SR = 0U;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (timeout > 0U)) {
        timeout--;
    }
    if (timeout > 0U) {
        raw = (uint32_t)(ADC1->DR & 0x0FFFU);
    }

    ADC1->CR2 = 0U;
    pa0_apply_mode_unlocked(restore_mode);
    for (d = 0U; d < 100U; d++) {
        __NOP();
    }
    EXTI->PR = EXTI_PR_PR0;
    EXTI->IMR |= EXTI_IMR_MR0;
    taskEXIT_CRITICAL();

    return (raw * 3300UL + 2047UL) / 4095UL;
}

/* ----------------------- USB CDC con buffer de linea -------------- */
static void io_flush(void)
{
    if (g_tx_len > 0U) {
        (void)usb_cdc_write(g_tx_buf, g_tx_len);
        g_tx_len = 0U;
    }
}

static void io_write_char(char c)
{
    if (g_tx_len >= sizeof(g_tx_buf)) {
        io_flush();
    }
    g_tx_buf[g_tx_len++] = c;
    if (c == '\n') {
        io_flush();
    }
}

static void io_write_string(const char *s)
{
    while (*s != '\0') {
        io_write_char(*s++);
    }
}

static void io_write_u32(uint32_t value)
{
    char buffer[10];
    uint32_t i = 0U;

    if (value == 0U) {
        io_write_char('0');
        return;
    }

    while ((value > 0U) && (i < sizeof(buffer))) {
        buffer[i++] = (char)('0' + (value % 10U));
        value /= 10U;
    }

    while (i > 0U) {
        io_write_char(buffer[--i]);
    }
}

static void io_write_fixed1(uint32_t value_x10)
{
    io_write_u32(value_x10 / 10U);
    io_write_char('.');
    io_write_char((char)('0' + (value_x10 % 10U)));
}

static void io_write_factor_q16(uint32_t q16)
{
    uint32_t integer = q16 >> 16;
    uint32_t frac = (uint32_t)((((uint64_t)(q16 & 0xFFFFU)) * 10000ULL + 32768ULL) >> 16);

    if (frac >= 10000U) {
        integer++;
        frac = 0U;
    }

    io_write_u32(integer);
    io_write_char('.');
    io_write_char((char)('0' + ((frac / 1000U) % 10U)));
    io_write_char((char)('0' + ((frac / 100U) % 10U)));
    io_write_char((char)('0' + ((frac / 10U) % 10U)));
    io_write_char((char)('0' + (frac % 10U)));
}

static void io_print_speed(uint32_t rpm_x10, unit_t unit)
{
    if (unit == UNIT_RPM) {
        if (rpm_x10 >= 10000U) {
            io_write_u32((rpm_x10 + 5U) / 10U);
        } else {
            io_write_fixed1(rpm_x10);
        }
        io_write_string(" rpm");
    } else {
        uint32_t rps_x10 = (rpm_x10 + 30U) / 60U;

        if (rps_x10 >= 1000U) {
            io_write_u32((rps_x10 + 5U) / 10U);
        } else {
            io_write_fixed1(rps_x10);
        }
        io_write_string(" rps");
    }
}

static void io_print_measurement(const char *label, uint32_t rpm_x10, unit_t unit)
{
    io_write_string(label);

    if (rpm_x10 == 0U) {
        io_write_string("0.0");
        io_write_string((unit == UNIT_RPM) ? " rpm" : " rps");
    } else if (rpm_x10 > RPM_MAX_X10) {
        io_write_string("OL (fuera de rango)");
    } else {
        io_print_speed(rpm_x10, unit);
        if (rpm_x10 < RPM_MIN_X10) {
            io_write_string("  [<100 rpm: fuera de rango nominal]");
        }
    }

    io_write_string("\r\n");
}

/* --------------------------- Estado/Calculo ----------------------- */
static uint32_t median3_u32(uint32_t a, uint32_t b, uint32_t c)
{
    if (a > b) { uint32_t t = a; a = b; b = t; }
    if (b > c) { uint32_t t = b; b = c; c = t; }
    if (a > b) { uint32_t t = a; a = b; b = t; }
    return b;
}

static uint32_t apply_calibration(uint32_t raw_rpm_x10, uint32_t cal_q16)
{
    return (uint32_t)((((uint64_t)raw_rpm_x10 * (uint64_t)cal_q16) + 32768ULL) >> 16);
}

static uint32_t period_us_to_rpm_x10(uint32_t period_us, uint16_t ppr)
{
    uint64_t denom;

    if ((period_us == 0U) || (ppr == 0U)) {
        return 0U;
    }

    /* RPM x10 = 60 * 10 * 1,000,000 us / (period_us * ppr). */
    denom = (uint64_t)period_us * (uint64_t)ppr;
    return (uint32_t)((600000000ULL + (denom / 2ULL)) / denom);
}

static void reset_statistics(void)
{
    if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
        g_state.max_rpm_x10 = 0U;
        g_state.min_rpm_x10 = 0U;
        g_state.hold_rpm_x10 = g_state.corrected_rpm_x10;
        xSemaphoreGive(xStateMutex);
    }
}

static void vMeasurementTask(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t filtered_period_us = 0U;

    (void)pvParameters;

    for (;;) {
        uint32_t pulse_count;
        uint32_t period_sum_us;
        uint32_t last_period_us;
        uint32_t last_capture_us;
        uint32_t raw_edges;
        uint32_t rejected_edges;
        uint32_t total_pulses;
        uint32_t now_us;
        uint32_t r0, r1, r2;
        uint8_t  recent_fill;
        uint8_t  has_capture;
        uint8_t  valid_streak;

        uint16_t ppr = 1U;
        uint32_t cal_q16 = CAL_Q16_ONE;
        uint32_t raw_rpm_x10 = 0U;
        uint32_t corrected = 0U;
        uint32_t reported_period_us = 0U;
        uint8_t  update_stats = 0U;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MEAS_PERIOD_MS));

        if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
            ppr = g_state.pulses_per_rev;
            cal_q16 = g_state.cal_q16;
            xSemaphoreGive(xStateMutex);
        }
        if (ppr == 0U) {
            ppr = 1U;
        }

        taskENTER_CRITICAL();
        pulse_count     = g_cap.pulse_count;
        period_sum_us   = g_cap.period_sum_us;
        last_period_us  = g_cap.last_period_us;
        last_capture_us = g_cap.last_capture_us;
        raw_edges       = g_cap.raw_edges;
        rejected_edges  = g_cap.rejected_edges;
        total_pulses    = g_cap.total_pulses;
        r0              = g_cap.recent[0];
        r1              = g_cap.recent[1];
        r2              = g_cap.recent[2];
        recent_fill     = g_cap.recent_fill;
        has_capture     = g_cap.has_capture;
        valid_streak    = g_cap.valid_streak;
        now_us          = tim2_now_us_locked();

        g_cap.pulse_count = 0U;
        g_cap.period_sum_us = 0U;
        taskEXIT_CRITICAL();

        if ((pulse_count > 0U) && (valid_streak >= 1U)) {
            uint32_t measured_us;

            if (pulse_count >= 2U) {
                measured_us = (period_sum_us + (pulse_count / 2U)) / pulse_count;
            } else if (recent_fill >= 3U) {
                uint32_t med = median3_u32(r0, r1, r2);
                uint32_t diff = (last_period_us > filtered_period_us)
                                    ? (last_period_us - filtered_period_us)
                                    : (filtered_period_us - last_period_us);
                if ((filtered_period_us > 0U) && (diff > (filtered_period_us / 6U))) {
                    measured_us = last_period_us;
                } else {
                    measured_us = med;
                }
            } else {
                measured_us = last_period_us;
            }

            if (filtered_period_us == 0U) {
                filtered_period_us = measured_us;
            } else {
                uint32_t diff = (measured_us > filtered_period_us)
                                    ? (measured_us - filtered_period_us)
                                    : (filtered_period_us - measured_us);
                if (diff > (filtered_period_us / 7U)) {
                    filtered_period_us = measured_us;
                } else {
                    filtered_period_us = (filtered_period_us + measured_us) / 2U;
                }
            }

            reported_period_us = filtered_period_us;
            raw_rpm_x10 = period_us_to_rpm_x10(filtered_period_us, ppr);
            corrected = apply_calibration(raw_rpm_x10, cal_q16);
            update_stats = 1U;
        } else {
            uint32_t elapsed_us = (has_capture != 0U) ? (now_us - last_capture_us) : NO_PULSE_TIMEOUT_US;

            if ((has_capture == 0U) || (elapsed_us >= NO_PULSE_TIMEOUT_US) || (valid_streak == 0U)) {
                filtered_period_us = 0U;
                reported_period_us = 0U;
                raw_rpm_x10 = 0U;
                corrected = 0U;

                if ((has_capture != 0U) && (elapsed_us >= NO_PULSE_TIMEOUT_US)) {
                    taskENTER_CRITICAL();
                    if ((tim2_now_us_locked() - g_cap.last_capture_us) >= NO_PULSE_TIMEOUT_US) {
                        g_cap.has_capture = 0U;
                        g_cap.valid_streak = 0U;
                        g_cap.recent_fill = 0U;
                    }
                    taskEXIT_CRITICAL();
                }
            } else if ((filtered_period_us > 0U) &&
                       (elapsed_us > (filtered_period_us * 2UL)) &&
                       (elapsed_us > 150000UL)) {
                reported_period_us = elapsed_us;
                raw_rpm_x10 = period_us_to_rpm_x10(elapsed_us, ppr);
                corrected = apply_calibration(raw_rpm_x10, cal_q16);
            } else {
                reported_period_us = filtered_period_us;
                raw_rpm_x10 = period_us_to_rpm_x10(filtered_period_us, ppr);
                corrected = apply_calibration(raw_rpm_x10, cal_q16);
            }
        }

        if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
            g_state.raw_rpm_x10 = raw_rpm_x10;
            g_state.corrected_rpm_x10 = corrected;
            g_state.last_period_us = reported_period_us;
            g_state.raw_edges = raw_edges;
            g_state.rejected_edges = rejected_edges;
            g_state.total_pulses = total_pulses;

            if ((update_stats != 0U) &&
                (corrected >= RPM_MIN_X10) &&
                (corrected <= RPM_MAX_X10)) {
                if ((g_state.max_rpm_x10 == 0U) || (corrected > g_state.max_rpm_x10)) {
                    g_state.max_rpm_x10 = corrected;
                }
                if ((g_state.min_rpm_x10 == 0U) || (corrected < g_state.min_rpm_x10)) {
                    g_state.min_rpm_x10 = corrected;
                }
            }

            xSemaphoreGive(xStateMutex);
        }
    }
}

/* ------------------------------- Menu ----------------------------- */
static void print_menu(void)
{
    io_write_string("\r\n========================================\r\n");
    io_write_string(" TACOMETRO TCRT5000 - FreeRTOS / USB v3\r\n");
    io_write_string("========================================\r\n");
    io_write_string("1 - Medicion continua (LIVE)\r\n");
    io_write_string("2 - HOLD (congelar valor actual)\r\n");
    io_write_string("3 - MAX\r\n");
    io_write_string("4 - MIN\r\n");
    io_write_string("5 - Cambiar unidad RPM / RPS\r\n");
    io_write_string("6 - Configurar marcas/alabes por vuelta\r\n");
    io_write_string("7 - CALIBRAR con tacometro patron\r\n");
    io_write_string("8 - Reiniciar MAX / MIN\r\n");
    io_write_string("9 - Restablecer calibracion x1.0000\r\n");
    io_write_string("P - Cambiar modo PA0 (PULL-DOWN/FLOTANTE/PULL-UP)\r\n");
    io_write_string("S - Estado/diagnostico completo de PA0\r\n");
    io_write_string("M - Mostrar este menu\r\n");
    io_write_string("----------------------------------------\r\n");
    io_write_string("Ingrese opcion: ");
    io_flush();
}

static void print_status(void)
{
    tach_state_t s;
    uint32_t pa0_level;
    uint32_t pa0_mv;
    uint32_t tim2_ms;

    if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
        s = g_state;
        xSemaphoreGive(xStateMutex);
    } else {
        return;
    }

    pa0_level = ((GPIOA->IDR & (1U << 0)) != 0U) ? 1U : 0U;
    pa0_mv = pa0_read_millivolts(s.pa0_mode);

    taskENTER_CRITICAL();
    tim2_ms = tim2_now_us_locked() / 1000UL;
    taskEXIT_CRITICAL();

    io_write_string("\r\n--- ESTADO / DIAGNOSTICO PA0 ---\r\n");
    io_print_measurement("RPM cruda STM32 : ", s.raw_rpm_x10, UNIT_RPM);
    io_print_measurement("RPM corregida   : ", s.corrected_rpm_x10, UNIT_RPM);
    io_write_string("Factor CAL       : x");
    io_write_factor_q16(s.cal_q16);
    io_write_string("\r\nPulsos/vuelta    : ");
    io_write_u32(s.pulses_per_rev);
    io_write_string("\r\nUnidad           : ");
    io_write_string((s.unit == UNIT_RPM) ? "RPM\r\n" : "RPS\r\n");
    io_write_string("PA0 modo         : ");
    io_write_string(pa0_mode_name(s.pa0_mode));
    io_write_string("\r\nPA0 nivel digital: ");
    io_write_u32(pa0_level);
    io_write_string("\r\nPA0 voltaje aprox: ");
    io_write_u32(pa0_mv);
    io_write_string(" mV\r\nTIM2 activo      : ");
    io_write_u32(tim2_ms);
    io_write_string(" ms\r\nFlancos crudos   : ");
    io_write_u32(s.raw_edges);
    io_write_string("\r\nFlancos rech.    : ");
    io_write_u32(s.rejected_edges);
    io_write_string("\r\nPulsos validos   : ");
    io_write_u32(s.total_pulses);
    io_write_string("\r\nUltimo periodo   : ");
    io_write_u32(s.last_period_us);
    io_write_string(" us\r\n");
    io_flush();
}

static uint32_t parse_u32(const char *s, uint8_t *ok)
{
    uint32_t value = 0U;
    uint8_t have_digit = 0U;

    while ((*s == ' ') || (*s == '\t')) {
        s++;
    }

    while ((*s >= '0') && (*s <= '9')) {
        have_digit = 1U;
        if (value > 429496729U) {
            *ok = 0U;
            return 0U;
        }
        value = value * 10U + (uint32_t)(*s - '0');
        s++;
    }

    while ((*s == ' ') || (*s == '\t')) {
        s++;
    }

    *ok = (uint8_t)((have_digit != 0U) && (*s == '\0'));
    return value;
}

static uint32_t parse_decimal_x10(const char *s, uint8_t *ok)
{
    uint32_t integer = 0U;
    uint32_t decimal = 0U;
    uint8_t have_digit = 0U;

    while ((*s == ' ') || (*s == '\t')) {
        s++;
    }

    while ((*s >= '0') && (*s <= '9')) {
        have_digit = 1U;
        if (integer > 42949672U) {
            *ok = 0U;
            return 0U;
        }
        integer = integer * 10U + (uint32_t)(*s - '0');
        s++;
    }

    if ((*s == '.') || (*s == ',')) {
        s++;
        if ((*s >= '0') && (*s <= '9')) {
            decimal = (uint32_t)(*s - '0');
            s++;
        }
        while ((*s >= '0') && (*s <= '9')) {
            s++;
        }
    }

    while ((*s == ' ') || (*s == '\t')) {
        s++;
    }

    *ok = (uint8_t)((have_digit != 0U) && (*s == '\0'));
    return integer * 10U + decimal;
}

static void show_current_view(void)
{
    tach_state_t s;
    uint32_t value;
    const char *label;

    if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
        s = g_state;
        xSemaphoreGive(xStateMutex);
    } else {
        return;
    }

    switch (s.view) {
        case VIEW_HOLD:
            value = s.hold_rpm_x10;
            label = "HOLD: ";
            break;
        case VIEW_MAX:
            value = s.max_rpm_x10;
            label = "MAX : ";
            break;
        case VIEW_MIN:
            value = s.min_rpm_x10;
            label = "MIN : ";
            break;
        case VIEW_LIVE:
        default:
            value = s.corrected_rpm_x10;
            label = "LIVE: ";
            break;
    }

    io_print_measurement(label, value, s.unit);
}

static void vMenuTask(void *pvParameters)
{
    char line[32];
    uint32_t line_len = 0U;
    uint8_t prompt_mode = 0U; /* 0=menu, 1=PPR, 2=calibracion */
    TickType_t last_ui = xTaskGetTickCount();
    uint8_t was_configured = 0U;

    (void)pvParameters;

    for (;;) {
        uint8_t configured = usb_cdc_is_configured();

        if ((configured != 0U) && (was_configured == 0U)) {
            vTaskDelay(pdMS_TO_TICKS(100));
            io_write_string("\r\nUSB CDC conectado por el micro-USB de la Blue Pill.\r\n");
            io_write_string("Entrada: OUT_DIGITAL -> PA0 (EXTI0 + TIM2 1 MHz).\r\n");
            print_menu();
            last_ui = xTaskGetTickCount();
        }
        was_configured = configured;

        if (configured == 0U) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        char c;

        if (xQueueReceive(xRxQueue, &c, pdMS_TO_TICKS(20)) == pdTRUE) {
            if ((c == '\r') || (c == '\n')) {
                if (line_len == 0U) {
                    continue;
                }

                line[line_len] = '\0';
                io_write_string("\r\n");

                if (prompt_mode == 1U) {
                    uint8_t ok;
                    uint32_t ppr = parse_u32(line, &ok);

                    if ((ok != 0U) && (ppr >= 1U) && (ppr <= 255U)) {
                        if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                            g_state.pulses_per_rev = (uint16_t)ppr;
                            g_state.max_rpm_x10 = 0U;
                            g_state.min_rpm_x10 = 0U;
                            xSemaphoreGive(xStateMutex);
                        }
                        pulse_capture_update_ppr((uint16_t)ppr);
                        pulse_capture_reset();
                        settings_save();
                        io_write_string("Pulsos/marcas por vuelta guardados: ");
                        io_write_u32(ppr);
                        io_write_string("\r\n");
                    } else {
                        io_write_string("Valor invalido. Use 1..255.\r\n");
                    }

                    prompt_mode = 0U;
                    print_menu();
                } else if (prompt_mode == 2U) {
                    uint8_t ok;
                    uint32_t reference_x10 = parse_decimal_x10(line, &ok);
                    uint32_t raw_x10 = 0U;

                    if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                        raw_x10 = g_state.raw_rpm_x10;
                        xSemaphoreGive(xStateMutex);
                    }

                    if ((ok != 0U) && (reference_x10 > 0U) && (raw_x10 > 0U)) {
                        uint64_t factor64 = ((uint64_t)reference_x10 << 16) / raw_x10;

                        if ((factor64 >= (CAL_Q16_ONE / 4U)) &&
                            (factor64 <= (CAL_Q16_ONE * 4ULL))) {
                            uint32_t new_factor = (uint32_t)factor64;

                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.cal_q16 = new_factor;
                                g_state.corrected_rpm_x10 = apply_calibration(g_state.raw_rpm_x10,
                                                                              new_factor);
                                g_state.max_rpm_x10 = 0U;
                                g_state.min_rpm_x10 = 0U;
                                xSemaphoreGive(xStateMutex);
                            }

                            settings_save();
                            io_write_string("Calibracion aplicada. Nuevo factor = x");
                            io_write_factor_q16(new_factor);
                            io_write_string("\r\n");
                            show_current_view();
                        } else {
                            io_write_string("Calibracion rechazada: diferencia excesiva (fuera de x0.25..x4).\r\n");
                        }
                    } else {
                        io_write_string("No se pudo calibrar. Debe haber una RPM medida y un valor patron valido.\r\n");
                    }

                    prompt_mode = 0U;
                    print_menu();
                } else {
                    char option = line[0];

                    switch (option) {
                        case '1':
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.view = VIEW_LIVE;
                                xSemaphoreGive(xStateMutex);
                            }
                            io_write_string("Modo LIVE.\r\n");
                            show_current_view();
                            break;

                        case '2':
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.hold_rpm_x10 = g_state.corrected_rpm_x10;
                                g_state.view = VIEW_HOLD;
                                xSemaphoreGive(xStateMutex);
                            }
                            show_current_view();
                            break;

                        case '3':
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.view = VIEW_MAX;
                                xSemaphoreGive(xStateMutex);
                            }
                            show_current_view();
                            break;

                        case '4':
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.view = VIEW_MIN;
                                xSemaphoreGive(xStateMutex);
                            }
                            show_current_view();
                            break;

                        case '5':
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.unit = (g_state.unit == UNIT_RPM) ? UNIT_RPS : UNIT_RPM;
                                xSemaphoreGive(xStateMutex);
                            }
                            settings_save();
                            io_write_string("Unidad cambiada.\r\n");
                            show_current_view();
                            break;

                        case '6':
                            io_write_string("Ingrese cantidad de marcas/alabes por vuelta (1..255): ");
                            io_flush();
                            prompt_mode = 1U;
                            line_len = 0U;
                            continue;

                        case '7': {
                            uint32_t raw = 0U;
                            uint16_t ppr = 1U;

                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                raw = g_state.raw_rpm_x10;
                                ppr = g_state.pulses_per_rev;
                                xSemaphoreGive(xStateMutex);
                            }

                            io_write_string("\r\n--- CALIBRACION ---\r\n");
                            io_write_string("Antes de calibrar, confirme que marcas/alabes por vuelta = ");
                            io_write_u32(ppr);
                            io_write_string("\r\nRPM actual SIN correccion = ");
                            io_write_fixed1(raw);
                            io_write_string(" rpm\r\n");

                            if (raw == 0U) {
                                io_write_string("No hay pulsos. Haga girar el eje y vuelva a intentar.\r\n");
                                print_menu();
                            } else {
                                io_write_string("Ingrese la RPM indicada por el tacometro patron: ");
                                io_flush();
                                prompt_mode = 2U;
                                line_len = 0U;
                                continue;
                            }
                            break;
                        }

                        case '8':
                            reset_statistics();
                            io_write_string("MAX y MIN reiniciados.\r\n");
                            break;

                        case '9':
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                g_state.cal_q16 = CAL_Q16_ONE;
                                g_state.corrected_rpm_x10 = g_state.raw_rpm_x10;
                                g_state.max_rpm_x10 = 0U;
                                g_state.min_rpm_x10 = 0U;
                                xSemaphoreGive(xStateMutex);
                            }
                            settings_save();
                            io_write_string("Calibracion restablecida a x1.0000.\r\n");
                            break;

                        case 'p':
                        case 'P': {
                            pa0_mode_t next_mode = PA0_PULLDOWN;
                            if (xSemaphoreTake(xStateMutex, portMAX_DELAY) == pdTRUE) {
                                next_mode = (pa0_mode_t)(((uint32_t)g_state.pa0_mode + 1U) % 3U);
                                g_state.pa0_mode = next_mode;
                                xSemaphoreGive(xStateMutex);
                            }
                            pa0_set_mode(next_mode);
                            pulse_capture_reset();
                            settings_save();
                            io_write_string("PA0 modo         : ");
                            io_write_string(pa0_mode_name(next_mode));
                            io_write_string("\r\n");
                            print_status();
                            break;
                        }

                        case 's':
                        case 'S':
                            print_status();
                            break;

                        case 'm':
                        case 'M':
                            print_menu();
                            break;

                        default:
                            io_write_string("Opcion no reconocida. Presione M para menu.\r\n");
                            break;
                    }
                }

                line_len = 0U;
            } else if ((c == '\b') || (c == 0x7FU)) {
                if (line_len > 0U) {
                    line_len--;
                    io_write_string("\b \b");
                    io_flush();
                }
            } else if ((c >= 32) && (c <= 126) && (line_len < (sizeof(line) - 1U))) {
                line[line_len++] = c;
                io_write_char(c);
                io_flush();
            }
        }

        {
            TickType_t now = xTaskGetTickCount();
            if ((now - last_ui) >= pdMS_TO_TICKS(UI_PERIOD_MS)) {
                if ((prompt_mode == 0U) && (line_len == 0U)) {
                    show_current_view();
                }
                last_ui = now;
            }
        }
    }
}

/* --------------------- Configuracion persistente ------------------ */
static uint32_t settings_checksum(const settings_flash_t *s)
{
    return s->magic ^ s->cal_q16 ^ s->pulses_per_rev ^ s->unit ^ s->pa0_mode ^ 0xA55A5AA5UL;
}

static void settings_load(void)
{
    const settings_flash_t *s = (const settings_flash_t *)SETTINGS_PAGE_ADDR;

    if ((s->magic == SETTINGS_MAGIC) &&
        (s->checksum == settings_checksum(s)) &&
        (s->pulses_per_rev >= 1U) &&
        (s->pulses_per_rev <= 255U) &&
        (s->cal_q16 >= (CAL_Q16_ONE / 4U)) &&
        (s->cal_q16 <= (CAL_Q16_ONE * 4U)) &&
        (s->unit <= UNIT_RPS) &&
        (s->pa0_mode <= PA0_PULLUP)) {
        g_state.cal_q16 = s->cal_q16;
        g_state.pulses_per_rev = (uint16_t)s->pulses_per_rev;
        g_state.unit = (unit_t)s->unit;
        g_state.pa0_mode = (pa0_mode_t)s->pa0_mode;
    }
}

static void flash_wait_ready(void)
{
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
    }
}

static void flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
}

static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static void flash_erase_page(uint32_t address)
{
    flash_wait_ready();
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR = address;
    FLASH->CR |= FLASH_CR_STRT;
    flash_wait_ready();
    FLASH->CR &= ~FLASH_CR_PER;
}

static void flash_program_halfword(uint32_t address, uint16_t value)
{
    flash_wait_ready();
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint16_t *)address = value;
    flash_wait_ready();
    FLASH->CR &= ~FLASH_CR_PG;
}

static void settings_save(void)
{
    settings_flash_t s;
    const uint16_t *src;
    uint32_t i;

    if (xSemaphoreTake(xStateMutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    s.magic = SETTINGS_MAGIC;
    s.cal_q16 = g_state.cal_q16;
    s.pulses_per_rev = g_state.pulses_per_rev;
    s.unit = (uint32_t)g_state.unit;
    s.pa0_mode = (uint32_t)g_state.pa0_mode;
    s.checksum = settings_checksum(&s);

    xSemaphoreGive(xStateMutex);

    src = (const uint16_t *)&s;

    taskENTER_CRITICAL();
    flash_unlock();
    flash_erase_page(SETTINGS_PAGE_ADDR);

    for (i = 0U; i < (sizeof(s) / sizeof(uint16_t)); i++) {
        flash_program_halfword(SETTINGS_PAGE_ADDR + (i * 2U), src[i]);
    }

    flash_lock();
    taskEXIT_CRITICAL();
}

/* -------------------------------- main ---------------------------- */
int main(void)
{
    clock_init_72mhz();
    settings_load();

    xRxQueue = xQueueCreate(64U, sizeof(char));
    xStateMutex = xSemaphoreCreateMutex();

    if ((xRxQueue == NULL) || (xStateMutex == NULL)) {
        for (;;) {
        }
    }

    tim2_timebase_init();
    pulse_input_init();
    usb_cdc_init(xRxQueue);

    if (xTaskCreate(vMeasurementTask,
                    "RPM",
                    256,
                    NULL,
                    4,
                    NULL) != pdPASS) {
        for (;;) {
        }
    }

    if (xTaskCreate(vMenuTask,
                    "MenuUSB",
                    384,
                    NULL,
                    2,
                    NULL) != pdPASS) {
        for (;;) {
        }
    }

    vTaskStartScheduler();

    for (;;) {
    }
}
