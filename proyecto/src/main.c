/******************************************************************************
 *  TP2 - VERSION FINAL: ADC + TIM3 + PWM + EXTI con anti-rebote
 *  Plataforma: STM32F103C8T6 (Blue Pill)
 *  Toolchain : arm-none-eabi-gcc + libopencm3
 *  Debug     : USART1 (PA9) a 115200 8N1
 *
 *  Funcionalidad:
 *    - TIM3 dispara IRQ cada 50 ms (base temporal del sistema).
 *    - ADC1 CH0 muestrea el potenciometro en PA0 cada 50 ms (20 Hz).
 *    - TIM2 CH2 genera PWM 1 kHz en PA1 (control de brillo del LED).
 *    - Boton en PB1 genera IRQ via EXTI1 (flanco de subida).
 *    - Anti-rebote por software usando el TIM3 ya existente (~50 ms).
 *    - Tres modos de mapeo ADC -> duty cycle, seleccionables por boton:
 *        Modo 0 (DIRECTO): duty = ADC / 4095 * 100 %
 *        Modo 1 (INVERSO): duty = (4095 - ADC) / 4095 * 100 %
 *        Modo 2 (FIJO_50): duty = 50 % fijo, ignora ADC
 *
 *  Conexionado:
 *    PA0  -> centro de potenciometro 10k (extremos a 3.3V y GND)
 *    PA1  -> R 220 ohm -> anodo LED -> catodo -> GND
 *    PA9  -> RX del adaptador USB-Serial
 *    PB1  -> pulsador a 3.3V + R 10k pulldown a GND
 *    GND  -> GND comun (Blue Pill, USB-Serial, LED, pulsador)
 *
 *  Build/Flash:
 *    make clean && make
 *    sudo make flash
 *    picocom -b 115200 /dev/ttyUSB0
 *****************************************************************************/

#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/usart.h>
#include <libopencm3/stm32/timer.h>
#include <libopencm3/stm32/adc.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/cm3/nvic.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

/* Constantes del sistema */
#define PWM_ARR_VALUE      999U    /* 1000 niveles de duty (0..999)        */
#define NUM_MODES          3U      /* DIRECTO, INVERSO, FIJO_50            */
#define DEBOUNCE_TICKS     1U      /* 1 overflow TIM3 = 50 ms de espera    */
#define DUTY_50_PERCENT    500U    /* 50% de 1000 niveles                  */

/* Identificadores de modo */
#define MODE_DIRECT        0U
#define MODE_INVERSE       1U
#define MODE_FIXED_50      2U

/* Estados de la maquina de anti-rebote */
#define BUTTON_IDLE        0U      /* esperando pulsacion                  */
#define BUTTON_ARMED       1U      /* IRQ recibida, contando 50 ms         */

/* ----------------------------------------------------------------------------
 *  Variables compartidas entre ISR y main: SIEMPRE volatile
 * ------------------------------------------------------------------------- */
static volatile uint16_t adc_value     = 0;
static volatile bool     new_data      = false;
static volatile uint8_t  mode          = MODE_DIRECT;
static volatile uint8_t  button_state  = BUTTON_IDLE;
static volatile uint8_t  debounce_cnt  = 0;

/* ----------------------------------------------------------------------------
 *  Prototipos
 * ------------------------------------------------------------------------- */
static void clock_setup(void);
static void gpio_setup(void);
static void usart_setup(void);
static void adc_setup(void);
static void tim3_setup(void);
static void tim2_pwm_setup(void);
static void exti_setup(void);

static uint16_t calculate_duty(uint16_t adc, uint8_t m);
static const char *mode_name(uint8_t m);
static void usart_send_str(const char *s);
static void delay_nops(uint32_t n);

/* ============================================================================
 *  clock_setup: SYSCLK 72 MHz desde HSE 8 MHz x PLL 9.
 * ========================================================================= */
static void clock_setup(void)
{
    rcc_clock_setup_pll(&rcc_hse_configs[RCC_CLOCK_HSE8_72MHZ]);

    rcc_periph_clock_enable(RCC_GPIOA);   /* PA0, PA1, PA9              */
    rcc_periph_clock_enable(RCC_GPIOB);   /* PB1 (boton)                */
    rcc_periph_clock_enable(RCC_AFIO);    /* multiplexor EXTI           */
    rcc_periph_clock_enable(RCC_USART1);
    rcc_periph_clock_enable(RCC_ADC1);
    rcc_periph_clock_enable(RCC_TIM2);    /* PWM                        */
    rcc_periph_clock_enable(RCC_TIM3);    /* base temporal              */
}

/* ============================================================================
 *  gpio_setup
 * ========================================================================= */
static void gpio_setup(void)
{
    /* PA0: entrada analogica para ADC1_IN0. */
    gpio_set_mode(GPIOA, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_ANALOG, GPIO0);

    /* PA1: salida PWM (TIM2_CH2), alternate function push-pull. */
    gpio_set_mode(GPIOA, GPIO_MODE_OUTPUT_50_MHZ,
                  GPIO_CNF_OUTPUT_ALTFN_PUSHPULL, GPIO1);

    /* PA9: TX de USART1, alternate function push-pull. */
    gpio_set_mode(GPIOA, GPIO_MODE_OUTPUT_50_MHZ,
                  GPIO_CNF_OUTPUT_ALTFN_PUSHPULL, GPIO9);

    /* PB1: entrada con pull-down interno (refuerza al externo de 10k). */
    gpio_set_mode(GPIOB, GPIO_MODE_INPUT,
                  GPIO_CNF_INPUT_PULL_UPDOWN, GPIO1);
    gpio_clear(GPIOB, GPIO1);    /* clear -> pull-down */
}

/* ============================================================================
 *  usart_setup: USART1 a 115200 8N1, solo TX.
 * ========================================================================= */
static void usart_setup(void)
{
    usart_set_baudrate(USART1, 115200);
    usart_set_databits(USART1, 8);
    usart_set_stopbits(USART1, USART_STOPBITS_1);
    usart_set_parity(USART1, USART_PARITY_NONE);
    usart_set_flow_control(USART1, USART_FLOWCONTROL_NONE);
    usart_set_mode(USART1, USART_MODE_TX);
    usart_enable(USART1);
}

/* ============================================================================
 *  adc_setup: ADC1 canal 0, prescaler /6, 28.5 ciclos, single conversion.
 *  ADCCLK = PCLK2 / 6 = 72/6 = 12 MHz (limite datasheet: 14 MHz).
 * ========================================================================= */
static void adc_setup(void)
{
    adc_power_off(ADC1);
    rcc_set_adcpre(RCC_CFGR_ADCPRE_PCLK2_DIV6);

    adc_disable_scan_mode(ADC1);
    adc_set_single_conversion_mode(ADC1);
    adc_disable_external_trigger_regular(ADC1);
    adc_set_right_aligned(ADC1);
    adc_set_sample_time(ADC1, ADC_CHANNEL0, ADC_SMPR_SMP_28DOT5CYC);

    uint8_t channel_array[16] = { ADC_CHANNEL0 };
    adc_set_regular_sequence(ADC1, 1, channel_array);

    adc_power_on(ADC1);
    delay_nops(80000);

    adc_reset_calibration(ADC1);
    adc_calibrate(ADC1);
}

/* ============================================================================
 *  tim3_setup: IRQ cada 50 ms (base temporal + debounce reference).
 *
 *  Calculo:
 *      f_CK_INT  = 72 MHz (timer en APB1 con prescaler /2 -> x2)
 *      f_tick    = 72 MHz / (PSC + 1) = 72 MHz / 7200 = 10 kHz
 *      T_evento  = (ARR + 1) / f_tick = 500 / 10 kHz   = 50 ms
 *      => PSC = 7199, ARR = 499
 * ========================================================================= */
static void tim3_setup(void)
{
    rcc_periph_reset_pulse(RST_TIM3);

    timer_set_mode(TIM3, TIM_CR1_CKD_CK_INT,
                   TIM_CR1_CMS_EDGE, TIM_CR1_DIR_UP);

    timer_set_prescaler(TIM3, 7199);   /* tick de 100 us */
    timer_set_period(TIM3,    499);    /* 500 ticks = 50 ms */

    timer_enable_irq(TIM3, TIM_DIER_UIE);
    nvic_enable_irq(NVIC_TIM3_IRQ);
    timer_enable_counter(TIM3);
}

/* ============================================================================
 *  tim2_pwm_setup: TIM2 canal 2 en modo PWM 1, 1 kHz exacto en PA1.
 *
 *  Calculo:
 *      f_CK_INT = 72 MHz
 *      PSC = 71  -> tick = 72 MHz / 72 = 1 MHz
 *      ARR = 999 -> overflow = 1 MHz / 1000 = 1 kHz
 *      Duty = CCR2 / (ARR + 1) = CCR2 / 1000
 * ========================================================================= */
static void tim2_pwm_setup(void)
{
    rcc_periph_reset_pulse(RST_TIM2);

    timer_set_mode(TIM2, TIM_CR1_CKD_CK_INT,
                   TIM_CR1_CMS_EDGE, TIM_CR1_DIR_UP);

    timer_set_prescaler(TIM2, 71);
    timer_set_period(TIM2,    PWM_ARR_VALUE);

    timer_set_oc_mode(TIM2, TIM_OC2, TIM_OCM_PWM1);
    timer_enable_oc_preload(TIM2, TIM_OC2);
    timer_set_oc_polarity_high(TIM2, TIM_OC2);
    timer_set_oc_value(TIM2, TIM_OC2, 0);
    timer_enable_oc_output(TIM2, TIM_OC2);
    timer_enable_preload(TIM2);

    timer_enable_counter(TIM2);
}

/* ============================================================================
 *  exti_setup: EXTI1 atado a PB1, dispara en flanco de subida.
 * ========================================================================= */
static void exti_setup(void)
{
    exti_select_source(EXTI1, GPIOB);
    exti_set_trigger(EXTI1, EXTI_TRIGGER_RISING);
    exti_enable_request(EXTI1);
    nvic_enable_irq(NVIC_EXTI1_IRQ);
}

/* ============================================================================
 *  calculate_duty: aplica el mapeo segun el modo seleccionado.
 *
 *  Modo 0 - DIRECTO  : duty = ADC / 4095 * 100 %  (mapeado a 0..999)
 *  Modo 1 - INVERSO  : duty = (4095 - ADC) / 4095 * 100 %
 *  Modo 2 - FIJO_50  : duty = 50 % fijo, ignora ADC
 * ========================================================================= */
static uint16_t calculate_duty(uint16_t adc, uint8_t m)
{
    uint32_t duty;

    switch (m) {
    case MODE_DIRECT:
        /* duty = ADC * 1000 / 4096 (escalado a 0..999) */
        duty = ((uint32_t)adc * 1000U) / 4096U;
        break;

    case MODE_INVERSE:
        /* duty = (4095 - ADC) * 1000 / 4096 */
        duty = ((uint32_t)(4095U - adc) * 1000U) / 4096U;
        break;

    case MODE_FIXED_50:
        /* Ignora el ADC, fija 50%. */
        duty = DUTY_50_PERCENT;
        break;

    default:
        duty = 0;
        break;
    }

    if (duty > PWM_ARR_VALUE) duty = PWM_ARR_VALUE;
    return (uint16_t)duty;
}

/* ============================================================================
 *  mode_name: helper para imprimir el nombre del modo.
 * ========================================================================= */
static const char *mode_name(uint8_t m)
{
    switch (m) {
    case MODE_DIRECT:   return "DIRECTO";
    case MODE_INVERSE:  return "INVERSO";
    case MODE_FIXED_50: return "FIJO_50";
    default:            return "?";
    }
}

/* ============================================================================
 *  ISR de TIM3
 *  Dos responsabilidades:
 *    1. Muestreo del ADC y publicacion via flag.
 *    2. Manejo del contador de anti-rebote del boton.
 * ========================================================================= */
void tim3_isr(void)
{
    if (timer_get_flag(TIM3, TIM_SR_UIF)) {
        timer_clear_flag(TIM3, TIM_SR_UIF);

        /* --- Tarea 1: muestreo del ADC --- */
        adc_start_conversion_direct(ADC1);
        while (!(adc_eoc(ADC1))) {
            /* spin ~3 us */
        }
        adc_value = adc_read_regular(ADC1);
        new_data  = true;

        /* --- Tarea 2: anti-rebote del boton --- */
        if (button_state == BUTTON_ARMED) {
            debounce_cnt++;
            if (debounce_cnt >= DEBOUNCE_TICKS) {
                /* Pasaron ~50 ms desde la IRQ. Verificar estado actual. */
                if (gpio_get(GPIOB, GPIO1)) {
                    /* Pin sigue alto -> pulsacion confirmada. */
                    mode = (mode + 1) % NUM_MODES;
                }
                /* Si esta bajo, fue rebote o pulsacion espuria. */
                button_state = BUTTON_IDLE;
                debounce_cnt = 0;
            }
        }
    }
}

/* ============================================================================
 *  ISR de EXTI1
 *  Cortita: arma el debounce y devuelve. La confirmacion del cambio
 *  ocurre en la ISR de TIM3.
 * ========================================================================= */
void exti1_isr(void)
{
    exti_reset_request(EXTI1);

    /* Solo armar si estaba en reposo. Si ya estaba ARMED, ignoramos
     * (los flancos de rebote no reinician el contador). */
    if (button_state == BUTTON_IDLE) {
        button_state = BUTTON_ARMED;
        debounce_cnt = 0;
    }
}

/* ============================================================================
 *  Auxiliares
 * ========================================================================= */
static void usart_send_str(const char *s)
{
    while (*s) {
        usart_send_blocking(USART1, (uint16_t)(*s));
        s++;
    }
}

static void delay_nops(uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) {
        __asm__("nop");
    }
}

/* ============================================================================
 *  main
 * ========================================================================= */
int main(void)
{
    clock_setup();
    gpio_setup();
    usart_setup();
    adc_setup();
    tim2_pwm_setup();
    exti_setup();

    usart_send_str("\r\n=== TP2 - VERSION FINAL ===\r\n");
    usart_send_str("Pote: brillo del LED segun modo.\r\n");
    usart_send_str("Boton: cicla DIRECTO -> INVERSO -> FIJO_50.\r\n\r\n");

    tim3_setup();

    uint8_t last_mode_printed = 0xFF;
    char buf[80];

    while (1) {
        if (new_data) {
            uint16_t v = adc_value;
            new_data = false;

            uint8_t m = mode;
            uint16_t duty = calculate_duty(v, m);

            timer_set_oc_value(TIM2, TIM_OC2, duty);

            if (m != last_mode_printed) {
                snprintf(buf, sizeof(buf),
                         "\r\n>>> MODO: %s <<<\r\n", mode_name(m));
                usart_send_str(buf);
                last_mode_printed = m;
            }

            uint32_t mv      = ((uint32_t)v * 3300U) / 4095U;
            uint32_t duty_pc = ((uint32_t)duty * 100U) / PWM_ARR_VALUE;

            snprintf(buf, sizeof(buf),
                     "[%s] ADC=%4u (%4lu mV)  duty=%3lu %%\r\n",
                     mode_name(m),
                     (unsigned)v,
                     (unsigned long)mv,
                     (unsigned long)duty_pc);
            usart_send_str(buf);
        }
    }
}