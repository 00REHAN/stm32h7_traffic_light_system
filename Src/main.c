/* NUCLEO-H7A3ZI-Q: four-lane traffic, 74HC595 display, I2C LCD,
 * IR digital OUT on D7 / PG12 / CN10-2; onboard B1 on PC13.
 * Pedestrian button: D6 / PA8 / CN10-4 to normally-open switch to GND.
 * Internal pull-up; press=LOW. Release then press; 30 ms debounce, held=one.
 * One press represents one request, not a uniquely identified pedestrian.
 * After Lane 4 yellow, serve queued requests with all vehicle lights RED.
 * Walk time = clamp(2 seconds * requests, 5, 30); zero requests skips crossing.
 * LCD shows WALK countdown and serving/next request counts. Seven-segment
 * digits retain per-lane waits, including crossing delay and blinking tens.
 * New requests during WALK are queued for the next complete vehicle cycle.
 * Emergency pauses WALK; B1 clears emergency and resumes remaining WALK time.
 * Replace main.c. Keep one copy of SysTick_Handler, EXTI15_10_IRQHandler,
 * and EXTI9_5_IRQHandler (remove duplicate Cube-generated definitions).
 * Uses the original 64 MHz HSI clock; no SystemCoreClock dependency.
 *
 * Final LED order RED/YELLOW/GREEN:
 * L1: PE8 / PE7 / PB7(D0); L2: PE12 / PE15 / PB10;
 * L3: PB11 / PA0 / PB0; L4: PE0 / PE6 / PE10.
 * Pots: A0/PA3, A1/PC0, A2/PC3_C, A3/PB1 (outer terminals 3V3/GND).
 * 595: data PA7/D11, clock PA5/D13, latch PD14/D10.
 * Digits left->right: PG14/D2, PE13/D3, PE14/D4, PE11/D5.
 * LCD: PB8/D15 SCL, PB9/D14 SDA; requires suitable I2C pull-ups/interface.
 * IR: digital OUT on D7/PG12; shared ground and compatible logic levels.
 * Detection requires HIGH -> LOW -> HIGH -> LOW -> HIGH,
 * each level debounced for 20 ms. The first HIGH-LOW-HIGH does not trigger.
 * Initial stable HIGH counts as the first HIGH. Starting LOW never triggers
 * by itself. No maximum interval between sequence steps is imposed.
 * The completed sequence is a prototype trigger, not vehicle identification.
 *
 * Emergency: all four RED LEDs blink together, 500 ms ON / 500 ms OFF;
 * all GREEN/YELLOW outputs stay OFF. Buzzer D8/PG9 beeps 250 ms ON / 250 ms OFF.
 * LCD shows the emergency; seven-segment shows 0000. B1/PC13 clears it and
 * restarts the interrupted lane's green phase (or resumes WALK). A fresh sequence is then needed.
 *
 * BUZZER_IS_ACTIVE=1 (default): active buzzer/module, gated DC signal.
 * BUZZER_IS_ACTIVE=0: passive buzzer, 500 Hz square wave during each beep.
 * BUZZER_ACTIVE_HIGH selects driver/module input polarity (default 1).
 * D8 is a CONTROL output: use a 3.3V-compatible buzzer module IN or a suitable
 * transistor driver. Do not assume an unknown bare buzzer can be powered by GPIO.
 * Example NPN driver: D8 -> 1k -> base; emitter GND; collector buzzer minus;
 * buzzer plus -> its rated supply; common grounds. Add a reverse-biased flyback
 * diode across an inductive/magnetic buzzer (cathode to supply).
 *
 * EXTI logs both input edges. SysTick samples/debounces them every 1 ms and
 * queues requests. Main alone changes emergency state and updates the LCD.
 * Alarm timing is nonblocking and continues during LCD/ADC operations.
 * Normal green allocations still update only at full-cycle wrap.
 * Debugger: ir_level, ir_irq_count, ir_sequence, emergency_active, fault_code.
 * Hardware verification is required; tabletop demonstration only.
 */
#include "stm32h7a3xxq.h"
#include <stdint.h>
#define CPU_CLOCK_HZ             64000000U
#define LANE_COUNT               4U
#define MIN_GREEN_TIME           5U
#define MAX_GREEN_TIME           20U
#define YELLOW_TIME              2U
#define ADC_MAX_VALUE            4095U
#define ADC_UPDATE_MS            100U
#define ADC_TIMEOUT_MS           100U
#define DIGIT_ENABLE_ACTIVE_HIGH 1U /* Set 0 for PNP active-LOW digit drivers */
#define BUZZER_IS_ACTIVE           1U /* 1=active buzzer, 0=passive 500 Hz tone */
#define BUZZER_ACTIVE_HIGH         1U /* 0 for an active-LOW module input */
#define RED_BLINK_HALF_MS          500U
#define BEEP_ON_MS                 250U
#define BEEP_OFF_MS                250U
#define IR_DEBOUNCE_MS             20U
#define BUTTON_DEBOUNCE_MS         30U
#define PED_SECONDS_PER_PRESS      2U
#define PED_MIN_TIME               5U
#define PED_MAX_TIME               30U
#define PED_MAX_REQUESTS           255U
#define INPUT_EXTI_MASK            ((1UL << 12) | (1UL << 13))
#define PED_EXTI_MASK              (1UL << 8)
/* I2C LCD Definitions */
#define LCD_I2C_ADDR             (0x27U << 1U)
#define LCD_BACKLIGHT            0x08U
#define LCD_EN                   0x04U
#define LCD_RS                   0x01U
typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
} Pin;
enum { RED = 0, YELLOW = 1, GREEN = 2 };
typedef enum { PHASE_GREEN, PHASE_YELLOW, PHASE_PEDESTRIAN } TrafficPhase;
static const Pin traffic_pins[LANE_COUNT][3] = {
    {{GPIOE, 8},  {GPIOE, 7},  {GPIOB, 7}},
    {{GPIOE, 12}, {GPIOE, 15}, {GPIOB, 10}},
    {{GPIOB, 11}, {GPIOA, 0},  {GPIOB, 0}},
    {{GPIOE, 0},  {GPIOE, 6},  {GPIOE, 10}}
};
static const Pin digit_pins[LANE_COUNT] = {
    {GPIOG, 14}, {GPIOE, 13}, {GPIOE, 14}, {GPIOE, 11}
};
static const Pin sr_data  = {GPIOA, 7};
static const Pin sr_clock = {GPIOA, 5};
static const Pin sr_latch = {GPIOD, 14};
static const Pin pot_pins[LANE_COUNT] = {
    {GPIOA, 3}, {GPIOC, 0}, {GPIOC, 3}, {GPIOB, 1}
};
static const uint8_t pot_channels[LANE_COUNT] = {15U, 10U, 13U, 5U};
/* Software I2C Pins for LCD: PB8 (SCL), PB9 (SDA) */
static const Pin lcd_scl = {GPIOB, 8};
static const Pin lcd_sda = {GPIOB, 9};
/* IR digital input: Arduino D7 -> PG12, not PF3. */
static const Pin ir_sensor = {GPIOG, 12};
static const Pin buzzer = {GPIOG, 9}; /* D8 / CN7 pin 20 */
/* Onboard User Button (B1) to indicate ambulance has left: PC13 */
static const Pin user_button = {GPIOC, 13};
static const Pin pedestrian_button = {GPIOA, 8}; /* D6 / CN10-4 */
static const uint8_t segment_table[10] = {
    0xC0U, 0xF9U, 0xA4U, 0xB0U, 0x99U,
    0x92U, 0x82U, 0xF8U, 0x80U, 0x90U
};
volatile uint32_t system_ms = 0U;
volatile uint32_t fault_code = 0U;
static volatile uint32_t display_frame = 0xFFFFFFFFU;
static uint16_t pot_value[LANE_COUNT];
static uint8_t green_time[LANE_COUNT];
static uint8_t active_lane = 0U;
static TrafficPhase phase = PHASE_GREEN;
static uint8_t phase_remaining = MIN_GREEN_TIME;
/* Ambulance Emergency State */
static volatile uint8_t emergency_active = 0U;
volatile uint32_t ir_irq_count = 0U;
volatile uint8_t ir_level = 0U;
volatile uint8_t button_level = 0U;
static volatile uint8_t ir_edge_pending = 0U, button_edge_pending = 0U;
static uint8_t lcd_dirty = 1U;
typedef struct {
    uint8_t candidate;
    uint8_t stable;
    uint32_t samples;
} DebouncedInput;
static DebouncedInput ir_input = {2U, 2U, 0U};
static DebouncedInput button_input = {2U, 2U, 0U};
static DebouncedInput pedestrian_input = {2U, 2U, 0U};
static volatile uint8_t pedestrian_edge_pending = 0U;
static volatile uint16_t pedestrian_events = 0U;
static uint8_t pedestrian_armed = 0U; /* Require a stable release before press. */
static uint16_t pedestrian_queued = 0U; /* Main-loop owned. */
static uint16_t pedestrian_serving = 0U;
typedef enum {
    IR_WAIT_HIGH, IR_WAIT_LOW, IR_WAIT_MIDDLE_HIGH,
    IR_WAIT_SECOND_LOW, IR_WAIT_FINAL_HIGH
} IrSequence;
static volatile IrSequence ir_sequence = IR_WAIT_HIGH;
static volatile uint8_t emergency_request = 0U, button_request = 0U;
static volatile uint8_t inputs_enabled = 0U;
static volatile uint32_t emergency_started_ms = 0U;
/* Forward Declarations */
static void update_traffic_display(void);
static void update_lcd_display(void);
static void set_traffic_lights(void);
static void pin_write(Pin p, uint32_t high)
{
    p.port->BSRR = 1UL << (p.pin + (high ? 0U : 16U));
}
static void output_init(Pin p, uint32_t initial_high)
{
    uint32_t shift = 2U * p.pin;
    pin_write(p, initial_high);
    p.port->OTYPER &= ~(1UL << p.pin);
    p.port->PUPDR &= ~(3UL << shift);
    p.port->OSPEEDR &= ~(3UL << shift);
    p.port->MODER = (p.port->MODER & ~(3UL << shift)) | (1UL << shift);
}
static void input_init(Pin p, uint32_t pull)
{
    uint32_t shift = 2U * p.pin;
    p.port->MODER &= ~(3UL << shift);
    p.port->PUPDR = (p.port->PUPDR & ~(3UL << shift)) | (pull << shift);
}

static void analog_init(Pin p)
{
    p.port->PUPDR &= ~(3UL << (2U * p.pin));
    p.port->MODER |= 3UL << (2U * p.pin);
}
/* --- Software I2C Bit-Banging Implementation --- */
static void i2c_delay(void)
{
    for (volatile uint32_t i = 0U; i < 30U; ++i) __NOP();
}
static void i2c_sda_out(uint32_t high)
{
    uint32_t shift = 2U * lcd_sda.pin;
    if (high) {
        lcd_sda.port->MODER &= ~(3UL << shift);
    } else {
        lcd_sda.port->BSRR = 1UL << (lcd_sda.pin + 16U);
        lcd_sda.port->MODER = (lcd_sda.port->MODER & ~(3UL << shift)) | (1UL << shift);
    }
}
static void i2c_scl_out(uint32_t high)
{
    uint32_t shift = 2U * lcd_scl.pin;
    if (high) {
        lcd_scl.port->MODER &= ~(3UL << shift);
    } else {
        lcd_scl.port->BSRR = 1UL << (lcd_scl.pin + 16U);
        lcd_scl.port->MODER = (lcd_scl.port->MODER & ~(3UL << shift)) | (1UL << shift);
    }
}
static void i2c_start(void)
{
    i2c_sda_out(1U);
    i2c_scl_out(1U);
    i2c_delay();
    i2c_sda_out(0U);
    i2c_delay();
    i2c_scl_out(0U);
    i2c_delay();
}
static void i2c_stop(void)
{
    i2c_sda_out(0U);
    i2c_scl_out(1U);
    i2c_delay();
    i2c_sda_out(1U);
    i2c_delay();
}
static void i2c_write_byte(uint8_t data)
{
    for (int bit = 7; bit >= 0; --bit) {
        i2c_sda_out((data >> bit) & 1U);
        i2c_delay();
        i2c_scl_out(1U);
        i2c_delay();
        i2c_scl_out(0U);
        i2c_delay();
    }
    i2c_sda_out(1U);
    i2c_delay();
    i2c_scl_out(1U);
    i2c_delay();
    i2c_scl_out(0U);
    i2c_delay();
}
/* --- LCD Driver Functions --- */
static void lcd_send_nibble(uint8_t nibble, uint8_t control)
{
    uint8_t data = (nibble & 0xF0U) | control | LCD_BACKLIGHT;
    i2c_start();
    i2c_write_byte(LCD_I2C_ADDR);
    i2c_write_byte(data | LCD_EN);
    i2c_delay();
    i2c_write_byte(data & ~LCD_EN);
    i2c_delay();
    i2c_stop();
}
static void lcd_send(uint8_t value, uint8_t control)
{
    lcd_send_nibble(value & 0xF0U, control);
    lcd_send_nibble((value << 4U) & 0xF0U, control);
}
static void delay_ms(uint32_t milliseconds);
static void lcd_command(uint8_t cmd)
{
    lcd_send(cmd, 0x00U);
    delay_ms(2U);
}
static void lcd_data(uint8_t data)
{
    lcd_send(data, LCD_RS);
    delay_ms(1U);
}
static void lcd_init(void)
{
    delay_ms(50U);
    lcd_send_nibble(0x30U, 0x00U);
    delay_ms(5U);
    lcd_send_nibble(0x30U, 0x00U);
    delay_ms(1U);
    lcd_send_nibble(0x30U, 0x00U);
    delay_ms(1U);
    lcd_send_nibble(0x20U, 0x00U);
    delay_ms(1U);
    lcd_command(0x28U);
    lcd_command(0x0CU);
    lcd_command(0x06U);
    lcd_command(0x01U);
    delay_ms(2U);
}
static void lcd_set_cursor(uint8_t row, uint8_t col)
{
    uint8_t address = (row == 0U) ? 0x80U : 0xC0U;
    lcd_command(address + col);
}
static void lcd_print(const char *str)
{
    while (*str) {
        lcd_data((uint8_t)*str++);
    }
}
static void lcd_put_count(char *buf, uint16_t count)
{
    buf[0] = (char)('0' + count / 100U);
    buf[1] = (char)('0' + (count / 10U) % 10U);
    buf[2] = (char)('0' + count % 10U);
}
static void update_lcd_display(void)
{
    char top[17] = "Lane 1: GREEN   ";
    char bottom[17] = "Time:00s P:000  ";
    if (emergency_active) {
        lcd_set_cursor(0, 0);
        lcd_print("AMBULANCE DETECT");
        lcd_set_cursor(1, 0);
        lcd_print(phase == PHASE_PEDESTRIAN ? "CROSSING PAUSED " : "EMERGENCY ACTIVE");
        return;
    }
    if (phase == PHASE_PEDESTRIAN) {
        const char *walk = "WALK: 00 sec    ";
        const char *counts = "P:000 NEXT:000  ";
        for (uint32_t i = 0U; i < 17U; ++i) { top[i] = walk[i]; bottom[i] = counts[i]; }
        top[6] = (char)('0' + phase_remaining / 10U);
        top[7] = (char)('0' + phase_remaining % 10U);
        lcd_put_count(&bottom[2], pedestrian_serving);
        lcd_put_count(&bottom[11], pedestrian_queued);
    } else {
        top[5] = (char)('1' + active_lane);
        const char *name = phase == PHASE_GREEN ? "GREEN " : "YELLOW";
        for (uint32_t i = 0U; i < 6U; ++i) top[8U + i] = name[i];
        bottom[5] = (char)('0' + phase_remaining / 10U);
        bottom[6] = (char)('0' + phase_remaining % 10U);
        lcd_put_count(&bottom[11], pedestrian_queued);
    }
    lcd_set_cursor(0, 0); lcd_print(top);
    lcd_set_cursor(1, 0); lcd_print(bottom);
}
/* --- Traffic Control Logic --- */
static void all_digits_off(void)
{
    for (uint32_t i = 0U; i < LANE_COUNT; ++i)
        pin_write(digit_pins[i], !DIGIT_ENABLE_ACTIVE_HIGH);
}
static void traffic_all_red(void)
{
    for (uint32_t i = 0U; i < LANE_COUNT; ++i) {
        pin_write(traffic_pins[i][GREEN], 0U);
        pin_write(traffic_pins[i][YELLOW], 0U);
    }
    for (uint32_t i = 0U; i < LANE_COUNT; ++i)
        pin_write(traffic_pins[i][RED], 1U);
}
static void buzzer_write(uint8_t on)
{
    pin_write(buzzer, on ? BUZZER_ACTIVE_HIGH : !BUZZER_ACTIVE_HIGH);
}

static uint8_t alarm_buzzer_on(uint32_t elapsed)
{
    if ((elapsed % (BEEP_ON_MS + BEEP_OFF_MS)) >= BEEP_ON_MS) return 0U;
#if BUZZER_IS_ACTIVE
    return 1U;
#else
    return (uint8_t)((elapsed & 1U) == 0U); /* 1 ms half-period = 500 Hz */
#endif
}

static void emergency_outputs_tick(void)
{
    if (!emergency_active) return;
    uint32_t elapsed = system_ms - emergency_started_ms;
    uint8_t red_on = (uint8_t)((elapsed % (2U * RED_BLINK_HALF_MS)) < RED_BLINK_HALF_MS);
    for (uint32_t i = 0U; i < LANE_COUNT; ++i) {
        pin_write(traffic_pins[i][GREEN], 0U);
        pin_write(traffic_pins[i][YELLOW], 0U);
        pin_write(traffic_pins[i][RED], red_on);
    }
    buzzer_write(alarm_buzzer_on(elapsed));
}

static void set_traffic_lights(void)
{
    traffic_all_red();
    if (emergency_active) {
        emergency_outputs_tick();
        return;
    }
    if (phase == PHASE_PEDESTRIAN) return; /* Keep all four reds steady. */
    if (phase == PHASE_GREEN) {
        pin_write(traffic_pins[active_lane][RED], 0U);
        pin_write(traffic_pins[active_lane][GREEN], 1U);
    } else {
        pin_write(traffic_pins[active_lane][RED], 0U);
        pin_write(traffic_pins[active_lane][YELLOW], 1U);
        uint32_t next_lane = (active_lane + 1U) % LANE_COUNT;
        if (!(next_lane == 0U && pedestrian_queued != 0U))
            pin_write(traffic_pins[next_lane][YELLOW], 1U);
    }
}
static void gpio_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN |
                    RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN |
                    RCC_AHB4ENR_GPIOEEN | RCC_AHB4ENR_GPIOFEN |
                    RCC_AHB4ENR_GPIOGEN;
    (void)RCC->AHB4ENR;
    for (uint32_t i = 0U; i < LANE_COUNT; ++i) {
        output_init(digit_pins[i], !DIGIT_ENABLE_ACTIVE_HIGH);
        for (uint32_t c = 0U; c < 3U; ++c)
            output_init(traffic_pins[i][c], 0U);
        analog_init(pot_pins[i]);
    }
    output_init(sr_data, 0U);
    output_init(sr_clock, 0U);
    output_init(sr_latch, 0U);
    output_init(buzzer, !BUZZER_ACTIVE_HIGH);
    input_init(ir_sensor, 1U); /* Idle HIGH, compatible with open-collector OUT */
    input_init(pedestrian_button, 1U); /* Switch to GND; internal pull-up. */
    input_init(user_button, 2U); /* B1 press is HIGH; pull-down as in ST BSP. */
    traffic_all_red();
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    SYSCFG->PMCR &= ~SYSCFG_PMCR_PC3SO; /* A2 -> ADC1 channel 13 */
}

static void inputs_irq_init(void)
{
    EXTI->IMR1 &= ~(INPUT_EXTI_MASK | PED_EXTI_MASK);
    SYSCFG->EXTICR[2] &= ~0xFUL; /* EXTI8=PA8; preserve lines 9..11. */
    /* EXTI12=port G (6), EXTI13=port C (2). Preserve EXTI14/15 routing. */
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~0xFFUL) | 0x26UL;
    EXTI->RTSR1 |= INPUT_EXTI_MASK | PED_EXTI_MASK;
    EXTI->FTSR1 |= INPUT_EXTI_MASK | PED_EXTI_MASK;
    EXTI->PR1 = INPUT_EXTI_MASK | PED_EXTI_MASK; /* Write 1 to clear stale flags. */
    ir_input = (DebouncedInput){2U, 2U, 0U};
    button_input = (DebouncedInput){2U, 2U, 0U};
    pedestrian_input = (DebouncedInput){2U, 2U, 0U};
    pedestrian_armed = 0U;
    pedestrian_events = 0U;
    pedestrian_edge_pending = 0U;
    ir_sequence = IR_WAIT_HIGH;
    inputs_enabled = 1U;
    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    NVIC_SetPriority(EXTI15_10_IRQn, 2U);
    NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
    NVIC_SetPriority(EXTI9_5_IRQn, 2U);
    EXTI->IMR1 |= INPUT_EXTI_MASK | PED_EXTI_MASK;
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void EXTI9_5_IRQHandler(void)
{
    if (EXTI->PR1 & PED_EXTI_MASK) {
        EXTI->PR1 = PED_EXTI_MASK;
        pedestrian_edge_pending = 1U;
    }
}

void EXTI15_10_IRQHandler(void)
{
    uint32_t pending = EXTI->PR1 & INPUT_EXTI_MASK;
    EXTI->PR1 = pending;
    if (pending & (1UL << 12)) {
        ++ir_irq_count;
        ir_edge_pending = 1U;
    }
    if (pending & (1UL << 13)) {
        button_edge_pending = 1U;
    }
}

/* Called at 1 kHz. Initial stable state=2 forces first level confirmation. */
static uint8_t debounce_sample(DebouncedInput *input, uint8_t raw,
                               uint32_t required_samples)
{
    if (raw != input->candidate) {
        input->candidate = raw;
        input->samples = 1U;
    } else if (input->samples < required_samples) {
        ++input->samples;
    }
    if (input->samples < required_samples || input->stable == raw) return 0U;
    input->stable = raw;
    return 1U;
}

static uint8_t ir_sequence_step(uint8_t level)
{
    switch (ir_sequence) {
    case IR_WAIT_HIGH:
        if (level) ir_sequence = IR_WAIT_LOW;
        break;
    case IR_WAIT_LOW:
        if (!level) ir_sequence = IR_WAIT_MIDDLE_HIGH;
        break;
    case IR_WAIT_MIDDLE_HIGH:
        if (level) ir_sequence = IR_WAIT_SECOND_LOW;
        break;
    case IR_WAIT_SECOND_LOW:
        if (!level) ir_sequence = IR_WAIT_FINAL_HIGH;
        break;
    case IR_WAIT_FINAL_HIGH:
        if (level) {
            ir_sequence = IR_WAIT_HIGH;
            return 1U;
        }
        break;
    default:
        ir_sequence = IR_WAIT_HIGH;
        break;
    }
    return 0U;
}

/* Constant-time interrupt work: no LCD transactions, waits or traffic transitions. */
static void inputs_tick(void)
{
    if (!inputs_enabled) return;
    uint8_t ped_level = (uint8_t)((pedestrian_button.port->IDR >> pedestrian_button.pin) & 1U);
    if (pedestrian_edge_pending) {
        pedestrian_edge_pending = 0U;
        pedestrian_input.candidate = 2U;
    }
    if (debounce_sample(&pedestrian_input, ped_level, BUTTON_DEBOUNCE_MS)) {
        if (ped_level) pedestrian_armed = 1U;
        else if (pedestrian_armed) {
            pedestrian_armed = 0U;
            if (pedestrian_events < PED_MAX_REQUESTS) ++pedestrian_events;
        }
    }
    ir_level = (uint8_t)((ir_sensor.port->IDR >> ir_sensor.pin) & 1U);
    button_level = (uint8_t)((user_button.port->IDR >> user_button.pin) & 1U);
    if (ir_edge_pending) {
        ir_edge_pending = 0U;
        ir_input.candidate = 2U; /* Require a new quiet interval after any edge. */
    }
    if (button_edge_pending) {
        button_edge_pending = 0U;
        button_input.candidate = 2U;
    }
    if (debounce_sample(&ir_input, ir_level, IR_DEBOUNCE_MS)) {
        if (!emergency_active && !emergency_request && ir_sequence_step(ir_level))
            emergency_request = 1U;
    }
    if (debounce_sample(&button_input, button_level, BUTTON_DEBOUNCE_MS)) {
        if (button_level) button_request = 1U;
    }
}

static void service_inputs(uint32_t *last_traffic_update)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t detect = emergency_request;
    uint8_t clear = button_request;
    emergency_request = 0U;
    button_request = 0U;
    uint16_t presses = pedestrian_events;
    pedestrian_events = 0U;
    if (presses != 0U) {
        uint32_t total = (uint32_t)pedestrian_queued + presses;
        pedestrian_queued = (uint16_t)(total > PED_MAX_REQUESTS ? PED_MAX_REQUESTS : total);
    }
    uint8_t changed = 0U;
    if (detect && !emergency_active) {
        emergency_started_ms = system_ms;
        emergency_active = 1U;
        changed = 1U;
    }
    if (clear && emergency_active) {
        emergency_active = 0U;
        buzzer_write(0U);
        ir_sequence = IR_WAIT_HIGH;
        ir_input = (DebouncedInput){2U, 2U, 0U};
        ir_edge_pending = 0U;
        if (phase != PHASE_PEDESTRIAN) {
            phase = PHASE_GREEN;
            phase_remaining = green_time[active_lane];
        }
        changed = 1U;
    }
    if (changed) {
        *last_traffic_update = system_ms;
        set_traffic_lights();
    }
    if (changed || presses != 0U) {
        update_traffic_display();
        lcd_dirty = 1U;
    }
    __set_PRIMASK(primask);
}

static void shift_delay(void)
{
    for (volatile uint32_t i = 0U; i < 16U; ++i) __NOP();
}
static void shift_register_write(uint8_t data)
{
    for (int bit = 7; bit >= 0; --bit) {
        pin_write(sr_data, (data >> bit) & 1U);
        shift_delay();
        pin_write(sr_clock, 1U);
        shift_delay();
        pin_write(sr_clock, 0U);
        shift_delay();
    }
    pin_write(sr_latch, 1U);
    shift_delay();
    pin_write(sr_latch, 0U);
}
static uint8_t encode_seconds(uint16_t seconds)
{
    if (seconds > 99U) seconds = 99U;
    if (seconds > 9U) return (uint8_t)(0x10U | (seconds / 10U));
    return (uint8_t)seconds;
}
static uint8_t visible_segments(uint8_t descriptor, uint32_t now)
{
    uint8_t digit = descriptor & 0x0FU;
    if (digit > 9U) return 0xFFU;
    if ((descriptor & 0x10U) && ((now % 1000U) >= 500U)) return 0xFFU;
    return segment_table[digit];
}
void SysTick_Handler(void)
{
    static uint8_t position = 0U;
    static uint32_t scan_frame = 0xFFFFFFFFU;
    ++system_ms;
    inputs_tick();
    emergency_outputs_tick();
    all_digits_off();
    if (position == 0U) scan_frame = display_frame;
    uint8_t descriptor = (uint8_t)(scan_frame >> (8U * position));
    uint8_t segments = visible_segments(descriptor, system_ms);
    shift_register_write(segments);
    if (segments != 0xFFU)
        pin_write(digit_pins[position], DIGIT_ENABLE_ACTIVE_HIGH);
    position = (uint8_t)((position + 1U) % LANE_COUNT);
}
static void fail_stop(uint32_t code)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    fault_code = code;
    emergency_active = 0U;
    inputs_enabled = 0U;
    buzzer_write(0U);
    display_frame = 0xFFFFFFFFU;
    traffic_all_red();
    __set_PRIMASK(primask);
    for (;;) __WFI();
}
static void delay_ms(uint32_t milliseconds)
{
    uint32_t start = system_ms;
    while ((uint32_t)(system_ms - start) < milliseconds) __WFI();
}
static int wait_bits(volatile uint32_t *reg, uint32_t mask,
                     uint32_t wanted, uint32_t timeout_ms)
{
    uint32_t start = system_ms;
    while ((*reg & mask) != wanted) {
        if ((uint32_t)(system_ms - start) >= timeout_ms) return 0;
    }
    return 1;
}
static int adc_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
    (void)RCC->AHB1ENR;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_ADC12RST;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_ADC12RST;
    (void)RCC->AHB1RSTR;
    ADC12_COMMON->CCR = ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1;
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    delay_ms(2U);
    ADC1->CR &= ~ADC_CR_BOOST;
    if ((DBGMCU->IDCODE & 0x30000000UL) != 0x10000000UL)
        ADC1->CR |= ADC_CR_BOOST_1;
    ADC1->DIFSEL = 0U;
    ADC1->CFGR = ADC_CFGR_RES_1;
    ADC1->CFGR2 = 0U;
    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |= ADC_CR_ADCALLIN;
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_bits(&ADC1->CR, ADC_CR_ADCAL, 0U, 1000U)) return 0;
    delay_ms(1U);
    ADC1->PCSEL = 0U;
    ADC1->SMPR1 = 0U;
    ADC1->SMPR2 = 0U;
    for (uint32_t i = 0U; i < LANE_COUNT; ++i) {
        uint32_t ch = pot_channels[i];
        ADC1->PCSEL |= 1UL << ch;
        if (ch < 10U) ADC1->SMPR1 |= 7UL << (3U * ch);
        else ADC1->SMPR2 |= 7UL << (3U * (ch - 10U));
    }
    ADC1->SQR1 = 0U;
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    return wait_bits(&ADC1->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY, ADC_TIMEOUT_MS);
}
static int adc_read(uint8_t channel, uint16_t *result)
{
    if (!wait_bits(&ADC1->CR, ADC_CR_ADSTART, 0U, ADC_TIMEOUT_MS)) return 0;
    ADC1->SQR1 = (uint32_t)channel << ADC_SQR1_SQ1_Pos;
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1->CR |= ADC_CR_ADSTART;
    if (!wait_bits(&ADC1->ISR, ADC_ISR_EOC, ADC_ISR_EOC, ADC_TIMEOUT_MS)) return 0;
    *result = (uint16_t)(ADC1->DR & ADC_MAX_VALUE);
    return 1;
}
static int update_potentiometers(void)
{
    uint16_t readings[LANE_COUNT];
    for (uint32_t i = 0U; i < LANE_COUNT; ++i) {
        uint32_t total = 0U;
        for (uint32_t sample = 0U; sample < 4U; ++sample) {
            uint16_t raw;
            if (!adc_read(pot_channels[i], &raw)) return 0;
            total += raw;
        }
        readings[i] = (uint16_t)((total + 2U) / 4U);
    }
    for (uint32_t i = 0U; i < LANE_COUNT; ++i) pot_value[i] = readings[i];
    return 1;
}
static uint8_t calculate_green_time(uint16_t adc_value)
{
    if (adc_value > ADC_MAX_VALUE) adc_value = ADC_MAX_VALUE;
    return (uint8_t)(MIN_GREEN_TIME +
        ((uint32_t)adc_value * (MAX_GREEN_TIME - MIN_GREEN_TIME)) / ADC_MAX_VALUE);
}
static void latch_cycle_times(void)
{
    for (uint32_t i = 0U; i < LANE_COUNT; ++i)
        green_time[i] = calculate_green_time(pot_value[i]);
}
static uint8_t pedestrian_walk_time(uint16_t requests)
{
    if (requests == 0U) return 0U;
    uint32_t seconds = (uint32_t)requests * PED_SECONDS_PER_PRESS;
    if (seconds < PED_MIN_TIME) seconds = PED_MIN_TIME;
    if (seconds > PED_MAX_TIME) seconds = PED_MAX_TIME;
    return (uint8_t)seconds;
}
static uint16_t lane_remaining(uint8_t lane)
{
    uint16_t remaining = phase_remaining;
    if (phase == PHASE_PEDESTRIAN) {
        for (uint8_t i = 0U; i < lane; ++i)
            remaining += (uint16_t)(green_time[i] + YELLOW_TIME);
        return remaining;
    }
    if (lane == active_lane) return remaining;
    if (phase == PHASE_GREEN) remaining += YELLOW_TIME;
    uint8_t ahead = (uint8_t)((active_lane + 1U) % LANE_COUNT);
    for (;;) {
        /* Charge pedestrian delay only when this wait crosses the cycle boundary. */
        if (ahead == 0U) remaining += pedestrian_walk_time(pedestrian_queued);
        if (ahead == lane) break;
        remaining += (uint16_t)(green_time[ahead] + YELLOW_TIME);
        ahead = (uint8_t)((ahead + 1U) % LANE_COUNT);
    }
    return remaining;
}
static void update_traffic_display(void)
{
    if (emergency_active) {
        display_frame = 0x00000000U; /* Force 7-segments to show 0 */
        return;
    }
    uint32_t frame = 0U;
    for (uint8_t lane = 0U; lane < LANE_COUNT; ++lane)
        frame |= (uint32_t)encode_seconds(lane_remaining(lane)) << (8U * lane);
    display_frame = frame;
}
static void traffic_tick(void)
{
    if (emergency_active) return;
    if (phase_remaining > 1U) {
        --phase_remaining;
    } else if (phase == PHASE_GREEN) {
        phase = PHASE_YELLOW;
        phase_remaining = YELLOW_TIME;
        set_traffic_lights();
    } else if (phase == PHASE_PEDESTRIAN) {
        pedestrian_serving = 0U;
        active_lane = 0U;
        phase = PHASE_GREEN;
        phase_remaining = green_time[0];
        set_traffic_lights();
    } else {
        active_lane = (uint8_t)((active_lane + 1U) % LANE_COUNT);
        if (active_lane == 0U) {
            latch_cycle_times(); /* Freeze allocations for the upcoming full cycle. */
            pedestrian_serving = pedestrian_queued;
            pedestrian_queued = 0U;
        }
        if (active_lane == 0U && pedestrian_serving != 0U) {
            phase = PHASE_PEDESTRIAN;
            phase_remaining = pedestrian_walk_time(pedestrian_serving);
        } else {
            phase = PHASE_GREEN;
            phase_remaining = green_time[active_lane];
        }
        set_traffic_lights();
    }
    update_traffic_display();
    lcd_dirty = 1U;
}
int main(void)
{
    gpio_init();
    if (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) ||
        ((RCC->CR & RCC_CR_HSIDIV) != RCC_CR_HSIDIV_1) ||
        ((RCC->CDCFGR1 & RCC_CDCFGR1_CDCPRE) != RCC_CDCFGR1_CDCPRE_DIV1) ||
        ((RCC->CDCFGR1 & RCC_CDCFGR1_HPRE) != RCC_CDCFGR1_HPRE_DIV1))
        fail_stop(1U);
    NVIC_SetPriority(SysTick_IRQn, 0U);
    SysTick->LOAD = (CPU_CLOCK_HZ / 1000U) - 1U;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
    if (!adc_init()) fail_stop(2U);
    if (!update_potentiometers()) fail_stop(3U);
    latch_cycle_times();
    active_lane = 0U;
    phase = PHASE_GREEN;
    phase_remaining = green_time[0];
    set_traffic_lights();
    lcd_init();
    lcd_set_cursor(0, 0);
    lcd_print("STM32H7 Traffic");
    delay_ms(1000U);
    update_traffic_display();
    update_lcd_display();
    uint32_t last_adc_update = system_ms;
    uint32_t last_traffic_update = system_ms;
    lcd_dirty = 0U;
    inputs_irq_init(); /* Enable only after timer, ADC and LCD are ready. */
    for (;;) {
        service_inputs(&last_traffic_update);
        uint32_t now = system_ms;
        if ((uint32_t)(now - last_adc_update) >= ADC_UPDATE_MS) {
            last_adc_update = now;
            if (!update_potentiometers()) fail_stop(3U);
        }
        service_inputs(&last_traffic_update);
        now = system_ms;
        if (emergency_active) {
            last_traffic_update = now; /* No backlog when emergency clears. */
        } else {
            while ((uint32_t)(now - last_traffic_update) >= 1000U) {
                last_traffic_update += 1000U;
                traffic_tick();
            }
        }
        if (lcd_dirty) {
            lcd_dirty = 0U;
            update_lcd_display();
        }
        __WFI();
    }
}
