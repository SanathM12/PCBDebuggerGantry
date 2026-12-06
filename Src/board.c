#include "board.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "gantry.h"
#include "gantry_config.h"

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "This board layer targets the 16 MHz Arduino Uno R3 (ATmega328P)."
#endif

/* Arduino-format CNC Shield V3 pinout. */
enum
{
    X_STEP = PD2,
    Y_STEP = PD3,
    X_DIR = PD5,
    Y_DIR = PD6,
    DRIVER_ENABLE = PB0,
    X_LIMIT = PB1,
    Y_LIMIT = PB2,
    PROBE_SERVO = PB3, /* D11, OC2A */
    STEP_MASK = _BV(X_STEP) | _BV(Y_STEP),
    DIR_MASK = _BV(X_DIR) | _BV(Y_DIR),
    LIMIT_MASK = _BV(X_LIMIT) | _BV(Y_LIMIT),
    JOYSTICK_X_ADC = 0u,
    JOYSTICK_Y_ADC = 1u,
    JOYSTICK_BUTTON = PC2,
};

#define RX_CAPACITY 64u
#define TIMER_PRESCALER 8UL
#define SERVO_US_PER_COUNT 16u /* Timer2 at F_CPU / 256 */
#define UART_BAUD 115200UL
#define UART_DIVISOR ((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD) - 1UL)

_Static_assert(F_CPU % (TIMER_PRESCALER * GANTRY_TICK_HZ) == 0,
               "Timer1 needs a whole number of clocks per tick");
_Static_assert(GANTRY_PROBE_UP_US / SERVO_US_PER_COUNT <= 255u &&
                   GANTRY_PROBE_DOWN_US / SERVO_US_PER_COUNT <= 255u,
               "Servo pulses must fit Timer2's 8-bit compare register");
_Static_assert(GANTRY_SERVO_FRAME_MS * 1000u > 255u * SERVO_US_PER_COUNT,
               "The servo frame must be longer than the longest pulse");

static volatile uint8_t rx_buffer[RX_CAPACITY];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool rx_lost;

uint8_t board_irq_lock(void)
{
    uint8_t prior = SREG;
    cli();
    return prior;
}

void board_irq_restore(uint8_t prior)
{
    __asm__ volatile("" ::: "memory");
    SREG = prior;
    __asm__ volatile("" ::: "memory");
}

void board_set_steps(uint8_t active_axes)
{
    uint8_t output = 0;
    if (active_axes & AXIS_X)
    {
        output |= _BV(X_STEP);
    }
    if (active_axes & AXIS_Y)
    {
        output |= _BV(Y_STEP);
    }
    PORTD = (PORTD & (uint8_t)~STEP_MASK) | output;
}

void board_servo_pulse(uint16_t pulse_us)
{
    /* Timer2 drives OC2A in hardware, so ISR latency cannot stretch the pulse.
     * Force the pin high, then let the compare match clear it. */
    TCCR2B = 0;
    TCNT2 = 0;
    OCR2A = (uint8_t)(pulse_us / SERVO_US_PER_COUNT);
    TCCR2A = _BV(COM2A1) | _BV(COM2A0); /* set on match */
    TCCR2B = _BV(FOC2A);
    TCCR2A = _BV(COM2A1);               /* clear on match */
    TIFR2 = _BV(OCF2A);
    TCCR2B = _BV(CS22) | _BV(CS21);     /* normal mode, /256 */
}

void board_set_directions(uint8_t positive_axes)
{
    bool x_positive = (positive_axes & AXIS_X) != 0u;
    bool y_positive = (positive_axes & AXIS_Y) != 0u;
    uint8_t output = 0;
    if (x_positive != (bool)GANTRY_X_HOME_DIR_HIGH)
    {
        output |= _BV(X_DIR);
    }
    if (y_positive != (bool)GANTRY_Y_HOME_DIR_HIGH)
    {
        output |= _BV(Y_DIR);
    }
    PORTD = (PORTD & (uint8_t)~DIR_MASK) | output;
}

uint8_t board_active_limits(void)
{
    uint8_t inputs = PINB;
    uint8_t high = ((inputs & _BV(X_LIMIT)) ? AXIS_X : 0u) |
                   ((inputs & _BV(Y_LIMIT)) ? AXIS_Y : 0u);
    /* NC switches open (pin pulled high) when pressed; NO switches close to ground. */
    return GANTRY_LIMIT_NORMALLY_OPEN ? (uint8_t)(high ^ (AXIS_X | AXIS_Y)) : high;
}

void board_enable_motors(bool enable)
{
    if (enable)
    {
        PORTB &= (uint8_t)~_BV(DRIVER_ENABLE);
    }
    else
    {
        PORTB |= _BV(DRIVER_ENABLE);
    }
}

void board_init(void)
{
    cli();
    board_enable_motors(false);
    DDRB = (DDRB & (uint8_t)~LIMIT_MASK) | _BV(DRIVER_ENABLE) | _BV(PROBE_SERVO);
    PORTB |= LIMIT_MASK; /* Pull-ups; a closed switch ties D9/D10 to ground. */
    PORTB &= (uint8_t)~_BV(PROBE_SERVO);
    TCCR2A = 0;
    TCCR2B = 0;
    TIMSK2 = 0;

    board_set_steps(0);
    board_set_directions(0);
    DDRD |= STEP_MASK | DIR_MASK;

    const uint8_t analog_pins = _BV(PC0) | _BV(PC1);
    DDRC &= (uint8_t)~(analog_pins | _BV(JOYSTICK_BUTTON));
    PORTC = (PORTC & (uint8_t)~analog_pins) | _BV(JOYSTICK_BUTTON);
    DIDR0 |= _BV(ADC0D) | _BV(ADC1D);
    ADMUX = _BV(REFS0);                                        /* AVCC reference. */
    ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0); /* 125 kHz */

    UCSR0B = 0;
    UCSR0A = _BV(U2X0);
    UBRR0 = UART_DIVISOR;
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00); /* 8N1 */
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);

    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = F_CPU / (TIMER_PRESCALER * GANTRY_TICK_HZ) - 1UL;
    TIFR1 = _BV(OCF1A);
    TIMSK1 = _BV(OCIE1A);
    TCCR1B = _BV(WGM12) | _BV(CS11); /* CTC, prescaler /8 */
    sei();
}

static uint16_t adc_convert(void)
{
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC))
    {
    }
    return ADC;
}

static uint16_t read_adc(uint8_t channel)
{
    ADMUX = _BV(REFS0) | channel;
    (void)adc_convert(); /* Discard the first result after switching channels. */
    return adc_convert();
}

BoardJoystick board_read_joystick(void)
{
    uint16_t x = read_adc(JOYSTICK_X_ADC);
    uint16_t y = read_adc(JOYSTICK_Y_ADC);
    return (BoardJoystick){
        .x = x,
        .y = y,
        .button_pressed = (PINC & _BV(JOYSTICK_BUTTON)) == 0u,
    };
}

ISR(TIMER1_COMPA_vect)
{
    gantry_tick();
}

ISR(USART_RX_vect)
{
    uint8_t status = UCSR0A;
    uint8_t byte = UDR0; /* Read error flags before consuming this byte. */
    uint8_t next = (rx_head + 1u) % RX_CAPACITY;
    if ((status & (_BV(FE0) | _BV(DOR0) | _BV(UPE0))) || next == rx_tail)
    {
        rx_lost = true;
    }
    else if (!rx_lost)
    {
        rx_buffer[rx_head] = byte;
        rx_head = next;
    }
}

bool board_serial_read(uint8_t *byte)
{
    uint8_t state = board_irq_lock();
    bool ready = !rx_lost && rx_tail != rx_head;
    if (ready)
    {
        *byte = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1u) % RX_CAPACITY;
    }
    board_irq_restore(state);
    return ready;
}

bool board_serial_rx_lost(void)
{
    uint8_t state = board_irq_lock();
    bool lost = rx_lost;
    if (lost)
    {
        rx_tail = rx_head;
        rx_lost = false;
    }
    board_irq_restore(state);
    return lost;
}

void board_serial_write(const char *text)
{
    for (; *text; ++text)
    {
        while (!(UCSR0A & _BV(UDRE0)))
        {
            /* Timer1 and receive interrupts remain enabled. */
        }
        UDR0 = (uint8_t)*text;
    }
}
