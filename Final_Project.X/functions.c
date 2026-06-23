/*
 * Embedded Systems 
 * Group 12 - Members: Hani Bouhraoua 8314923
 *                     Rodriguez Ruben 9271614
 */

#include "functions.h"
#include <stdio.h>

/// ===========================================================================
/// Timer primitives
/// ===========================================================================

/// 1/ Stop the timer while configuring.
/// 2/ Reset the counter so the first period starts clean.
/// 3/ Prescaler 1:8 ? counter rate = Fcy / 8 = 9 000 000 ticks/s.
///    PR = (ms / 1000) * 9 000 000 - 1.
///    Example: ms = 2 ? PR = 17999 ? exact 500 Hz tick.
/// 4/ Clear the period flag and start the timer.
void tmr_setup_period(int timer, int ms) {
    switch (timer) {
        case TIMER1:
            T1CONbits.TON   = 0;
            TMR1            = 0;
            T1CONbits.TCKPS = 0b01;
            PR1             = (unsigned int)((ms / 1000.0) * 9000000.0 - 1.0);
            IFS0bits.T1IF   = 0;
            T1CONbits.TON   = 1;
            break;

        case TIMER2:
            T2CONbits.TON   = 0;
            TMR2            = 0;
            T2CONbits.TCKPS = 0b01;
            PR2             = (unsigned int)((ms / 1000.0) * 9000000.0 - 1.0);
            IFS0bits.T2IF   = 0;
            T2CONbits.TON   = 1;
            break;
    }
}

/// 1/ Read the flag BEFORE spinning ? if it was already set, main was late.
/// 2/ Spin until the flag is set (next period boundary).
/// 3/ Clear the flag for the next round.
/// 4/ Return overrun status so the scheduler can flag missed deadlines later.
int tmr_wait_period(int timer) {
    int overrun = 0;
    switch (timer) {
        case TIMER1:
            overrun = IFS0bits.T1IF;
            while (IFS0bits.T1IF == 0) { /* idle */ }
            IFS0bits.T1IF = 0;
            break;
        case TIMER2:
            overrun = IFS0bits.T2IF;
            while (IFS0bits.T2IF == 0) { /* idle */ }
            IFS0bits.T2IF = 0;
            break;
    }
    return overrun;
}

/// Blocking ms-delay. Startup use only ? main loop hasn't taken over TIMER2.
void tmr_wait_ms(int timer, int ms) {
    tmr_setup_period(timer, ms);
    tmr_wait_period(timer);
}

/// ===========================================================================
/// Lights
/// ===========================================================================

/// 1/ All light pins as digital outputs (TRIS = 0).
/// 2/ All lights off ? known starting state.
void lights_init(void) {
    TRISBbits.TRISB8 = 0;
    TRISFbits.TRISF1 = 0;
    TRISFbits.TRISF0 = 0;
    TRISGbits.TRISG1 = 0;
    TRISAbits.TRISA7 = 0;
    TRISAbits.TRISA0 = 0;

    LIGHT_LEFT  = 0;
    LIGHT_RIGHT = 0;
    LIGHT_BRAKE = 0;
    LIGHT_LOW   = 0;
    LIGHT_BEAM  = 0;
    LED_A0      = 0;
}

/// Per-state light table (matches spec):
///   Halted : both blinkers blink at 1 Hz, low intensity off
///   Moving : both blinkers off, low intensity on
///   OA     : right blinker blinks, left off, low intensity on
void lights_update(robot_state_t state, unsigned char blink_on) {
    switch (state) {
        case STATE_HALTED:
            LIGHT_LEFT  = blink_on;
            LIGHT_RIGHT = blink_on;
            LIGHT_LOW   = 0;
            break;
        case STATE_MOVING:
            LIGHT_LEFT  = 0;
            LIGHT_RIGHT = 0;
            LIGHT_LOW   = 1;
            break;
        case STATE_OA:
            LIGHT_LEFT  = 0;
            LIGHT_RIGHT = blink_on;
            LIGHT_LOW   = 1;
            break;
    }
}

/// ===========================================================================
/// Buttons (polled + debounced)
/// ===========================================================================

void buttons_init(void) {
    /// RE8/RE9 double as AN20/AN21. ANSEL defaults to analog after reset,
    /// which disables the digital input buffer. Force digital.
    ANSELEbits.ANSE8 = 0;
    ANSELEbits.ANSE9 = 0;
    TRISEbits.TRISE8 = 1;
    TRISEbits.TRISE9 = 1;
}

/// Software debounce, called once per 500 Hz tick.
///
/// 1/ Read the raw pin every 2 ms tick.
/// 2/ A press is the rising edge: prev = 0 AND current = 1.
///    Note: Clicker 2 buttons are active-low ? idle = 1, pressed = 0.
///    Our edge condition still fires once per press-release cycle.
/// 3/ After a detected press, freeze the button for DEBOUNCE_TICKS ticks
///    so mechanical bounce cannot register as a second press.
///
/// 15 ticks * 2 ms = 30 ms lockout: > bounce (~20 ms), << reaction (~200 ms).
#define DEBOUNCE_TICKS 15

button_events_t buttons_poll(void) {
    /// Active-low idle state = 1 ? init to 1 to avoid a phantom rising-edge
    /// on the very first poll.
    static unsigned char re8_prev    = 1;
    static unsigned char re9_prev    = 1;
    static unsigned char re8_lockout = 0;
    static unsigned char re9_lockout = 0;

    button_events_t ev = { 0, 0 };

    unsigned char re8_now = BUTTON_RE8;
    if (re8_lockout > 0) {
        re8_lockout--;
    } else if (re8_prev == 0 && re8_now == 1) {
        ev.re8_pressed = 1;
        re8_lockout    = DEBOUNCE_TICKS;
    }
    re8_prev = re8_now;

    unsigned char re9_now = BUTTON_RE9;
    if (re9_lockout > 0) {
        re9_lockout--;
    } else if (re9_prev == 0 && re9_now == 1) {
        ev.re9_pressed = 1;
        re9_lockout    = DEBOUNCE_TICKS;
    }
    re9_prev = re9_now;

    return ev;
}

/// ===========================================================================
/// Motor PWM (OC1..OC4 @ 10 kHz, self-clocked from Fcy)
/// ===========================================================================

/// 1/ Clear all OC config to a known state.
/// 2/ OCTSEL = 0b111 ? clock from Fcy directly; no timer consumed.
/// 3/ OCM    = 0b110 ? Edge-Aligned PWM.
/// 4/ SYNCSEL = 0x1F ? no external sync; each OC paces itself.
/// 5/ PPS: route OC1..OC4 to RD1..RD4.
/// 6/ Period in OCxRS = PWM_PERIOD_COUNTS ? 10 kHz waveform.
/// 7/ Initial duty = 0 (all motors stopped at boot).
void motors_init(void) {
    OC1CON1 = 0; OC1CON2 = 0;
    OC2CON1 = 0; OC2CON2 = 0;
    OC3CON1 = 0; OC3CON2 = 0;
    OC4CON1 = 0; OC4CON2 = 0;

    OC1CON1bits.OCTSEL = 0b111;
    OC2CON1bits.OCTSEL = 0b111;
    OC3CON1bits.OCTSEL = 0b111;
    OC4CON1bits.OCTSEL = 0b111;

    OC1CON1bits.OCM = 0b110;
    OC2CON1bits.OCM = 0b110;
    OC3CON1bits.OCM = 0b110;
    OC4CON1bits.OCM = 0b110;

    OC1CON2bits.SYNCSEL = 0x1F;
    OC2CON2bits.SYNCSEL = 0x1F;
    OC3CON2bits.SYNCSEL = 0x1F;
    OC4CON2bits.SYNCSEL = 0x1F;

    RPOR0bits.RP65R = 0b010000;
    RPOR1bits.RP66R = 0b010001;
    RPOR1bits.RP67R = 0b010010;
    RPOR2bits.RP68R = 0b010011;

    OC1RS = OC2RS = OC3RS = OC4RS = PWM_PERIOD_COUNTS;
    motors_stop();
}

/// Map signed [-100,+100] left/right percentages onto the four motor pins.
///
/// 1/ Saturate to ±100 (defensive on bad inputs).
/// 2/ Take magnitude ? sign decides which pin is driven.
/// 3/ Scale: OCxR = |pwm| * 7200 / 100 = |pwm| * 72.
/// 4/ Route by sign per the spec table; unused pin per side stays at 0.
void motors_set(int left_pwm, int right_pwm) {
    if (left_pwm  >  100) left_pwm  =  100;
    if (left_pwm  < -100) left_pwm  = -100;
    if (right_pwm >  100) right_pwm =  100;
    if (right_pwm < -100) right_pwm = -100;

    int left_duty  = (left_pwm  >= 0 ?  left_pwm  : -left_pwm ) * 72;
    int right_duty = (right_pwm >= 0 ?  right_pwm : -right_pwm) * 72;

    if (left_pwm >= 0) {
        LEFT_BACK_OCR = 0;
        LEFT_FWD_OCR  = left_duty;
    } else {
        LEFT_BACK_OCR = left_duty;
        LEFT_FWD_OCR  = 0;
    }

    if (right_pwm >= 0) {
        RIGHT_BACK_OCR = 0;
        RIGHT_FWD_OCR  = right_duty;
    } else {
        RIGHT_BACK_OCR = right_duty;
        RIGHT_FWD_OCR  = 0;
    }
}

void motors_stop(void) {
    LEFT_FWD_OCR   = 0;
    LEFT_BACK_OCR  = 0;
    RIGHT_FWD_OCR  = 0;
    RIGHT_BACK_OCR = 0;
}

/// ===========================================================================
/// ADC: battery (AN11) + IR (AN14)
/// ===========================================================================

/// 1/ AN11 (RB11) and AN14 (RB14): force analog, set as inputs.
/// 2/ ADC1:
///       AD12B = 0   ? 10-bit
///       FORM  = 0   ? unsigned integer
///       SSRC  = 7   ? auto-convert after sample window
///       ASAM  = 0   ? manual sample start (SAMP bit)
///       ADCS  = 8   ? Tad ? 125 ns (above the 75 ns minimum)
///       SAMC  = 16  ? ~2 µs sampling window (settles the high-Z partitioner)
/// 3/ Enable.
void adc_init(void) {
    ANSELBbits.ANSB11 = 1;
    ANSELBbits.ANSB14 = 1;
    TRISBbits.TRISB11 = 1;
    TRISBbits.TRISB14 = 1;

    AD1CON1bits.ADON = 0;
    AD1CON1 = 0;
    AD1CON2 = 0;
    AD1CON3 = 0;
    AD1CON4 = 0;

    AD1CON1bits.AD12B = 0;
    AD1CON1bits.FORM  = 0;
    AD1CON1bits.SSRC  = 7;
    AD1CON1bits.ASAM  = 0;

    AD1CON3bits.ADCS = 8;
    AD1CON3bits.SAMC = 16;

    AD1CON1bits.ADON = 1;
}

/// Sample one channel and return the raw 10-bit code.
/// 1/ Set the channel mux.
/// 2/ Start sampling (SAMP = 1).
/// 3/ SSRC = 7 auto-clears SAMP after sample window and starts conversion.
/// 4/ Wait DONE; read ADC1BUF0.
static unsigned int adc_sample(int channel) {
    AD1CHS0bits.CH0SA = channel;
    AD1CON1bits.SAMP  = 1;
    while (!AD1CON1bits.DONE) { /* idle */ }
    AD1CON1bits.DONE  = 0;
    return ADC1BUF0;
}

/// V_bat = code * (3.3 / 1023) * 3   (partitioner ×3 inversion).
float adc_read_battery_v(void) {
    unsigned int code = adc_sample(ADC_CH_BATTERY);
    return (float)code * 9.9f / 1023.0f;
}

/// 4th-order polynomial fit of d-vs-V on the Sharp module.
/// Returns metres ? cm. Coefficients carried over from prior calibration on
/// the same physical sensor.
int adc_read_distance_cm(void) {
    unsigned int code = adc_sample(ADC_CH_IR);
    float x = (float)code * 3.3f / 1023.0f;

    float d_m = 2.34f
              - 4.74f * x
              + 4.06f * x * x
              - 1.60f * x * x * x
              + 0.24f * x * x * x * x;

    int d_cm = (int)(d_m * 100.0f);
    if (d_cm < 0)   d_cm = 0;
    if (d_cm > 150) d_cm = 150;
    return d_cm;
}

/// IR enable: RB9 high powers the Sharp module. Digital-only pin ? no ANSEL.
void ir_enable_init(void) {
    TRISBbits.TRISB9 = 0;
    IR_ENABLE = 1;
}

/// ===========================================================================
/// Circular buffer
/// ===========================================================================

void cb_init(circular_buffer_t *cb, unsigned int capacity) {
    cb->head     = 0;
    cb->tail     = 0;
    cb->count    = 0;
    cb->capacity = capacity;
}

int cb_push(circular_buffer_t *cb, unsigned char byte) {
    if (cb->count >= cb->capacity) return 0;
    cb->data[cb->head] = byte;
    cb->head = (cb->head + 1) % cb->capacity;
    cb->count++;
    return 1;
}

int cb_pop(circular_buffer_t *cb, unsigned char *out) {
    if (cb->count == 0) return 0;
    *out = cb->data[cb->tail];
    cb->tail = (cb->tail + 1) % cb->capacity;
    cb->count--;
    return 1;
}

unsigned int cb_count   (const circular_buffer_t *cb) { return cb->count; }
unsigned int cb_free    (const circular_buffer_t *cb) { return cb->capacity - cb->count; }
int          cb_is_empty(const circular_buffer_t *cb) { return cb->count == 0; }
int          cb_is_full (const circular_buffer_t *cb) { return cb->count >= cb->capacity; }

/// ===========================================================================
/// UART1 subsystem
/// ===========================================================================

/// File-scope buffers. Marked static so nothing outside this file can name
/// them ? the ISRs and helpers below are the only legitimate consumers.
static volatile circular_buffer_t uart_tx_cb;
static volatile circular_buffer_t uart_rx_cb;

/// 1/ Init buffers to their per-instance capacities.
/// 2/ PPS remap: U1TX ? RP64 (RD0), U1RX ? RPI75 (RD11).
/// 3/ Baud: BRGH = 0, U1BRG = 38 ? 115200 baud (~0.16% error).
/// 4/ Enable module, then TX (order matters per dsPIC reference manual).
/// 5/ RX IRQ on every byte; TX IRQ when hardware FIFO has room.
/// 6/ Clear pending flags, enable both vectors.
void uart_init(void) {
    cb_init((circular_buffer_t *)&uart_tx_cb, CB_TX_SIZE);
    cb_init((circular_buffer_t *)&uart_rx_cb, CB_RX_SIZE);

    RPOR0bits.RP64R   = 0b000001;
    RPINR18bits.U1RXR = 75;

    U1MODE = 0;
    U1STA  = 0;
    U1BRG  = UART_BRG_115200;

    U1MODEbits.UARTEN = 1;
    U1STAbits.UTXEN   = 1;

    U1STAbits.URXISEL  = 0b00;
    U1STAbits.UTXISEL0 = 0;
    U1STAbits.UTXISEL1 = 0;

    IFS0bits.U1RXIF = 0;
    IFS0bits.U1TXIF = 0;
    IEC0bits.U1RXIE = 1;
    IEC0bits.U1TXIE = 1;
}

/// RX ISR ? symmetric FIFO drain. While the hardware has bytes ready,
/// move them into the SW RX buffer. Overrun bit cleared if it ever fires.
void __attribute__((interrupt, auto_psv)) _U1RXInterrupt(void) {
    IFS0bits.U1RXIF = 0;
    while (U1STAbits.URXDA) {
        unsigned char b = U1RXREG;
        cb_push((circular_buffer_t *)&uart_rx_cb, b);
    }
    if (U1STAbits.OERR) U1STAbits.OERR = 0;
}

/// TX ISR ? symmetric FIFO fill. While the hardware has room AND we have
/// bytes queued, copy across. Returns and goes idle when SW empty.
void __attribute__((interrupt, auto_psv)) _U1TXInterrupt(void) {
    IFS0bits.U1TXIF = 0;
    unsigned char b;
    while (!U1STAbits.UTXBF && cb_pop((circular_buffer_t *)&uart_tx_cb, &b)) {
        U1TXREG = b;
    }
}
/// Main-side TX entry point.
/// 1/ IRQ-off around the push to prevent main vs ISR racing on count/head.
/// 2/ If FIFO has room and we just queued data, raise U1TXIF manually so
///    the ISR runs once and starts draining (it normally fires only on
///    FIFO transitions ? without this kick the first byte never goes out).
int uart_tx_push_byte(unsigned char b) {
    IEC0bits.U1TXIE = 0;
    int ok = cb_push((circular_buffer_t *)&uart_tx_cb, b);
    IEC0bits.U1TXIE = 1;

    if (ok && !U1STAbits.UTXBF) IFS0bits.U1TXIF = 1;
    return ok;
}

int uart_tx_push_str(const char *s) {
    int all_ok = 1;
    while (*s) {
        if (!uart_tx_push_byte((unsigned char)*s)) all_ok = 0;
        s++;
    }
    return all_ok;
}

/// Atomic snapshot of both buffer counts (for $MBUF).
void uart_get_occupancy(unsigned int *tx_count, unsigned int *rx_count) {
    IEC0bits.U1TXIE = 0;
    IEC0bits.U1RXIE = 0;
    *tx_count = uart_tx_cb.count;
    *rx_count = uart_rx_cb.count;
    IEC0bits.U1RXIE = 1;
    IEC0bits.U1TXIE = 1;
}

/// ===========================================================================
/// $PCREF parser ? runs once per 500 Hz tick
/// ===========================================================================

static parse_state_t parse_state;
static char          parse_type[8];
static unsigned int  parse_type_idx;
static char          parse_payload[32];
static unsigned int  parse_payload_idx;

void parser_init(void) {
    parse_state       = PARSE_IDLE;
    parse_type_idx    = 0;
    parse_payload_idx = 0;
}

/// Walk the payload "speed,yawrate" string into two integers.
static int parse_pcref_payload(int *speed, int *yawrate) {
    int i = 0, sign = 1, val = 0, got_speed = 0;
    while (i < (int)parse_payload_idx) {
        char c = parse_payload[i];
        if (c == '-') {
            sign = -1;
        } else if (c >= '0' && c <= '9') {
            val = val * 10 + (c - '0');
        } else if (c == ',') {
            *speed = sign * val;
            got_speed = 1;
            sign = 1; val = 0;
        }
        i++;
    }
    if (!got_speed) return 0;
    *yawrate = sign * val;
    return 1;
}

/// 1/ Drain RX byte-by-byte with brief IRQ-off around the count check.
/// 2/ State machine: IDLE ? on '$' ? TYPE ? on ',' ? PAYLOAD ? on '*' ? dispatch.
/// 3/ Return 1 only if a complete, valid $PCREF was decoded this call.
int parser_run(int *out_speed, int *out_yawrate) {
    unsigned char b;
    int got_pcref = 0;

    while (1) {
        IEC0bits.U1RXIE = 0;
        int has = cb_pop((circular_buffer_t *)&uart_rx_cb, &b);
        IEC0bits.U1RXIE = 1;
        if (!has) break;

        if (b == '$') {
            parse_state       = PARSE_TYPE;
            parse_type_idx    = 0;
            parse_payload_idx = 0;
            continue;
        }

        switch (parse_state) {
            case PARSE_IDLE:
                break;

            case PARSE_TYPE:
                if (b == ',') {
                    if (parse_type_idx < sizeof(parse_type) - 1)
                        parse_type[parse_type_idx] = '\0';
                    parse_state = PARSE_PAYLOAD;
                } else if (parse_type_idx < sizeof(parse_type) - 1) {
                    parse_type[parse_type_idx++] = b;
                } else {
                    parse_state = PARSE_IDLE;
                }
                break;

            case PARSE_PAYLOAD:
                if (b == '*') {
                    parse_payload[parse_payload_idx] = '\0';
                    parse_type[parse_type_idx]       = '\0';
                    if (parse_type[0]=='P' && parse_type[1]=='C' &&
                        parse_type[2]=='R' && parse_type[3]=='E' &&
                        parse_type[4]=='F' && parse_type[5]=='\0') {
                        int s, y;
                        if (parse_pcref_payload(&s, &y)) {
                            *out_speed   = s;
                            *out_yawrate = y;
                            got_pcref    = 1;
                        }
                    }
                    parse_state = PARSE_IDLE;
                } else if (parse_payload_idx < sizeof(parse_payload) - 1) {
                    parse_payload[parse_payload_idx++] = b;
                } else {
                    parse_state = PARSE_IDLE;
                }
                break;
        }
    }
    return got_pcref;
}

/// ===========================================================================
/// Telemetry emitters
/// ===========================================================================
/// Each buffer is sized to its worst-case sprintf output + margin.
/// sprintf does NOT bound-check; constants must cover every possible string.

void telemetry_send_mbatt(float v_batt) {
    char buf[24];
    sprintf(buf, "$MBATT,%.2f*\r\n", (double)v_batt);
    uart_tx_push_str(buf);
}

void telemetry_send_mdist(int distance_cm) {
    char buf[20];
    sprintf(buf, "$MDIST,%d*\r\n", distance_cm);
    uart_tx_push_str(buf);
}

void telemetry_send_mangle(int roll, int pitch, int yaw) {
    char buf[32];
    sprintf(buf, "$MANGLE,%d,%d,%d*\r\n", roll, pitch, yaw);
    uart_tx_push_str(buf);
}

void telemetry_send_mbuf(void) {
    unsigned int tx_n, rx_n;
    uart_get_occupancy(&tx_n, &rx_n);
    char buf[24];
    sprintf(buf, "$MBUF,%u,%u*\r\n", tx_n, rx_n);
    uart_tx_push_str(buf);
}

/// ===========================================================================
/// SPI1 bus + BMX055 IMU
/// ===========================================================================

/// Identifies which BMX055 chip we're addressing ? avoids taking the address
/// of a 1-bit LAT field (illegal in C).
typedef enum {
    BMX_ACC = 0,
    BMX_MAG = 1
} bmx_device_t;

/// 1/ SPI1: master, 8-bit, Mode 3 (CKP=1, CKE=0). BMX055 accepts modes 0/3;
///    Mode 3 matches the previous-year working setup on this hardware.
/// 2/ Prescalers: PPRE = 00 (64:1), SPRE = 011 (5:1) ? SCK = 72 MHz / 320
///    ? 225 kHz. Well under BMX055's 10 MHz limit; plenty fast at 10 Hz reads.
/// 3/ PPS (fixed by the Mikrobus 1 socket wiring):
///       MISO ? RPI17 (RA1)   MOSI ? RP109 (RF13)   SCK ? RP108 (RF12)
/// 4/ RB3 (ACC_CS) defaults analog (AN5) ? force digital.
///    RA1, RB4, RD6 are digital-only on this device ? no ANSEL bits exist.
/// 5/ Pin directions.
/// 6/ All three CS lines as outputs, idle HIGH (chips deselected at boot).
/// 7/ Enable SPI module.
void spi_imu_init(void) {
    SPI1CON1 = 0;
    SPI1CON2 = 0;
    SPI1STAT = 0;

    SPI1CON1bits.MSTEN  = 1;
    SPI1CON1bits.MODE16 = 0;
    SPI1CON1bits.CKP    = 1;
    SPI1CON1bits.CKE    = 0;
    SPI1CON1bits.PPRE   = 0b00;
    SPI1CON1bits.SPRE   = 0b011;

    ANSELBbits.ANSB3 = 0;

    RPINR20bits.SDI1R = 0b0010001;
    RPOR12bits.RP109R = 0b000101;
    RPOR11bits.RP108R = 0b000110;

    TRISAbits.TRISA1  = 1;
    TRISFbits.TRISF12 = 0;
    TRISFbits.TRISF13 = 0;

    TRISBbits.TRISB3 = 0;
    TRISBbits.TRISB4 = 0;
    TRISDbits.TRISD6 = 0;
    ACC_CS = 1;
    GYR_CS = 1;
    MAG_CS = 1;

    SPI1STATbits.SPIEN = 1;
}

/// One byte across the bus. In master mode we always read SPI1BUF
/// after writing it, even if we discard the result, to clear SPIRBF.
static unsigned char spi1_xfer(unsigned char b) {
    SPI1BUF = b;
    while (!SPI1STATbits.SPIRBF) { /* idle */ }
    return SPI1BUF;
}

/// Pull the right CS line low/high based on the device argument.
static void bmx_cs(bmx_device_t dev, int level) {
    if (dev == BMX_ACC) ACC_CS = level;
    else                MAG_CS = level;
}

/// Write one BMX055 register: CS low ? addr (MSB=0 = write) ? data ? CS high.
static void bmx_write(bmx_device_t dev, unsigned char addr, unsigned char val) {
    bmx_cs(dev, 0);
    spi1_xfer(addr & 0x7F);
    spi1_xfer(val);
    bmx_cs(dev, 1);
}

/// Read one BMX055 register: CS low ? addr (MSB=1 = read) ? dummy ? CS high.
static unsigned char bmx_read(bmx_device_t dev, unsigned char addr) {
    bmx_cs(dev, 0);
    spi1_xfer(addr | 0x80);
    unsigned char r = spi1_xfer(0x00);
    bmx_cs(dev, 1);
    return r;
}

/// 1/ Range ±2g ? highest sensitivity for tilt measurement (? 1 g per axis).
/// 2/ Bandwidth 62.5 Hz ? low-pass filters vibration above our 10 Hz rate.
/// 3/ Power-mode register defaults to "normal" after reset.
void bmx055_acc_init(void) {
    bmx_write(BMX_ACC, ACC_REG_RANGE, 0x03);
    bmx_write(BMX_ACC, ACC_REG_BW,    0x0B);
}

/// BMX055 accel data: 12-bit signed, LEFT-justified across (MSB, LSB).
/// LSB bits 7..4 = data<3:0>, bits 3..0 = status. Mask the low nibble.
/// Combined int16 has the sign bit in position 15. Divide by 16 to
/// scale back to a proper 12-bit signed integer.
static int acc_axis(unsigned char lsb_reg, unsigned char msb_reg) {
    int lsb = bmx_read(BMX_ACC, lsb_reg) & 0xF0;
    int msb = bmx_read(BMX_ACC, msb_reg);
    int raw = (int)((msb << 8) | lsb);
    if (raw & 0x8000) raw -= 0x10000;
    return raw / 16;
}

void bmx055_acc_read(int *ax, int *ay, int *az) {
    *ax = acc_axis(ACC_REG_X_LSB, ACC_REG_X_MSB);
    *ay = acc_axis(ACC_REG_Y_LSB, ACC_REG_Y_MSB);
    *az = acc_axis(ACC_REG_Z_LSB, ACC_REG_Z_MSB);
}

/// 1/ Wake from POR suspend: write 0x01 to POWER register.
/// 2/ Wait 2 ms for the LDO to stabilise.
/// 3/ Normal active mode: write 0x00 to OPMODE register.
void bmx055_mag_init(void) {
    bmx_write(BMX_MAG, MAG_REG_POWER,  0x01);
    tmr_wait_ms(TIMER2, 2);
    bmx_write(BMX_MAG, MAG_REG_OPMODE, 0x00);
}

/// BMX055 mag X/Y: 13-bit signed, LEFT-justified.
/// LSB bits 7..3 = data<4:0>, bits 2..0 = status. Mask 0xF8, combine, /8.
/// (Z is 15-bit but only ratios matter for tilt-compensated yaw; same code
/// path is fine.)
static int mag_axis(unsigned char lsb_reg, unsigned char msb_reg) {
    int lsb = bmx_read(BMX_MAG, lsb_reg) & 0xF8;
    int msb = bmx_read(BMX_MAG, msb_reg);
    int raw = (int)((msb << 8) | lsb);
    if (raw & 0x8000) raw -= 0x10000;
    return raw / 8;
}

void bmx055_mag_read(int *mx, int *my, int *mz) {
    *mx = mag_axis(MAG_REG_X_LSB, MAG_REG_X_MSB);
    *my = mag_axis(MAG_REG_Y_LSB, MAG_REG_Y_MSB);
    *mz = mag_axis(MAG_REG_Z_LSB, MAG_REG_Z_MSB);
}

/// Tilt-compensated roll/pitch/yaw, all in integer degrees.
/// 1/ Roll  = atan2(ay, az).
/// 2/ Pitch = atan2(-ax, sqrt(ay² + az²)).
/// 3/ Rotate mag reading into the horizontal plane with (roll, pitch).
/// 4/ Yaw = atan2(-m_y_h, m_x_h).
///
/// Axis raw units don't matter ? atan2 only uses ratios. So no calibration
/// is required for the angle output to be physically correct (up to a fixed
/// frame-of-reference rotation set by the chip's mounting).
void compute_angles(int ax, int ay, int az,
                    int mx, int my, int mz,
                    int *roll_deg, int *pitch_deg, int *yaw_deg) {
    float fax = (float)ax, fay = (float)ay, faz = (float)az;
    float fmx = (float)mx, fmy = (float)my, fmz = (float)mz;

    float roll  = atan2f(fay, faz);
    float pitch = atan2f(-fax, sqrtf(fay * fay + faz * faz));

    float sr = sinf(roll),  cr = cosf(roll);
    float sp = sinf(pitch), cp = cosf(pitch);

    float mx_h = fmx * cp + fmz * sp;
    float my_h = fmx * sr * sp + fmy * cr - fmz * sr * cp;
    float yaw  = atan2f(-my_h, mx_h);

    *roll_deg  = (int)(roll  * 180.0f / PI_F);
    *pitch_deg = (int)(pitch * 180.0f / PI_F);
    *yaw_deg   = (int)(yaw   * 180.0f / PI_F);
}

/// ===========================================================================
/// Obstacle Avoidance sub-FSM
/// ===========================================================================

/// File-scope state ? static so nothing outside this file can see it.
/// Represents one piece of internal logic (the OA sub-FSM) and nothing else.
static oa_phase_t   oa_phase;
static unsigned int oa_ticks;                      /// ticks elapsed in current phase
static unsigned int oa_attempts;                   /// how many full sequences tried

void oa_enter(void) {
    oa_phase    = OA_PHASE_ROTATE_CW;
    oa_ticks    = 0;
    oa_attempts = 1;                               /// upcoming attempt is #1
}

/// One tick of the OA sub-FSM.
///
/// 1/ Default: stay in OA, motors silent ? overridden below.
/// 2/ Tick the per-phase counter.
/// 3/ ROTATE_CW: clockwise rotation at OA_YAWRATE for OA_ROTATE_TICKS.
///    Transition to FORWARD when timer expires.
/// 4/ FORWARD: forward at OA_SPEED for OA_FORWARD_TICKS.
///    Abort to HALTED if a new obstacle appears (spec).
/// 5/ ROTATE_CCW: counterclockwise rotation, mirror of phase 1.
/// 6/ CHECK: instantaneous decision. If distance clear ? MOVING.
///    Else, if attempts < OA_MAX_ATTEMPTS ? restart from ROTATE_CW.
///    Else ? HALTED.
robot_state_t oa_update(int distance_cm, int *left_pwm, int *right_pwm) {
    robot_state_t next = STATE_OA;
    *left_pwm  = 0;
    *right_pwm = 0;

    oa_ticks++;

    switch (oa_phase) {
        case OA_PHASE_ROTATE_CW:
            /// Negative yawrate ? clockwise.
            ///   left  = speed - yawrate = 0 - (-OA_YAWRATE) = +OA_YAWRATE
            ///   right = speed + yawrate = 0 + (-OA_YAWRATE) = -OA_YAWRATE
            *left_pwm  =  OA_YAWRATE;
            *right_pwm = -OA_YAWRATE;
            if (oa_ticks >= OA_ROTATE_TICKS) {
                oa_phase = OA_PHASE_FORWARD;
                oa_ticks = 0;
            }
            break;

        case OA_PHASE_FORWARD:
            if (distance_cm < OBSTACLE_THRESHOLD_CM) {
                next = STATE_HALTED;
                *left_pwm  = 0;
                *right_pwm = 0;
                break;
            }
            *left_pwm  = OA_SPEED;
            *right_pwm = OA_SPEED;
            if (oa_ticks >= OA_FORWARD_TICKS) {
                oa_phase = OA_PHASE_ROTATE_CCW;
                oa_ticks = 0;
            }
            break;

        case OA_PHASE_ROTATE_CCW:
            /// Positive yawrate ? counterclockwise ? undoes phase 1.
            *left_pwm  = -OA_YAWRATE;
            *right_pwm =  OA_YAWRATE;
            if (oa_ticks >= OA_ROTATE_TICKS) {
                oa_phase = OA_PHASE_CHECK;
                oa_ticks = 0;
            }
            break;

        case OA_PHASE_CHECK:
            if (distance_cm >= OBSTACLE_THRESHOLD_CM) {
                next = STATE_MOVING;
            } else if (oa_attempts < OA_MAX_ATTEMPTS) {
                oa_attempts++;
                oa_phase = OA_PHASE_ROTATE_CW;
                oa_ticks = 0;
            } else {
                next = STATE_HALTED;
            }
            break;
    }

    return next;
}