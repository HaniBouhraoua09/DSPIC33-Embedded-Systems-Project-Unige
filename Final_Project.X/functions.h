/*
 * Embedded Systems 
 * Group 12 - Members: Hani Bouhraoua 8314923
 *                     Rodriguez Ruben 9271614
 */

#ifndef FUNCTIONS_H
#define FUNCTIONS_H

#include <xc.h>
#include <stdbool.h>
#include <math.h>

/// ===========================================================================
/// Project firmware ? autonomous buggy controller.
///   1/ Timer primitives + 500 Hz scheduler + heartbeat LED.
///   2/ Lights, buttons (polled + debounced), 3-state FSM skeleton.
///   3/ Motor PWM ? OC1..OC4 @ 10 kHz, signed left/right percentages.
///   4/ ADC ? battery (1 Hz) + IR distance (500 Hz) + Moving?OA transition.
///   5/ UART + circular buffers + parser + telemetry.
///   6/ SPI + BMX055 IMU (accel + mag) + tilt-compensated roll/pitch/yaw.
///   7/ Obstacle Avoidance sub-FSM (rotate-CW ? forward ? rotate-CCW ? check).
/// ===========================================================================

/// --- Constants ------------------------------------------------------------
#define TIMER1 1
#define TIMER2 2
#define PI_F   3.14159265358979f

/// --- Output pin aliases (write through LAT) -------------------------------
#define LIGHT_LEFT   LATBbits.LATB8
#define LIGHT_RIGHT  LATFbits.LATF1
#define LIGHT_BRAKE  LATFbits.LATF0
#define LIGHT_LOW    LATGbits.LATG1
#define LIGHT_BEAM   LATAbits.LATA7
#define LED_A0       LATAbits.LATA0
#define IR_ENABLE    LATBbits.LATB9

/// --- Input pin aliases (read through PORT) --------------------------------
#define BUTTON_RE8   PORTEbits.RE8
#define BUTTON_RE9   PORTEbits.RE9

/// --- Motor duty-cycle register aliases ------------------------------------
#define LEFT_BACK_OCR   OC1R
#define LEFT_FWD_OCR    OC2R
#define RIGHT_BACK_OCR  OC3R
#define RIGHT_FWD_OCR   OC4R

/// PWM period in Fcy ticks. OC clock = Fcy = 72 MHz; for 10 kHz:
///   period = 72e6 / 10e3 = 7200 ? also the 100 % duty point.
#define PWM_PERIOD_COUNTS 7200

/// --- ADC ------------------------------------------------------------------
#define OBSTACLE_THRESHOLD_CM 20
#define ADC_CH_BATTERY 11
#define ADC_CH_IR      14

/// --- BMX055 chip-select lines (9DOF 3 Click on Mikrobus 1) ----------------
#define ACC_CS  LATBbits.LATB3
#define GYR_CS  LATBbits.LATB4
#define MAG_CS  LATDbits.LATD6

/// --- BMX055 accelerometer register map ------------------------------------
#define ACC_REG_RANGE   0x0F
#define ACC_REG_BW      0x10
#define ACC_REG_X_LSB   0x02
#define ACC_REG_X_MSB   0x03
#define ACC_REG_Y_LSB   0x04
#define ACC_REG_Y_MSB   0x05
#define ACC_REG_Z_LSB   0x06
#define ACC_REG_Z_MSB   0x07

/// --- BMX055 magnetometer register map -------------------------------------
#define MAG_REG_POWER   0x4B
#define MAG_REG_OPMODE  0x4C
#define MAG_REG_X_LSB   0x42
#define MAG_REG_X_MSB   0x43
#define MAG_REG_Y_LSB   0x44
#define MAG_REG_Y_MSB   0x45
#define MAG_REG_Z_LSB   0x46
#define MAG_REG_Z_MSB   0x47

/// --- UART -----------------------------------------------------------------
/// 115200 baud at Fcy = 72 MHz, BRGH = 0:
///   U1BRG = Fcy / (16 * baud) - 1 = 72e6 / (16 * 115200) - 1 = 38   (~0.16% error)
#define UART_BRG_115200 38

#define CB_TX_SIZE  128                            /// worst-case ~61 B per tick × 2× margin
#define CB_RX_SIZE   64                            /// 23 B can arrive per 2 ms × 2.8× margin
#define CB_CAPACITY CB_TX_SIZE                     /// storage sized to the larger

/// --- OA sub-FSM tuning ----------------------------------------------------
/// Times are 500 Hz ticks (1 tick = 2 ms).
#define OA_ROTATE_TICKS    135                     /// ~270 ms ? ~90° at OA_YAWRATE 80
#define OA_FORWARD_TICKS  1000                     /// 2 s ? spec
#define OA_YAWRATE          80                     /// above friction floor, below saturation
#define OA_SPEED            50                     /// moderate forward speed
#define OA_MAX_ATTEMPTS      3                     /// spec ? retries before HALTED

/// --- Types ----------------------------------------------------------------

typedef enum {
    STATE_HALTED = 0,
    STATE_MOVING = 1,
    STATE_OA     = 2
} robot_state_t;

typedef struct {
    unsigned char re8_pressed;
    unsigned char re9_pressed;
} button_events_t;

typedef struct {
    unsigned char data[CB_CAPACITY];
    unsigned int  head;
    unsigned int  tail;
    unsigned int  count;
    unsigned int  capacity;
} circular_buffer_t;

typedef enum {
    PARSE_IDLE    = 0,
    PARSE_TYPE    = 1,
    PARSE_PAYLOAD = 2
} parse_state_t;

typedef enum {
    OA_PHASE_ROTATE_CW  = 0,
    OA_PHASE_FORWARD    = 1,
    OA_PHASE_ROTATE_CCW = 2,
    OA_PHASE_CHECK      = 3
} oa_phase_t;

/// --- Timer primitives -----------------------------------------------------
void tmr_setup_period(int timer, int ms);
int  tmr_wait_period(int timer);
void tmr_wait_ms(int timer, int ms);

/// --- Lights ---------------------------------------------------------------
void lights_init(void);
void lights_update(robot_state_t state, unsigned char blink_on);

/// --- Buttons --------------------------------------------------------------
void buttons_init(void);
button_events_t buttons_poll(void);

/// --- Motors ---------------------------------------------------------------
void motors_init(void);
void motors_set(int left_pwm, int right_pwm);
void motors_stop(void);

/// --- ADC + IR sensor ------------------------------------------------------
void  adc_init(void);
void  ir_enable_init(void);
float adc_read_battery_v(void);
int   adc_read_distance_cm(void);

/// --- Circular buffer ------------------------------------------------------
void cb_init(circular_buffer_t *cb, unsigned int capacity);
int  cb_push(circular_buffer_t *cb, unsigned char byte);
int  cb_pop (circular_buffer_t *cb, unsigned char *out);
unsigned int cb_count   (const circular_buffer_t *cb);
unsigned int cb_free    (const circular_buffer_t *cb);
int          cb_is_empty(const circular_buffer_t *cb);
int          cb_is_full (const circular_buffer_t *cb);

/// --- UART -----------------------------------------------------------------
void uart_init(void);
int  uart_tx_push_byte(unsigned char b);
int  uart_tx_push_str (const char *s);
void uart_get_occupancy(unsigned int *tx_count, unsigned int *rx_count);

/// --- Parser ---------------------------------------------------------------
void parser_init(void);
int  parser_run(int *out_speed, int *out_yawrate);

/// --- Telemetry ------------------------------------------------------------
void telemetry_send_mbatt (float v_batt);
void telemetry_send_mdist (int distance_cm);
void telemetry_send_mangle(int roll, int pitch, int yaw);
void telemetry_send_mbuf  (void);

/// --- SPI + IMU ------------------------------------------------------------
void spi_imu_init(void);
void bmx055_acc_init(void);
void bmx055_mag_init(void);
void bmx055_acc_read(int *ax, int *ay, int *az);
void bmx055_mag_read(int *mx, int *my, int *mz);

void compute_angles(int ax, int ay, int az,
                    int mx, int my, int mz,
                    int *roll_deg, int *pitch_deg, int *yaw_deg);

/// --- OA sub-FSM -----------------------------------------------------------
void          oa_enter(void);
robot_state_t oa_update(int distance_cm, int *left_pwm, int *right_pwm);

#endif 