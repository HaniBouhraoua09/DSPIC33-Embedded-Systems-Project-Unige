/*
 * Embedded Systems 
 * Group 12 - Members: Hani Bouhraoua 8314923
 *                     Rodriguez Ruben 9271614
 */

#include <xc.h>
#include "functions.h"

int main(void) {

    lights_init();
    buttons_init();
    motors_init();
    adc_init();
    ir_enable_init();
    uart_init();
    parser_init();

    spi_imu_init();
    bmx055_acc_init();
    bmx055_mag_init();

    /// 2/ Main loop ticks every 2 ms ? 500 Hz scheduler base.
    tmr_setup_period(TIMER1, 2);

    /// 3/ Loop-local state ? no globals (matches "minimise globals" feedback).
    robot_state_t state    = STATE_HALTED;
    unsigned int  tick     = 0;
    unsigned char blink_on = 0;
    unsigned char re9_flag = 0;

    int   distance_cm = 150;                       /// init "far" ? no spurious OA
    float battery_v   = 0.0f;
    int   speed_cmd   = 0;                         /// last $PCREF speed
    int   yawrate_cmd = 0;                         /// last $PCREF yawrate

    while (1) {
        /// === Buttons + main FSM transitions =============================
        button_events_t btn = buttons_poll();

        if (btn.re8_pressed) {
            switch (state) {
                case STATE_HALTED: state = STATE_MOVING; break;
                case STATE_MOVING: state = STATE_HALTED; break;
                case STATE_OA:     state = STATE_HALTED; break;
            }
        }
        if (btn.re9_pressed) re9_flag = 1;

        /// === Parse any RX bytes ? runs in every state ===================
        int s, y;
        if (parser_run(&s, &y)) {
            speed_cmd   = s;
            yawrate_cmd = y;
        }

        /// === 500 Hz: IR + Moving?OA transition ==========================
        distance_cm = adc_read_distance_cm();
        if (state == STATE_MOVING && distance_cm < OBSTACLE_THRESHOLD_CM) {
            state = STATE_OA;
            oa_enter();
            motors_stop();
        }

        /// === 1 Hz heartbeat phase =======================================
        tick++;
        if (tick >= 250) {
            tick     = 0;
            blink_on = !blink_on;
            LED_A0   = blink_on;
        }

        /// === 10 Hz: IMU read, angles, $MDIST + $MANGLE ==================
        static unsigned int t10 = 0;
        t10++;
        if (t10 >= 50) {
            t10 = 0;

            int ax, ay, az, mx, my, mz;
            int roll, pitch, yaw;

            bmx055_acc_read(&ax, &ay, &az);
            bmx055_mag_read(&mx, &my, &mz);
            compute_angles(ax, ay, az, mx, my, mz, &roll, &pitch, &yaw);

            telemetry_send_mdist(distance_cm);
            telemetry_send_mangle(roll, pitch, yaw);
        }

        /// === 1 Hz: battery read + $MBATT ================================
        static unsigned int t1 = 0;
        t1++;
        if (t1 >= 500) {
            t1 = 0;
            battery_v = adc_read_battery_v();
            telemetry_send_mbatt(battery_v);
        }

        /// === RE9: emit $MBUF ============================================
        if (re9_flag) {
            re9_flag = 0;
            telemetry_send_mbuf();
        }

        /// === Lights apply per-state pattern =============================
        lights_update(state, blink_on);

        /// === Motors ? state-dependent actuation =========================
        switch (state) {
            case STATE_HALTED:
                motors_stop();
                break;

            case STATE_MOVING:
                motors_set(speed_cmd - yawrate_cmd,
                           speed_cmd + yawrate_cmd);
                break;

            case STATE_OA: {
                int l, r;
                robot_state_t next = oa_update(distance_cm, &l, &r);
                motors_set(l, r);
                state = next;                      /// sub-FSM may exit to MOVING/HALTED
                break;
            }
        }

        (void)battery_v;
        tmr_wait_period(TIMER1);
    }

    return 0;
}