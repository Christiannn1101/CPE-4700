#ifndef BALANCE_LOOP_H
#define BALANCE_LOOP_H

#include <stdatomic.h>

void balance_loop_init(void);
void balance_loop_step(unsigned int loop_count);
void balance_loop_set_command(int y, int x);          /* D-pad: y = fwd/back, x = steer */
void balance_loop_set_gains(double kp, double ki, double kd);
void balance_loop_cleanup(void);

/* Shared state (read by the logger; robot frame: positive = forward) */
extern _Atomic double g_pitch_deg;      /* corrected pitch (deg)          */
extern _Atomic double g_gyro_rate;      /* pitch rate (deg/s)             */
extern _Atomic double g_target_pitch;   /* lean chosen by the speed loop  */
extern _Atomic double g_duty[2];
extern _Atomic double g_motor_rpm[2];

/* PID gains, can be changed at any time with balance_loop_set_gains() */
extern _Atomic double g_kp;             /* duty per degree                */
extern _Atomic double g_ki;             /* duty per (degree * second)     */
extern _Atomic double g_kd;             /* duty per (deg/s)               */

#endif /* BALANCE_LOOP_H */
