#ifndef BALANCE_LOOP_H
#define BALANCE_LOOP_H

#include <stdatomic.h>

void balance_loop_init(void);
void balance_loop_step(unsigned int loop_count);
void balance_loop_set_gains(double kp, double ki, double kd);
void balance_loop_set_deadband(int motor, double value);   /* motor 0 or 1, duty 0..MAX_DUTY */
void balance_loop_set_command(int y, int x);   /* D-pad: y -1 fwd / 1 bwd, x -1 left / 1 right */
void balance_loop_cleanup(void);

/* Shared state for GUI (read-only from GUI thread) */
extern _Atomic double g_pitch_deg;
extern _Atomic double g_motor_rpm[2];
extern _Atomic double g_kp;
extern _Atomic double g_ki;
extern _Atomic double g_kd;

extern _Atomic double g_rpm_ref;
extern _Atomic double g_duty[2];
extern _Atomic double g_target_pitch;
extern _Atomic double g_deadband[2];

#endif /* BALANCE_LOOP_H */