/*
 * balance_loop.c - cascaded balance controller, called at 1 kHz.
 *
 * Robot frame: pitch > 0 = leaning forward, duty > 0 = wheel drives forward,
 *              speed > 0 = robot rolling forward.
 *
 *   Angle loop (1 kHz): PID    duty = KP*e + I + KD*rate,   e = pitch - lean
 *   Speed loop (50 Hz): PI, ONLY while D-pad up/down is held:
 *                       speed error -> lean angle. With no D-pad input the
 *                       lean fades to 0 and only the angle PID balances.
 */
#include <math.h>
#include <stdatomic.h>

#include "balance_loop.h"
#include "pwm.h"
#include "encoder.h"
#include "imu.h"

/* ---- Angle PID (initial values; change live with balance_loop_set_gains) ---- */
_Atomic double g_kp = 0.02;      /* duty per degree              */
_Atomic double g_ki = 0.01;      /* duty per (degree * second); 0.0 = plain PD */
_Atomic double g_kd = 0.0016;    /* duty per (deg/s)             */

#define LOOP_DT        0.001     /* 1 kHz */
#define MAX_I_DUTY     0.10      /* the integral term can't exceed this (anti-windup) */
#define FALL_DEG       30.0      /* beyond this the integral is cleared */
#define MAX_DUTY       0.60

/* ---- Robot-specific ---- */
#define PITCH_OFFSET   181.5     /* raw IMU pitch at the balance point (-178.5) */
#define PITCH_SIGN    -1.0       /* makes leaning forward positive              */
#define GYRO_SIGN     -1.0       /* makes the rate match the pitch sign         */
static const int MOTOR_DIR[2]   = { -1, +1 };      /* motor 0 is mounted mirrored */
static const int ENC_DIR[2]     = { +1, +1 };      /* flip if rpm is negative going forward */
static const double DEADBAND[2] = { 0.06, 0.06 };  /* from the motor sweep test   */

/* ---- D-pad (commands are -1, 0, +1) ----
 * In controller.c: up (FWD) gives cmd_y = -1, down (BWD) gives cmd_y = +1. */
#define TURN_PER_CMD   0.10      /* duty difference between the wheels */

/* ---- Speed loop ---- */
#define SPEED_DIV      20                           /* every 20 steps = 50 Hz */
#define SPEED_DT       (SPEED_DIV / 1000.0)
#define COUNTS_PER_REV 3518.0                       /* inferred from encoder.c; verify */
#define RPM_PER_COUNT  (60.0 / (COUNTS_PER_REV * SPEED_DT))
#define MAX_SPEED_RPM  20.0      /* wheel speed at full D-pad                   */
#define KV_P           0.08      /* degrees of lean per rpm of speed error      */
#define KV_I           0.03      /* degrees of lean per (rpm * second)          */
#define MAX_LEAN_DEG   5.0       /* the speed loop can't ask for more than this */

/* ---- Shared state ---- */
_Atomic double g_target_pitch, g_pitch_deg, g_gyro_rate;
_Atomic double g_duty[2], g_motor_rpm[2];

static _Atomic int cmd_y, cmd_x;

/* Controller state */
static double i_term;                  /* angle integral, in duty units */
static long   last_cnt[2];
static double v_filt, v_int, lean;

/* ---- Helpers ---- */
static double clamp_range(double v, double lo, double hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

static double clampd(double v, double lim)
{
    return clamp_range(v, -lim, lim);
}

/* Wrap an angle into [-180, 180) */
static double wrap180(double a)
{
    return a - 360.0 * floor((a + 180.0) / 360.0);
}

/* Blend deadband compensation in with the command size */
static double with_deadband(double u, double db)
{
    if (fabs(u) < 1e-6)
        return 0.0;
    double blend = clampd(u / 0.6, 1.0);
    return u + db * blend;
}

/* Runs at 50 Hz: measure wheel speed; while the D-pad is held, turn the speed
   error into a lean angle. With no D-pad input, only the PID balances. */
static void speed_loop(int cy)
{
    double v = 0.0;
    for (int m = 0; m < 2; m++) {
        long c = encoder_get_count(m);
        double rpm = ENC_DIR[m] * (double)(c - last_cnt[m]) * RPM_PER_COUNT;
        last_cnt[m] = c;
        atomic_store(&g_motor_rpm[m], rpm);
        v += 0.5 * rpm;                       /* average of both wheels */
    }
    v_filt += 0.3 * (v - v_filt);             /* smooth the encoder steps */

    /* D-pad released: no speed control. Fade the lean back to 0 (no sudden jolt) */
    if (cy == 0) {
        v_int = 0.0;
        lean *= 0.9;
        return;
    }

    double v_ref = -cy * MAX_SPEED_RPM;       /* cmd_y = -1 is forward */
    double err   = v_filt - v_ref;

    v_int = clampd(v_int + err * SPEED_DT, MAX_LEAN_DEG / KV_I);   /* anti-windup */

    /* Too fast forward -> lean back; too slow -> lean forward */
    lean = clampd(-(KV_P * err + KV_I * v_int), MAX_LEAN_DEG);
}

/* ---- Public API ---- */
void balance_loop_set_gains(double kp, double ki, double kd)
{
    atomic_store(&g_kp, kp);
    atomic_store(&g_ki, ki);
    atomic_store(&g_kd, kd);
}

void balance_loop_init(void)
{
    for (int m = 0; m < 2; m++)
        last_cnt[m] = encoder_get_count(m);
    i_term = v_filt = v_int = lean = 0.0;

    atomic_store(&cmd_y, 0);
    atomic_store(&cmd_x, 0);
    atomic_store(&g_target_pitch, 0.0);
    atomic_store(&g_pitch_deg, 0.0);
    atomic_store(&g_gyro_rate, 0.0);
    atomic_store(&g_duty[0], 0.0);
    atomic_store(&g_duty[1], 0.0);
    atomic_store(&g_motor_rpm[0], 0.0);
    atomic_store(&g_motor_rpm[1], 0.0);
}

void balance_loop_set_command(int y, int x)
{
    int cy = (int)clamp_range((double)y, -1.0, 1.0);
    int cx = (int)clamp_range((double)x, -1.0, 1.0);
    atomic_store(&cmd_y, cy);
    atomic_store(&cmd_x, cx);
}

void balance_loop_step(unsigned int n)
{
    double raw_pitch = 0.0, raw_rate = 0.0;
    get_imu_pitch_and_rate(&raw_pitch, &raw_rate);
    double pitch = PITCH_SIGN * wrap180(raw_pitch - PITCH_OFFSET);
    double rate  = GYRO_SIGN * raw_rate;

    int cy = atomic_load(&cmd_y);
    int cx = atomic_load(&cmd_x);

    if (n % SPEED_DIV == 0)
        speed_loop(cy);

    double kp = atomic_load(&g_kp);
    double ki = atomic_load(&g_ki);
    double kd = atomic_load(&g_kd);

    /* ---- Angle PID ---- */
    double e = pitch - lean;                       /* + = leaning too far forward */

    if (fabs(pitch) > FALL_DEG)
        i_term = 0.0;                              /* fallen over: don't wind up */
    else
        i_term = clampd(i_term + ki * e * LOOP_DT, MAX_I_DUTY);

    /* P on the angle error, I on the accumulated error, D from the gyro rate */
    double u = kp * e + i_term + kd * rate;

    /* ---- Steering, deadband, limits, motor direction ---- */
    double turn = TURN_PER_CMD * (double)cx;
    double d[2] = { u + turn, u - turn };

    for (int m = 0; m < 2; m++) {
        double cmd = clampd(with_deadband(d[m], DEADBAND[m]), MAX_DUTY);
        pwm_set_duty(m, (float)(MOTOR_DIR[m] * cmd));
        atomic_store(&g_duty[m], cmd);
    }

    atomic_store(&g_pitch_deg, pitch);
    atomic_store(&g_gyro_rate, rate);
    atomic_store(&g_target_pitch, lean);
}

void balance_loop_cleanup(void)
{
    atomic_store(&cmd_y, 0);
    atomic_store(&cmd_x, 0);
    pwm_set_duty(0, 0.0f);
    pwm_set_duty(1, 0.0f);
    atomic_store(&g_duty[0], 0.0);
    atomic_store(&g_duty[1], 0.0);
}