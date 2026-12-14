/*
 * balance_loop.c - PID balance controller, called at 1 kHz.
 *   Drive mode: balance_loop_set_command(y, x) adds a small forward/back duty.
 *
 * Robot frame: pitch > 0 = leaning forward, duty > 0 = wheel drives forward.
 *
 *     duty = KP * pitch  +  I  +  KD * rate
 *
 *   P: pushes against the angle error
 *   I: slowly adds up small leftover error (finds the true balance point)
 *   D: uses the gyro rate to damp the motion
 */
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include "balance_loop.h"
#include "pwm.h"
#include "imu.h"

/* ---- PID gains (initial values; change live with balance_loop_set_gains) ---- */
_Atomic double g_kp = 0.05;      /* duty per degree                            */
_Atomic double g_ki = 0.001;      /* duty per (degree * second); 0.0 = plain PD */
_Atomic double g_kd = 0.0017;    /* duty per (deg/s)                           */

#define LOOP_DT      0.001       /* 1 kHz */
#define MAX_I_DUTY   0.10        /* the integral term can't exceed this (anti-windup) */
#define FALL_DEG     30.0        /* beyond this the integral is cleared */
#define MAX_DUTY     0.60

/* ---- Drive mode: a constant duty added on top of the balance output ---- */
#define DRIVE_STEP   0.04        /* duty per drive level (y = 1 -> 0.04)        */
#define MAX_DRIVE    0.25        /* never add more than this (leaves room to balance) */
#define STEER_STEP   0.03        /* duty difference per steer level             */
#define DRIVE_RAMP   0.10        /* duty per second: eases drive in and out     */

/* ---- Robot-specific ---- */
#define PITCH_OFFSET 177
#define PITCH_SIGN  -1.0         /* makes leaning forward positive              */
#define GYRO_SIGN   -1.0         /* makes the rate match the pitch sign         */
static const int MOTOR_DIR[2]   = { -1, +1 };      /* motor 0 is mounted mirrored */
static const double DEADBAND[2] = { 0.00, 0.00 };  /* from the motor sweep test   */

/* ---- Shared state ---- */
_Atomic double g_pitch_deg, g_gyro_rate;
_Atomic double g_duty[2];

static double i_term;            /* integral term, in duty units */
static _Atomic double drive_target;   /* drive duty asked for */
static _Atomic double steer_target;   /* steer duty asked for */
static double drive;             /* drive duty now (ramps toward drive_target) */

/* ---- Helpers ---- */
static double clampd(double v, double lim)
{
    if (v > lim)  return  lim;
    if (v < -lim) return -lim;
    return v;
}

/* Wrap an angle into [-180, 180) */
static double wrap180(double a)
{
    return a - 360.0 * floor((a + 180.0) / 360.0);
}

/* Same as apply_deadband() in deadband_check.c: 0 stays 0, and any other
   command smaller than the deadband is raised to the deadband. */
static double with_deadband(double u, double db)
{
    if (fabs(u) <= 1e-6)
        return 0.0;
    if (u > 0.0 && u < db)
        return db;
    if (u < 0.0 && u > -db)
        return -db;
    return u;
}

/* ---- Public API ---- */
void balance_loop_set_gains(double kp, double ki, double kd)
{
    atomic_store(&g_kp, kp);
    atomic_store(&g_ki, ki);
    atomic_store(&g_kd, kd);
}

/* y > 0 drives forward, y < 0 backward, 0 stops; x > 0 turns one way, x < 0 the other */
void balance_loop_set_command(int y, int x)
{
    atomic_store(&drive_target, clampd(y * DRIVE_STEP, MAX_DRIVE));
    atomic_store(&steer_target, x * STEER_STEP);
}

void balance_loop_init(void)
{
    i_term = 0.0;
    drive = 0.0;
    atomic_store(&drive_target, 0.0);
    atomic_store(&steer_target, 0.0);
    atomic_store(&g_pitch_deg, 0.0);
    atomic_store(&g_gyro_rate, 0.0);
    atomic_store(&g_duty[0], 0.0);
    atomic_store(&g_duty[1], 0.0);
}

void balance_loop_step(unsigned int n)
{
    (void)n;

    /* 1. Read the IMU */
    double raw_pitch = 0.0, raw_rate = 0.0;
    get_imu_pitch_and_rate(&raw_pitch, &raw_rate);
    double pitch = PITCH_SIGN * wrap180(raw_pitch - PITCH_OFFSET);
    double rate  = GYRO_SIGN * raw_rate;

    /* 2. PID */
    double kp = atomic_load(&g_kp);
    double ki = atomic_load(&g_ki);
    double kd = atomic_load(&g_kd);

    if (fabs(pitch) > FALL_DEG)
        i_term = 0.0;                                   /* fallen over: don't wind up */
    else
        i_term = clampd(i_term + ki * pitch * LOOP_DT, MAX_I_DUTY);

   /* Ease the drive duty toward what was asked for, so it doesn't jolt */
   double want = atomic_load(&drive_target);
   double step = DRIVE_RAMP * LOOP_DT;
   if (fabs(pitch) > FALL_DEG) drive = 0.0;
   else if (drive < want - step) drive += step;
   else if (drive > want + step) drive -= step;
   else drive = want;

   double u_raw = kp * pitch + i_term + kd * rate + drive;

/* Apply deadband and clamp */
double u = clampd(with_deadband(u_raw, DEADBAND[0]), MAX_DUTY);

if (n % 100 == 0) {
    printf("IMU: %.2f | Corrected: %.2f | Rate: %.2f | Drive: %.3f | PID: %.3f | Output: %.3f\n",
           raw_pitch, pitch, rate, drive, u_raw, u);
    fflush(stdout);
}

/* 3. Deadband, limit, motor direction, PWM */
    double steer = atomic_load(&steer_target);
    for (int m = 0; m < 2; m++) {
        double side = (m == 0) ? +steer : -steer;
        double cmd = clampd(with_deadband(u + side, DEADBAND[m]), MAX_DUTY);
        pwm_set_duty(m, (float)(MOTOR_DIR[m] * cmd));
        atomic_store(&g_duty[m], cmd);
    }

    atomic_store(&g_pitch_deg, pitch);
    atomic_store(&g_gyro_rate, rate);
}

void balance_loop_cleanup(void)
{
    pwm_set_duty(0, 0.0f);
    pwm_set_duty(1, 0.0f);
    atomic_store(&g_duty[0], 0.0);
    atomic_store(&g_duty[1], 0.0);
}