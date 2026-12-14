/*
 * deadband_check.c - checks whether the deadband compensation removes the dead zone.
 *
 *   1. Sweeps a small command 0 -> +0.20, then 0 -> -0.20.
 *   2. Does that twice: raw (command sent as it is), then through apply_deadband().
 *   3. Prints both wheel speeds at every step, and at the end the smallest
 *      command that made each wheel move.
 *
 * WHEELS OFF THE GROUND. Do not run together with ./balancing.
 *
 * Build:
 *   gcc -O2 -o deadband_check deadband_check.c encoder.c pwm.c -lgpiod -lpthread -lm
 * Run:
 *   sudo ./deadband_check
 */
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <unistd.h>
#include <time.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "encoder.h"
#include "pwm.h"

/* ---- Deadband settings ---- */
#define DEADBAND 0.06f
#define MAX_DUTY 0.60f
#define ZERO_EPS 1e-6f

/* ---- Test settings ---- */
#define CMD_MAX        0.20f    /* sweep 0 -> +0.20, then 0 -> -0.20          */
#define CMD_STEP       0.01f    /* small steps so the dead zone is visible    */
#define SETTLE_S       0.5      /* wait after each step                       */
#define MEASURE_S      0.5      /* averaging window                           */
#define MOVE_CPS       20.0     /* |counts/s| above this = "wheel is moving"  */
#define COUNTS_PER_REV 3518.0   /* inferred from encoder.c; verify            */

atomic_bool running = true;     /* encoder.c also checks this flag */

static void on_ctrl_c(int sig)
{
    (void)sig;
    running = false;
}

/* Keeps 0 at 0, clamps to [-MAX_DUTY, MAX_DUTY], and skips [-DEADBAND, DEADBAND] */
static float apply_deadband(float u)
{
    if (fabsf(u) <= ZERO_EPS)
        return 0.0f;

    if (u > MAX_DUTY)       u = MAX_DUTY;
    else if (u < -MAX_DUTY) u = -MAX_DUTY;

    if (u > 0.0f && u < DEADBAND)   return DEADBAND;
    if (u < 0.0f && u > -DEADBAND)  return -DEADBAND;

    return u;
}

/* compensate = true: use apply_deadband(); false: send the command as it is.
   Returns the duty that was actually sent. */
static float drive_duty(float u, bool compensate)
{
    float duty = compensate ? apply_deadband(u)
                            : fmaxf(-MAX_DUTY, fminf(u, MAX_DUTY));
    pwm_set_duty(1, duty);
    pwm_set_duty(0, -duty);
    return duty;
}

static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

/* Sleeps for s seconds, but returns early as soon as Ctrl+C is pressed */
static void sleep_s(double s)
{
    double end = now_s() + s;
    while (running && now_s() < end)
        usleep(10000);
}

/* Average speed of both wheels (counts/s) over MEASURE_S */
static void measure(double cps[2])
{
    long a0 = encoder_get_count(0);
    long a1 = encoder_get_count(1);
    double t0 = now_s();
    sleep_s(MEASURE_S);
    double dt = now_s() - t0;
    cps[0] = (encoder_get_count(0) - a0) / dt;
    cps[1] = (encoder_get_count(1) - a1) / dt;
}

/* One sweep in one direction (sign = +1 or -1).
   first_move[m] = smallest command that made wheel m move (0 = never). */
static void sweep(bool compensate, int sign, double first_move[2])
{
    int steps = (int)(CMD_MAX / CMD_STEP + 0.5f);

    for (int i = 0; i <= steps && running; i++) {
        float cmd     = sign * i * CMD_STEP;
        float applied = drive_duty(cmd, compensate);

        sleep_s(SETTLE_S);

        double cps[2];
        measure(cps);
        if (!running)
            break;                              /* Ctrl+C: drop the cut-short measurement */
        printf("cmd %+.2f  duty %+.2f   rpm0 %7.2f   rpm1 %7.2f\n",
               cmd, applied,
               cps[0] * 60.0 / COUNTS_PER_REV,
               cps[1] * 60.0 / COUNTS_PER_REV);

        for (int m = 0; m < 2; m++)
            if (i > 0 && first_move[m] == 0.0 && sign * cps[m] > MOVE_CPS)
                first_move[m] = i * CMD_STEP;
    }

    drive_duty(0.0f, false);
    sleep_s(1.0);                               /* let the wheels stop */
}

int main(void)
{
    signal(SIGINT, on_ctrl_c);

    /* 1. Start the hardware */
    if (pwm_init() || encoder_init()) {
        fprintf(stderr, "Hardware init failed\n");
        return 1;
    }

    printf("Wheels off the ground! Press Ctrl+C to stop.\n\n");

    /* 2. Sweep: raw, then compensated; forward, then reverse */
    const char *name[2] = { "raw", "compensated" };
    double first[2][2][2] = { { { 0 } } };      /* [mode][0=fwd,1=rev][motor] */

    for (int mode = 0; mode < 2 && running; mode++) {
        for (int dir = 0; dir < 2 && running; dir++) {
            printf("=== %s, %s ===\n", name[mode], dir == 0 ? "forward" : "reverse");
            sweep(mode == 1, dir == 0 ? +1 : -1, first[mode][dir]);
        }
    }

    /* 3. Summary (skipped if you pressed Ctrl+C) */
    if (!running) {
        printf("\nStopped by Ctrl+C\n");
    } else {
        printf("\nSmallest command that makes the wheel move (0 = never moved in this range):\n");
        printf("%-12s  motor0 fwd  motor0 rev  motor1 fwd  motor1 rev\n", "");
        for (int mode = 0; mode < 2; mode++) {
            printf("%-12s  %9.2f   %9.2f   %9.2f   %9.2f\n", name[mode],
                   first[mode][0][0], first[mode][1][0],
                   first[mode][0][1], first[mode][1][1]);
        }
    }

    /* 4. Shut down */
    drive_duty(0.0f, false);
    running = false;            /* lets the encoder threads exit */
    encoder_cleanup();
    pwm_cleanup();
    return 0;
}