/*
 * balancing.c - self-balancing robot, with a CSV data logger.
 *
 *   1. Start the hardware (motors, encoders, IMU).
 *   2. Every 1 ms, call balance_loop_step() and save one row of data in memory.
 *   3. Ctrl+C stops the motors, then writes balance_log.csv and exits.
 *
 * The log is kept in RAM during the run and written to disk only at the end,
 * so file writes never disturb the 1 ms timing. Up to LOG_SECONDS are kept;
 * after that the logger stops recording but the robot keeps balancing.
 *
 * Build:
 *   gcc -O2 -o balancing balancing.c balance_loop.c imu.c bno055.c encoder.c \
 *       pwm.c -lgpiod -lpthread -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <sched.h>
#include <time.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "encoder.h"
#include "pwm.h"
#include "imu.h"
#include "balance_loop.h"

#define LOG_FILE     "balance_log.csv"
#define DRIVE_DELAY_S 3.0                    /* balance this long before driving */
#define LOG_SECONDS  120                     /* 2 minutes at 1 kHz          */
#define LOG_EVERY    1                       /* 1 = every 1 ms, 10 = 100 Hz */
#define LOG_ROWS     (LOG_SECONDS * 1000 / LOG_EVERY)

typedef struct {
    double t;                                /* s, from the real clock      */
    double pitch, rate;
    double duty0, duty1;
    double rpm0, rpm1;
    double kp, ki, kd;
} log_row_t;

/* Wheel speed for the log, robot frame (forward = +). Same mirroring as
   MOTOR_DIR in balance_loop.c; if forward rolling logs negative, flip these. */
static const int LOG_MOTOR_DIR[2] = { -1, +1 };

static log_row_t *log_buf;
static size_t     log_count;

atomic_bool running = true;     /* encoder.c also checks this flag */

/* Ctrl+C just turns the flag off; the loop below notices within 1 ms */
static void on_ctrl_c(int sig)
{
    (void)sig;
    running = false;
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void log_sample(double t)
{
    if (!log_buf || log_count >= LOG_ROWS)
        return;
    log_row_t *r = &log_buf[log_count++];
    r->t      = t;
    r->pitch  = atomic_load(&g_pitch_deg);
    r->rate   = atomic_load(&g_gyro_rate);
    r->duty0  = atomic_load(&g_duty[0]);
    r->duty1  = atomic_load(&g_duty[1]);
    r->rpm0   = LOG_MOTOR_DIR[0] * encoder_get_speed(0);
    r->rpm1   = LOG_MOTOR_DIR[1] * encoder_get_speed(1);
    r->kp     = atomic_load(&g_kp);
    r->ki     = atomic_load(&g_ki);
    r->kd     = atomic_load(&g_kd);
}

static void log_write(void)
{
    if (!log_buf || log_count == 0)
        return;
    FILE *f = fopen(LOG_FILE, "w");
    if (!f) {
        perror("Could not write " LOG_FILE);
        return;
    }
    fprintf(f, "t_s,pitch_deg,rate_dps,duty0,duty1,rpm0,rpm1,kp,ki,kd\n");
    for (size_t i = 0; i < log_count; i++) {
        const log_row_t *r = &log_buf[i];
        fprintf(f, "%.6f,%.4f,%.3f,%.4f,%.4f,%.2f,%.2f,%.5f,%.5f,%.6f\n",
                r->t, r->pitch, r->rate, r->duty0, r->duty1,
                r->rpm0, r->rpm1, r->kp, r->ki, r->kd);
    }
    fclose(f);
    printf("Saved %zu rows (%.1f s) to %s\n", log_count,
           log_count * LOG_EVERY / 1000.0, LOG_FILE);
}

int main(int argc, char **argv)
{
    signal(SIGINT, on_ctrl_c);

    /* 1. Start the hardware */
    if (pwm_init() != 0 || encoder_init() != 0 || imu_init() != 0) {
        fprintf(stderr, "Hardware init failed\n");
        running = false;
        return 1;
    }
    balance_loop_init();

    /* Optional PID gains from the command line:  sudo ./balancing 0.02 0.01 0.0016 */
    if (argc >= 4)
        balance_loop_set_gains(atof(argv[1]), atof(argv[2]), atof(argv[3]));

    /* Optional drive mode: 4th arg = forward/back level, 5th = steer level */
    int drive_y = (argc >= 5) ? atoi(argv[4]) : 0;
    int drive_x = (argc >= 6) ? atoi(argv[5]) : 0;
    bool drive_started = false;
    if (drive_y != 0 || drive_x != 0)
        printf("Drive mode: level %d, steer %d, starting after %.0f s\n",
               drive_y, drive_x, DRIVE_DELAY_S);

    /* Reserve the log memory before going real-time */
    log_buf = calloc(LOG_ROWS, sizeof(log_row_t));
    if (!log_buf)
        fprintf(stderr, "Warning: no memory for the log, running without it\n");

    /* Real-time priority keeps the 1 ms timing steady */
    struct sched_param sp = { .sched_priority = 50 };
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
        fprintf(stderr, "Warning: no real-time priority (use sudo)\n");

    printf("Balancing! Hold the robot at its balance point. Ctrl+C to stop.\n");

    /* 2. Main loop: one pass every 1 ms */
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    double t0 = now_s();

    for (unsigned n = 0; running; n++) {

        /* Wait until the next 1 ms tick */
        next.tv_nsec += 1000000;
        if (next.tv_nsec >= 1000000000) {
            next.tv_sec++;
            next.tv_nsec -= 1000000000;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);

        if (!running)
            break;                                  /* Ctrl+C: stop right away */

        double t = now_s() - t0;

        if (!drive_started && t >= DRIVE_DELAY_S && (drive_y != 0 || drive_x != 0)) {
            balance_loop_set_command(drive_y, drive_x);
            drive_started = true;
        }

        balance_loop_step(n);

        if (n % LOG_EVERY == 0)
            log_sample(t);
    }

    /* 3. Shut everything down (Ctrl+C ends up here) */
    balance_loop_cleanup();     /* motors to zero first */
    pwm_cleanup();
    encoder_cleanup();
    imu_cleanup();

    log_write();                /* motors are already off, so this can take its time */
    free(log_buf);

    return 0;
}