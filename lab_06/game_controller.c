/*
 * game_controller.c  --  CPE 4700 Lab 06
 *
 * Gamepad drive with encoder logging.
 *   D-pad up/down    : forward / reverse
 *   D-pad left/right : steer
 *   A (305)          : fast mode while held
 *   B (304)          : stop both motors
 *   X (308)          : exit
 *   Ctrl+C           : exit
 *
 * Writes lab_06log.csv: one row every 20 ms (opens in Excel / MATLAB).
 * The file is overwritten each run - rename it to keep a run
 * (for example lab_06log_stationary.csv).
 *
 * Build:
 * gcc -o game_controller_2 game_controller.c /home/user-4700/dev/modules/encoder.c \
 *     /home/user-4700/dev/modules/pwm.c -I/home/user-4700/dev/modules -lgpiod -lpthread -lm
 */
#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <linux/input.h>
#include <time.h>
#include <signal.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "encoder.h"
#include "pwm.h"

/* Functions in encoder.c (declared here in case encoder.h leaves them out) */
long   encoder_get_count(int encoder_id);
double encoder_get_speed(int encoder_id);

#define CONTROLLER_DEVICE "/dev/input/event6"
#define LOG_FILE          "lab_06log.csv"
#define LOG_PERIOD_MS     20

/* PWM channels: ch0 = left, ch1 = right (check on your robot) */
#define LEFT_CH   0
#define RIGHT_CH  1
#define FEEDBACK_ENC 0      /* encoder used as measured_speed */
#define OTHER_ENC    1      /* second encoder, logged separately */

atomic_bool running = true;     /* also used by encoder.c */

/* What is currently written to the motors (shared with the log thread) */
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static double cur_left_pwm  = 0.0;
static double cur_right_pwm = 0.0;
static double cur_target    = 0.0;   /* signed base command (+ forward) */
static int    cur_mode      = 0;     /* 0 = slow, 1 = fast */

void run_motors(int yvalue, int xvalue, float PWMH, float PWML);
static void set_motors(double left, double right, double target);
static void *log_thread_fn(void *arg);

static void on_signal(int sig)
{
    (void)sig;
    atomic_store(&running, false);
}

int main(void)
{
    int fd = open(CONTROLLER_DEVICE, O_RDONLY);
    float PWMH = 0.25;
    float PWML = 0.1;
    int ret = EXIT_SUCCESS;

    if (fd < 0)
    {
        perror("open");
        return EXIT_FAILURE;
    }

    /* Ctrl+C: no SA_RESTART so a blocked read() returns and we exit */
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    pwm_init();
    encoder_init();
    set_motors(0, 0, 0);

    FILE *log_fp = fopen(LOG_FILE, "w");
    if (!log_fp)
        perror("Could not open " LOG_FILE " (continuing without log)");
    else
        fprintf(log_fp, "time_ms,target_speed,measured_speed,left_pwm,right_pwm,mode,"
                        "enc_fb_counts,enc_fb_cps,enc_other_counts,enc_other_cps,enc_other_speed\n");

    pthread_t log_thread;
    pthread_create(&log_thread, NULL, log_thread_fn, log_fp);

    printf("Monitoring controller: %s\n", CONTROLLER_DEVICE);
    printf("Logging every %d ms to %s\n", LOG_PERIOD_MS, LOG_FILE);
    printf("Press buttons on the controller... (X or Ctrl+C to exit)\n\n");

    struct input_event ev;
    int abs_values[ABS_MAX] = { 0 };

    while (atomic_load(&running))
    {
        ssize_t bytes = read(fd, &ev, sizeof(ev));

        if (bytes < 0)
        {
            if (errno == EINTR)          /* Ctrl+C */
                break;
            perror("read (controller disconnected?)");
            ret = EXIT_FAILURE;
            break;
        }

        if (bytes != sizeof(ev))
            continue;

        int yvalue = abs_values[ABS_HAT0Y];
        int xvalue = abs_values[ABS_HAT0X];

        if (ev.type == EV_KEY)
        {
            if (ev.value == 1)
            {
                // B Button: stop
                if (ev.code == 304)
                {
                    set_motors(0, 0, 0);
                }
                // A Button: fast mode
                if (ev.code == 305)
                {
                    PWMH = 0.55;
                    PWML = 0.15;
                    pthread_mutex_lock(&lock); cur_mode = 1; pthread_mutex_unlock(&lock);
                    run_motors(yvalue, xvalue, PWMH, PWML);   /* apply new speed now */
                }
                // X Button: exit
                if (ev.code == 308)
                {
                    atomic_store(&running, false);
                }

                printf("BUTTON PRESSED  : %u (code=%u)\n", ev.type, ev.code);
                fflush(stdout);
            }
            else if (ev.value == 0)
            {
                printf("BUTTON RELEASED : %u (code=%u)\n", ev.type, ev.code);
                fflush(stdout);
                // A Button: back to slow mode
                if (ev.code == 305)
                {
                    PWMH = 0.25;
                    PWML = 0.10;
                    pthread_mutex_lock(&lock); cur_mode = 0; pthread_mutex_unlock(&lock);
                    run_motors(yvalue, xvalue, PWMH, PWML);
                }
            }
        }
        else if (ev.type == EV_ABS)
        {
            if (ev.code < ABS_MAX)
                abs_values[ev.code] = ev.value;

            yvalue = abs_values[ABS_HAT0Y];   /* 17 */
            xvalue = abs_values[ABS_HAT0X];   /* 16 */

            printf("AXIS %u VALUE %d Type %u\n", ev.code, ev.value, ev.type);
            fflush(stdout);

            run_motors(yvalue, xvalue, PWMH, PWML);
        }
    }

    /* Shutdown: motors off, stop threads, close log */
    atomic_store(&running, false);
    set_motors(0, 0, 0);
    pthread_join(log_thread, NULL);
    if (log_fp)
    {
        fclose(log_fp);
        printf("Log saved: %s\n", LOG_FILE);
    }

    close(fd);
    encoder_cleanup();      /* encoder threads exit because running = false */
    pwm_cleanup();
    return ret;
}

/* Write both PWM channels and remember the values for the log */
static void set_motors(double left, double right, double target)
{
    pwm_set_duty(LEFT_CH,  left);
    pwm_set_duty(RIGHT_CH, right);

    pthread_mutex_lock(&lock);
    cur_left_pwm  = left;
    cur_right_pwm = right;
    cur_target    = target;
    pthread_mutex_unlock(&lock);
}

void run_motors(int yvalue, int xvalue, float PWMH, float PWML)
{
    switch (yvalue)
    {
        // BWD
        case 1:
            if (xvalue == -1)
                set_motors(PWML, -PWMH, -PWMH);
            else if (xvalue == 1)
                set_motors(PWMH, -PWML, -PWMH);
            else
                set_motors(PWMH, -PWMH, -PWMH);
            break;

        // FWD
        case -1:
            if (xvalue == -1)
                set_motors(-PWML, PWMH, PWMH);
            else if (xvalue == 1)
                set_motors(-PWMH, PWML, PWMH);
            else
                set_motors(-PWMH, PWMH, PWMH);
            break;

        default:
            set_motors(0, 0, 0);
            break;
    }
}

/* 20 ms logging thread */
static void *log_thread_fn(void *arg)
{
    FILE *fp = (FILE *)arg;
    struct timespec start, next, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;

    long fb0 = encoder_get_count(FEEDBACK_ENC);
    long ot0 = encoder_get_count(OTHER_ENC);
    long fb_prev = fb0, ot_prev = ot0;
    double t_prev = 0.0;
    int rows = 0;

    while (atomic_load(&running))
    {
        next.tv_nsec += LOG_PERIOD_MS * 1000000L;
        while (next.tv_nsec >= 1000000000L)
        {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if (!atomic_load(&running))
            break;

        clock_gettime(CLOCK_MONOTONIC, &now);
        double t_ms = (now.tv_sec - start.tv_sec) * 1000.0 +
                      (now.tv_nsec - start.tv_nsec) / 1.0e6;

        pthread_mutex_lock(&lock);
        double lp = cur_left_pwm, rp = cur_right_pwm, tgt = cur_target;
        int mode = cur_mode;
        pthread_mutex_unlock(&lock);

        long fb = encoder_get_count(FEEDBACK_ENC);
        long ot = encoder_get_count(OTHER_ENC);
        double dt = (t_ms - t_prev) / 1000.0;
        double fb_cps = dt > 0 ? (fb - fb_prev) / dt : 0.0;   /* counts per second */
        double ot_cps = dt > 0 ? (ot - ot_prev) / dt : 0.0;
        fb_prev = fb; ot_prev = ot; t_prev = t_ms;

        double measured = encoder_get_speed(FEEDBACK_ENC);    /* Lab 04 units */
        double other    = encoder_get_speed(OTHER_ENC);

        if (fp)
        {
            fprintf(fp, "%ld,%.3f,%.3f,%.3f,%.3f,%d,%ld,%.1f,%ld,%.1f,%.3f\n",
                    (long)(t_ms + 0.5), tgt, measured, lp, rp, mode,
                    fb - fb0, fb_cps, ot - ot0, ot_cps, other);
            if (++rows % 50 == 0)
                fflush(fp);              /* save about once per second */
        }
    }
    return NULL;
}