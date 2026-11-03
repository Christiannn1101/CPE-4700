
#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <linux/input.h>
#include <time.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "encoder.h"
#include "pwm.h"

#define CONTROLLER_DEVICE "/dev/input/event6"

#define LOG_DURATION_MS 15000
#define LOG_INTERVAL_MS 20

atomic_bool running = true;

void run_motors(int yvalue, int xvalue, float PWMH, float PWML);

int main(void)
{
    int fd = open(CONTROLLER_DEVICE, O_RDONLY);

    float PWMH = 0.25;
    float PWML = 0.1;

    float left_pwm = 0.0;
    float right_pwm = 0.0;

    float target_speed = 0.0;
    float measured_speed = 0.0;

    int mode = 0;

    if (fd < 0)
    {
        perror("open");
        return EXIT_FAILURE;
    }

    FILE *log = fopen("motor_data.csv", "w");

    if (log == NULL)
    {
        perror("fopen");
        close(fd);
        return EXIT_FAILURE;
    }

    pwm_init();
    encoder_init();

    printf("Monitoring controller: %s\n", CONTROLLER_DEVICE);
    printf("Press buttons on the controller...\n\n");

    struct input_event ev;
    int abs_values[ABS_MAX] = { 0 };

    fprintf(log, "time_ms,target_speed,measured_speed,left_pwm,right_pwm,mode\n");

    struct timespec start_time;
    clock_gettime(CLOCK_MONOTONIC, &start_time);

    long next_log_ms = LOG_INTERVAL_MS;

    while (running) {

        ssize_t bytes = read(fd, &ev, sizeof(ev));

        if (bytes < 0) {
            perror("read");
            break;
        }

        if (bytes != sizeof(ev)) {
            continue;
        }

        if (ev.type == EV_KEY) {

            if (ev.value == 1) {

                // B Button
                if(ev.code == 305){
                    pwm_set_duty(1, 0);
                    pwm_set_duty(0, 0);

                    left_pwm = 0.0;
                    right_pwm = 0.0;
                }

                // A Button
                if(ev.code == 304){
                    PWMH = 0.45;
                    PWML = 0.15;
                    mode = 1;
                }

                // X Button
                if(ev.code == 308){
                    running = false;
                }

                printf("BUTTON PRESSED  : %u (code=%u)\n", ev.type, ev.code);
                fflush(stdout);
            }

            else if (ev.value == 0) {

                printf("BUTTON RELEASED : %u (code=%u)\n", ev.type, ev.code);
                fflush(stdout);

                // A Button
                if(ev.code == 304){
                    PWMH = 0.25;
                    PWML = 0.10;
                    mode = 0;
                }
            }
        }

        else if (ev.type == EV_ABS) {

            if (ev.code < ABS_MAX) {
                abs_values[ev.code] = ev.value;
            }

            int yvalue = abs_values[17];
            int xvalue = abs_values[16];

            printf("AXIS %u VALUE %d Type %u\n", ev.code, ev.value, ev.type);
            fflush(stdout);

            run_motors(yvalue, xvalue, PWMH, PWML);

            // Calculate PWM values for CSV
            // Channel 1 = left motor
            // Channel 0 = right motor

            switch (yvalue) {

                // BWD
                case 1:
                    if (xvalue == -1) {
                        left_pwm = -PWMH;
                        right_pwm = PWML;
                    }
                    else if (xvalue == 1) {
                        left_pwm = -PWML;
                        right_pwm = PWMH;
                    }
                    else {
                        left_pwm = -PWMH;
                        right_pwm = PWMH;
                    }
                    break;

                // FWD
                case -1:
                    if (xvalue == -1) {
                        left_pwm = PWMH;
                        right_pwm = -PWML;
                    }
                    else if (xvalue == 1) {
                        left_pwm = PWML;
                        right_pwm = -PWMH;
                    }
                    else {
                        left_pwm = PWMH;
                        right_pwm = -PWMH;
                    }
                    break;

                default:
                    left_pwm = 0.0;
                    right_pwm = 0.0;
                    break;
            }
        }

        // CSV DATA LOGGING

        struct timespec current_time;
        clock_gettime(CLOCK_MONOTONIC, &current_time);

        long time_ms = (current_time.tv_sec - start_time.tv_sec) * 1000L
                     + (current_time.tv_nsec - start_time.tv_nsec) / 1000000L;

        if (time_ms >= next_log_ms) {

            measured_speed = encoder_get_speed(0);

            fprintf(log, "%ld,%.2f,%.2f,%.2f,%.2f,%d\n",
                    time_ms,
                    target_speed,
                    measured_speed,
                    left_pwm,
                    right_pwm,
                    mode);

            fflush(log);

            next_log_ms += LOG_INTERVAL_MS;
        }

        if (time_ms >= LOG_DURATION_MS) {
            running = false;
        }
    }

    pwm_set_duty(1, 0);
    pwm_set_duty(0, 0);

    fclose(log);
    close(fd);

    encoder_cleanup();
    pwm_cleanup();

    return EXIT_SUCCESS;
}


void run_motors(int yvalue, int xvalue, float PWMH, float PWML){
    switch (yvalue){
                // BWD
                case 1:
                    if (xvalue == -1){
                        pwm_set_duty(1, -PWMH);
                        pwm_set_duty(0, PWML);
                    }
                    else if (xvalue == 1){
                        pwm_set_duty(1, -PWML);
                        pwm_set_duty(0, PWMH);
                    }
                    else{
                        pwm_set_duty(1, -PWMH);
                        pwm_set_duty(0, PWMH);
                    }
                    break;

                // FWD
                case -1:
                    if (xvalue == -1){
                        pwm_set_duty(1, PWMH);
                        pwm_set_duty(0, -PWML);
                    }
                    else if (xvalue == 1){
                        pwm_set_duty(1, PWML);
                        pwm_set_duty(0, -PWMH);
                    }
                    else{
                        pwm_set_duty(1, PWMH);
                        pwm_set_duty(0, -PWMH);
                    }
                    break;

                default:
                    pwm_set_duty(1, 0);
                    pwm_set_duty(0, 0);
                    break;
    }
}
