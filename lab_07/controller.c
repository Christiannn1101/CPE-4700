//controller.c
#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <linux/input.h>
#include <time.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "controller.h"
#include "encoder.h"
#include "pwm.h"

#define CONTROLLER_DEVICE "/dev/input/event6"

#define SPEED_STRAIGHT 0.6f   /* forward / backward */
#define SPEED_TURN_OUT 0.25f  /* outer wheel while turning */
#define SPEED_TURN_IN  0.10f  /* inner wheel while turning */

static int clamp_axis(int v)
{
    if (v > 1) return 1;
    if (v < -1) return -1;
    return v;
}

int controller_init(void)
{
    atomic_store(&g_cmd_y, 0);
    atomic_store(&g_cmd_x, 0);

    int fd = open(CONTROLLER_DEVICE, O_RDONLY);

    if (fd < 0)
    {
        perror("open");
        return EXIT_FAILURE;
    }

    printf("Monitoring controller: %s\n", CONTROLLER_DEVICE);
    printf("Press buttons on the controller...\n\n");

    struct input_event ev;
    int abs_values[ABS_MAX] = { 0 };

    while (running) {

        ssize_t bytes = read(fd, &ev, sizeof(ev));

        if (bytes < 0) {
            if (errno == EINTR)
                continue;           /* Ctrl+C: loop re-checks `running` */
            perror("read");
            break;
        }

        if (bytes != sizeof(ev)) {
            continue;
        }

        if (ev.type == EV_KEY) {

            if (ev.value == 1) {

                // X Button: quit
                if (ev.code == 306) {
                    running = false;
                }

                printf("BUTTON PRESSED  : %u (code=%u)\n",
                       ev.type, ev.code);
                fflush(stdout);
            }

            else if (ev.value == 0) {

                printf("BUTTON RELEASED : %u (code=%u)\n",
                       ev.type, ev.code);
                fflush(stdout);
            }
        }

        else if (ev.type == EV_ABS) {

            if (ev.code < ABS_MAX) {
                abs_values[ev.code] = ev.value;
            }

            int yvalue = clamp_axis(abs_values[ABS_HAT0Y]); /* code 17 */
            int xvalue = clamp_axis(abs_values[ABS_HAT0X]); /* code 16 */

            printf("AXIS %u VALUE %d Type %u\n",
                   ev.code, ev.value, ev.type);
            fflush(stdout);

            /* Publish the command; the control thread drives the motors */
            atomic_store(&g_cmd_y, yvalue);
            atomic_store(&g_cmd_x, xvalue);
        }
    }

    /* Release the D-pad so the balance loop balances around zero */
    atomic_store(&g_cmd_y, 0);
    atomic_store(&g_cmd_x, 0);

    close(fd);

    return EXIT_SUCCESS;
}

void run_motors(int yvalue, int xvalue)
{
    switch (yvalue) {

        // BWD
        case 1:

            if (xvalue == -1) {
                pwm_set_duty(1, -SPEED_TURN_OUT);
                pwm_set_duty(0, SPEED_TURN_IN);
            }
            else if (xvalue == 1) {
                pwm_set_duty(1, -SPEED_TURN_IN);
                pwm_set_duty(0, SPEED_TURN_OUT);
            }
            else {
                pwm_set_duty(1, -SPEED_STRAIGHT);
                pwm_set_duty(0, SPEED_STRAIGHT);
            }

            break;

        // FWD
        case -1:

            if (xvalue == -1) {
                pwm_set_duty(1, SPEED_TURN_OUT);
                pwm_set_duty(0, -SPEED_TURN_IN);
            }
            else if (xvalue == 1) {
                pwm_set_duty(1, SPEED_TURN_IN);
                pwm_set_duty(0, -SPEED_TURN_OUT);
            }
            else {
                pwm_set_duty(1, SPEED_STRAIGHT);
                pwm_set_duty(0, -SPEED_STRAIGHT);
            }

            break;

        default:
            pwm_set_duty(1, 0);
            pwm_set_duty(0, 0);
            break;
    }
}