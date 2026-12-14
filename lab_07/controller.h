#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdatomic.h>
#include <stdbool.h>

/* Single shared run flag, defined in balancing.c */
extern atomic_bool running;

/* D-pad command published by the controller, consumed by the control thread.
   y: -1 = forward, 1 = backward, 0 = released (balance loop active)
   x: -1 = left, 1 = right */
extern atomic_int g_cmd_y;
extern atomic_int g_cmd_x;

int controller_init(void);
void run_motors(int yvalue, int xvalue);

#endif /* CONTROLLER_H */