/*
 * physics_thread.h - The 1 kHz physics thread: the only writer of mjData.
 */
#ifndef PHYSICS_THREAD_H
#define PHYSICS_THREAD_H

#include <mujoco/mujoco.h>

typedef struct {
    mjModel *m;
    mjData  *d;
    int      is_hexapod;   /* 0 for the phase 0 test model: no control */
} physics_args_t;

/* Thread body; arg is a physics_args_t*. Runs until shared_stop(). */
void *physics_thread(void *arg);

#endif /* PHYSICS_THREAD_H */
