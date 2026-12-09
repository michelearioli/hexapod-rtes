/* physics_thread.h - 1 kHz physics thread, the only writer of mjData. */
#ifndef PHYSICS_THREAD_H
#define PHYSICS_THREAD_H

#include <mujoco/mujoco.h>

typedef struct {
    mjModel *m;
    mjData  *d;
} physics_args_t;

void *physics_thread(void *arg);

#endif /* PHYSICS_THREAD_H */
