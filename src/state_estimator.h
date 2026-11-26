/*
 * state_estimator.h - 200 Hz thread: MuJoCo sensors -> robot state.
 */
#ifndef STATE_ESTIMATOR_H
#define STATE_ESTIMATOR_H

#include "physics_thread.h"   /* physics_args_t: same m/d arguments */

/* Look up every sensor by name once, before the thread starts.
 * Returns 0, or -1 (with a message) if a sensor is missing. */
int estimator_init(const mjModel *m);

/* Thread body; arg is a physics_args_t* (m, d). */
void *estimator_thread(void *arg);

#endif /* STATE_ESTIMATOR_H */
