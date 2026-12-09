/* state_estimator.h - Joint sensors -> robot state, 200 Hz, priority 60. */
#ifndef STATE_ESTIMATOR_H
#define STATE_ESTIMATOR_H

#include "physics_thread.h"   /* physics_args_t */

/* Finds the sensors by name before the thread starts; -1 if one is missing. */
int estimator_init(const mjModel *m);

void *estimator_thread(void *arg);

#endif /* STATE_ESTIMATOR_H */
