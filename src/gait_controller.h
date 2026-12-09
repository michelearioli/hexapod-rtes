/*
 * gait_controller.h - 100 Hz walking controller: gait + IK of all 6 legs.
 */
#ifndef GAIT_CONTROLLER_H
#define GAIT_CONTROLLER_H

/* Thread body; arg unused. */
void *gait_controller_thread(void *arg);

#endif /* GAIT_CONTROLLER_H */
