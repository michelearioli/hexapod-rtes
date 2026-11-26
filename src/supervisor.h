/*
 * supervisor.h - 50 Hz, highest priority: fault detection from the
 * sensors and the system state machine.
 */
#ifndef SUPERVISOR_H
#define SUPERVISOR_H

/* Thread body; arg unused. */
void *supervisor_thread(void *arg);

#endif /* SUPERVISOR_H */
