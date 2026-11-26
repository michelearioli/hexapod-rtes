/*
 * gait_thread.h - The gait coordinator thread and the 6 leg threads.
 */
#ifndef GAIT_THREAD_H
#define GAIT_THREAD_H

/* Coordinator: 100 Hz periodic. arg unused. */
void *coordinator_thread(void *arg);

/* Leg: released by barrier A. arg points to an int holding the leg index
 * (0..5); it must stay valid while the thread runs. */
void *leg_thread(void *arg);

#endif /* GAIT_THREAD_H */
