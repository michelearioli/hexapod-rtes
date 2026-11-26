/*
 * cpu_load_thread.h - 50 Hz thread that burns CPU in a controlled way.
 */
#ifndef CPU_LOAD_THREAD_H
#define CPU_LOAD_THREAD_H

/* Thread body; arg unused. */
void *cpu_load_thread(void *arg);

#endif /* CPU_LOAD_THREAD_H */
