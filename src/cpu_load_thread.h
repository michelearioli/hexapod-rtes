/* cpu_load_thread.h - Controlled CPU hog, 50 Hz, priority 40 (78 with fault L). */
#ifndef CPU_LOAD_THREAD_H
#define CPU_LOAD_THREAD_H

void *cpu_load_thread(void *arg);

#endif /* CPU_LOAD_THREAD_H */
