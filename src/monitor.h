/*
 * monitor.h - 5 Hz, lowest priority: battery model (phase 6: telemetry).
 */
#ifndef MONITOR_H
#define MONITOR_H

/* Thread body; arg unused. */
void *monitor_thread(void *arg);

#endif /* MONITOR_H */
