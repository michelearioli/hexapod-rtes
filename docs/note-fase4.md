# Note da riprendere in fase 4 (architettura real-time)

1. **Numero di thread nella specifica.** L'obiettivo dice "8 thread periodici", la sezione Thread
   "13 thread: 7 tipi più 6 istanze". In realtà sono 8 tipi: 7 thread singoli + 6 zampe = 13 thread.
   Correggere il testo prima delle slide.

2. **Barriera e zampa rotta.** La zampa guasta deve continuare a chiamare `pthread_barrier_wait`,
   altrimenti gli altri 6 partecipanti restano bloccati. Inoltre con la barriera una zampa in ritardo
   rallenta tutte le altre, in contrasto con l'"isolamento dei guasti". Decidere come gestirlo
   (domanda quasi certa all'orale).

3. **Permessi per SCHED_FIFO.** Senza root `pthread_setschedparam` fallisce con EPERM:
   - limite `rtprio` in `/etc/security/limits.d/` (es. `@realtime - rtprio 95`) e logout/login, oppure
   - `sudo setcap cap_sys_nice+ep build/hexapod`.
   - Throttling RT: `/proc/sys/kernel/sched_rt_runtime_us` = 950000 su 1000000 → i thread RT
     possono usare al massimo il 95% della CPU per secondo.

4. **CPU: AMD Ryzen 7 5700U**, 8 core / 16 thread (SMT), nessuna distinzione P/E core.
   Per la fisica su core dedicato: usare un core fisico intero, cioè non mettere altro sul suo
   fratello SMT (verificare con `lscpu -e` quali CPU logiche condividono il core).
