# Hexapod RTES

A six-legged robot simulated in [MuJoCo](https://mujoco.org), walking under keyboard control while faults are injected live. It is a project for the Real-Time Embedded Systems course, written in C11 with POSIX threads on Linux.

Every activity of the robot is a periodic `SCHED_FIFO` thread with its own rate and priority. The physics runs on a dedicated core at 1 kHz, tied to real time. A supervisor **detects** each fault from the sensors and the deadline counters, never from the fault flags, and reacts gradually: it slows down, stops, or sits down safely.

![The hexapod walking and turning under keyboard control](docs/img/walk.gif)

## Threads

| Thread | Rate | Priority | Core | Job |
| --- | --- | --- | --- | --- |
| Supervisor | 50 Hz | 90 | 0 | Detects faults, decides the mode, publishes commands for the other threads |
| Physics | 1 kHz | 80 | 2 | Copies the target angles into the servos and runs one `mj_step` |
| Gait coordinator | 100 Hz | 75 | 0 | Speed ramp and gait phase; releases the legs through two barriers |
| Legs ×6 | 100 Hz (from the coordinator) | 70 | 0 | Foot trajectory and inverse kinematics of one leg |
| State estimator | 200 Hz | 60 | 0 | Reads the sensors and publishes the robot state |
| CPU load | 50 Hz | 40 (78 with fault `L`) | 0 | Burns 14 ms of CPU time every 20 ms |
| Monitor | 5 Hz | 10 | 0 | Battery model |
| `main` | vsync | normal | – | Keyboard, rendering, overlay (not real-time) |

All periodic threads use `clock_nanosleep` with absolute release times, start from a common release instant, and count their deadline misses, response times, lock waits and release latencies. A summary table is printed at exit.

Every shared resource has a single writer and its own protection: mutexes, rwlocks with writer preference, atomics, and barriers. `sim_mutex` uses priority inheritance. No thread ever holds two locks at once, so deadlock is impossible by construction.

## Requirements

- Linux (developed on Fedora), a C11 compiler, CMake ≥ 3.18
- GLFW ≥ 3.3 (Fedora: `sudo dnf install gcc cmake glfw-devel`)
- MuJoCo: the prebuilt release from [GitHub](https://github.com/google-deepmind/mujoco/releases), unpacked in `~/.local/opt/mujoco` (or anywhere else, passing `-DMUJOCO_DIR=...` to CMake)

## Build and test

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

There are three tests:
- `kinematics`: forward and inverse kinematics, round trip on 1752 points;
- `gait`: trajectories, joint limits, stop and sit;
- `model`: the geometry, joint limits and timestep in `hexapod.xml` match `src/common.h`.

## Real-time permissions

`SCHED_FIFO` and `mlockall` need two limits that a normal user does not have. Without them the program still runs, but prints a warning and falls back to `SCHED_OTHER`, where priorities have no effect.

```bash
sudo groupadd -f realtime
sudo usermod -aG realtime $USER
printf '@realtime - rtprio 95\n@realtime - memlock unlimited\n' | \
    sudo tee /etc/security/limits.d/99-realtime.conf
```

Log out and back in, then check:

```bash
ulimit -r    # 95
ulimit -l    # unlimited
```

The memlock limit must be unlimited, not just large. With `MCL_FUTURE` every later allocation is locked too, and an allocation over the limit would fail.

Linux keeps 5 % of every second for normal tasks (`/proc/sys/kernel/sched_rt_runtime_us` = 950000). The default is fine and should not be changed.

## CPU cores

The physics runs alone on `CPU_PHYSICS` (2) and every other thread shares `CPU_SHARED` (0), so that they really compete for one CPU and the priorities decide who runs. Both are set in `src/common.h`. Choose two logical CPUs on **different physical cores**: `lscpu -e` shows which logical CPUs share a core. On a laptop, `powerprofilesctl set performance` makes the timings more stable.

## Run

```bash
./build/hexapod                      # models/hexapod/hexapod.xml
./build/hexapod models/test/falling_box.xml   # phase 0 test model: physics only
```

| Key | Action |
| --- | --- |
| ↑ ↓ ← → (hold) | Walk forward, back, left, right |
| `Q` / `E` (hold) | Turn left / right |
| `B` | Battery fault: drains 30 times faster |
| `L` | CPU overload: the load thread raises itself to priority 78 |
| `1` – `6` | Break leg 0 – 5 (zero torque on its three joints) |
| `R` | Clear faults, reset supervisor and battery (a seated robot stands up) |
| `T` | Restart: as `R`, plus MuJoCo back to the "stand" pose |
| `Esc` | Quit (prints the health table) |
| Mouse | Left drag rotate, right drag pan, wheel zoom |

The overlay shows the supervisor mode with its causes, the battery level, and the deadline misses and worst response time of the control loop.

### Faults and reactions

| Fault | Detected from | Reaction |
| --- | --- | --- |
| Battery (`B`) | Level below 30 %, then below 10 % | `DEGRADED`: half speed. Then `EMERGENCY`: stops, sits down, servos off once seated |
| Broken leg (`1`–`6`) | Target vs measured joint angle above 0.30 rad for 5 cycles in a row | `EMERGENCY`: stops and sits down on the other five legs |
| CPU overload (`L`) | New control deadline misses for 5 supervisor cycles in a row | `DEGRADED`: stops in place until 1 s without misses |

Notes:
- A leg broken while the robot stands still is detected only at the first step, because a leg that does not have to move shows no tracking error.
- A seated robot leaves `SEATED` only with `R` or `T`.

| Broken leg: detected, sits on five legs, stands up after `R` | CPU overload: the robot stops, the control loop misses deadlines |
| --- | --- |
| ![Leg 0 broken while walking](docs/img/broken_leg.gif) | ![CPU overload fault](docs/img/overload.gif) |

### Checking the threads

While the program runs:

```bash
ps -eLo tid,cls,rtprio,psr,comm | grep -E "physics|coordinator|leg|estimator|supervisor|cpu_load|monitor"
```

Every thread should show `FF` (SCHED_FIFO), the priority from the table above, and `psr` 2 for the physics and 0 for the others.

## Priority inversion experiment

There are three threads on core 0: the monitor (low priority), the CPU load (medium) and the supervisor (high).
1. The monitor holds the battery mutex for 12 ms of CPU time.
2. The CPU load preempts the monitor while it holds the mutex.
3. The supervisor needs the same mutex every 20 ms, and has to wait.

`USE_PRIORITY_INHERITANCE` in `src/common.h` switches `PTHREAD_PRIO_INHERIT` on the battery mutex on (1) or off (0). To run the experiment:
1. build;
2. leave the robot standing for 30 s;
3. quit with `Esc`;
4. compare the supervisor row of the two printed tables.

Measured on the development PC (`SCHED_FIFO`):

| Supervisor (priority 90) | Inheritance off | Inheritance on |
| --- | --- | --- |
| Deadline misses | 290 (one per monitor job) | 0 |
| Worst wait on the mutex | 35.4 ms (deadline 20 ms) | 6.75 ms |

With inheritance the monitor runs at priority 90 for the rest of its critical section. The coordinator then starts up to 6.8 ms late, and the estimator (5 ms period) misses one deadline per monitor job. Inheritance bounds the blocking and moves it onto the threads in between; keeping critical sections short is still the real fix.

The same build can also compare `SCHED_FIFO` and `SCHED_OTHER`:
1. set `USE_SCHED_FIFO` to 1 or 0 and rebuild;
2. run `taskset -c 0 stress-ng --cpu 1` in another terminal;
3. walk the robot and compare the control loop in the two tables.

## Layout

```
models/hexapod/hexapod.xml   robot model: bodies, 18 position servos, sensors, "stand" keyframe
models/test/falling_box.xml  minimal model used in phase 0
src/common.h                 geometry, joint limits, gait parameters, rates, priorities, cores
src/kinematics.[ch]          forward/inverse kinematics of one leg (pure math)
src/gait.[ch]                tripod gait: command ramp, phase, foot trajectories, sit
src/rt_utils.[ch]            thread creation, periodic release, deadline/latency measurement
src/shared_state.[ch]        every shared resource and its protection
src/physics_thread.[ch]      1 kHz physics, servo on/off, reset
src/gait_thread.[ch]         coordinator and the six leg threads, two barriers
src/state_estimator.[ch]     sensors -> robot state
src/supervisor.[ch]          fault detection and mode state machine
src/monitor.[ch]             battery model, long critical section for the experiment
src/cpu_load_thread.[ch]     CPU load / "runaway task" fault
src/main.c                   start-up, keyboard, rendering, shutdown
tests/                       kinematics, gait and model tests (ctest)
```
