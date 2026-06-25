# Deterministic Anesthesia Gas Monitor (AGM)

**QNX Neutrino RTOS (Hard Real-Time) · C (C11) · LVGL 9.x · Raspberry Pi 4B**

A safety-critical, multi-process real-time application for monitoring patient anesthesia gas parameters and managing clinical alarms. Built on QNX Neutrino RTOS, the system guarantees a **worst-case alarm latency of 1.50 ms** under peak load using priority-based scheduling, address-space isolation, and highly optimized inter-process communication (IPC).

---

## System Architecture

The monitor is structured as **six isolated processes** that execute in separate memory address spaces. This design ensures fault tolerance: a memory corruption or crash in a non-safety-critical process (e.g., the logger or GUI) cannot crash the safety supervisor or the data acquisition pipeline.

### High-Level Block Diagram

```mermaid
graph TD
    subgraph Layer 1: Data Acquisition
        sensor["Sensor Process<br>(sensor_process)"]
    end

    subgraph Layer 2: Core Processing
        compute["Compute Process<br>(compute_process)"]
    end

    subgraph Layer 3: Safety & Supervision
        safety["Safety Process<br>(safety_process)"]
    end

    subgraph Layer 4: Application & UI
        gui["GUI Process<br>(gui_process)"]
        logger["Logger Process<br>(logger_process)"]
    end

    subgraph Cross-Cutting: Fault Tolerance
        watchdog["Watchdog Process<br>(watchdog_process)"]
    end

    %% Shared Memory Blocks
    shm_params[("Shared Memory<br>/agm_params")]
    shm_log[("Shared Memory<br>/agm_log")]

    %% Data Flows
    sensor -- "Synchronous MsgSend<br>(20ms period)" --> compute
    compute -- "Updates Data<br>(Seqlock)" --> shm_params
    compute -- "PULSE_CODE_PARAMS_READY" --> safety
    
    compute -- "Updates Logs<br>(Seqlock)" --> shm_log
    compute -- "PULSE_CODE_LOG_READY<br>(1Hz)" --> logger

    safety -- "Reads Data<br>(Lock-Free Seqlock)" --> shm_params
    safety -- "Writes Alarms<br>(Priority-Inheriting Mutex)" --> shm_params

    gui -- "Reads Data (Seqlock)<br>& Alarms (Mutex)" --> shm_params
    logger -- "Reads Log Snapshots<br>(Lock-Free Seqlock)" --> shm_log

    %% Watchdog feeds
    sensor -- "PULSE_CODE_WD_FEED<br>(Heartbeat)" --> watchdog
    compute -- "PULSE_CODE_WD_FEED<br>(Heartbeat)" --> watchdog
    safety -- "PULSE_CODE_WD_FEED<br>(Heartbeat)" --> watchdog
    logger -- "PULSE_CODE_WD_FEED<br>(Heartbeat)" --> watchdog

    %% Styling
    classDef process fill:#1a1a2e,stroke:#7090ff,stroke-width:2px,color:#ffffff;
    classDef shm fill:#0e302b,stroke:#00e8a0,stroke-width:2px,color:#ffffff;
    classDef wd fill:#3a0f18,stroke:#ff1010,stroke-width:2px,color:#ffffff;
    class sensor,compute,safety,gui,logger process;
    class shm_params,shm_log shm;
    class watchdog wd;
```

---

## Detailed Data Flow & Lifecycle

The sequence diagram below details the path of physiological data during a single breath cycle and the decoupled logging process:

```mermaid
sequenceDiagram
    autonumber
    actor Patient as "Simulated Patient/Sensor"
    participant Sensor as "Sensor Process"
    participant Compute as "Compute Process"
    participant SHM as "Shared Memory (/agm_params)"
    participant LogSHM as "Log Shared Memory (/agm_log)"
    participant Safety as "Safety Process"
    participant GUI as "GUI Process"
    participant Logger as "Logger Process"

    Note over Sensor,Compute: Every 20 ms (50 Hz Cadence)
    Patient->>Sensor: Physical gas concentrations & airway pressure
    Sensor->>Compute: MsgSend(sensor_data_t) [Synchronous IPC]
    Note over Compute: Executes breath tracking & MAC calculations
    Compute->>SHM: Write computed_data_t (Seqlock write)
    Compute-->>Sensor: MsgReply() [Unblocks Sensor Process]
    Compute-->>Safety: MsgSendPulse(PULSE_CODE_PARAMS_READY) [Async Notification]
    
    Note over Safety: Wakes on PARAMS_READY
    Safety->>SHM: Read computed_data_t (Lock-free Seqlock read)
    Safety->>Safety: Evaluate 34 Clinical Alarm Conditions
    alt Alarm Breached or Cleared
        Safety->>SHM: Write alarms[] array (Process-Shared Mutex)
    end
    
    Note over GUI: Every 20 ms (LVGL Timer Loop)
    GUI->>SHM: Read computed_data_t (Seqlock)
    GUI->>SHM: Read alarms[] (Process-Shared Mutex)
    GUI->>GUI: Update 1920x1080 Medical Dashboard
    
    Note over Compute,Logger: Every 1.0 s (50 Sensor Ticks)
    Compute->>LogSHM: Write computed_data_t (Seqlock write)
    Compute-->>Logger: MsgSendPulse(PULSE_CODE_LOG_READY) [Async Decoupled Pulse]
    Note over Logger: Wakes on LOG_READY (Lowest priority)
    Logger->>LogSHM: Read computed_data_t (Seqlock read)
    Logger->>Logger: Write formatted metrics table to stdout/log file
```

---

## The Six Processes

| Process | Role | Frequency / Period | IPC Mechanisms | Key Implementation Details |
| :--- | :--- | :--- | :--- | :--- |
| **`sensor_process`** | Data Acquisition Layer | 50 Hz (20 ms) | Synchronous `MsgSend()`, watchdog pulse | Simulates physiological gas curves. Uses absolute timers (`clock_nanosleep` with `TIMER_ABSTIME`) to prevent timing drift. Blocks on `MsgSend()` to apply flow control back-pressure. |
| **`compute_process`** | Central Processing Layer | 50 Hz (20 ms) | `MsgReceive()`, `MsgSendPulse()`, `/agm_params` & `/agm_log` SHM | Receives raw sensor values. Tracks respiration cycles via flow zero-crossings. Computes MAC, minute ventilation, and compliance. Unblocks `sensor_process` immediately with `MsgReply()` before processing to minimize latency. |
| **`safety_process`** | Safety Supervision Layer | Event-Driven (up to 50 Hz) | Woken by pulse, `/agm_params` SHM | Compares parameters against clinical thresholds. Manages breach duration timers (hysteresis) to prevent alarm chattering. Writes alarm states back to `/agm_params`. |
| **`gui_process`** | Medical Dashboard UI | 50 Hz (20 ms) | `/agm_params` SHM | Renders a dark 1920x1080 UI using LVGL on the QNX Screen API. Uses a non-blocking event-loop architecture to prevent GUI freezing. Displays parameter tiles and flashing alarm bars. |
| **`logger_process`** | Data Persistence Layer | 1 Hz (1000 ms) | Woken by pulse, `/agm_log` SHM | Formats and logs current metrics to non-volatile storage. Runs at the lowest system priority. Decoupled via `/agm_log` memory space so disk I/O latency never stalls safety-critical processes. |
| **`watchdog_process`** | Process Health Monitor | 10 Hz (100 ms sweep) | `MsgReceive()` pulses | Emulates hardware watchdog. Wakes every 100 ms. If `sensor`, `compute`, `safety`, or `logger` fails to feed (PULSE_CODE_WD_FEED) within their timeout window, it triggers an alert and initiates recovery. |

---

## Real-Time Design & Synchronization

### 1. Synchronous vs. Decoupled IPC
- **Synchronous Back-Pressure**: `sensor_process` uses `MsgSend()` to send data to `compute_process`. Because `MsgSend()` blocks until `compute_process` replies, the sensor process is automatically throttle-controlled. If the computation engine falls behind, the sensor slows down, preventing queue buffer overflows.
- **Asynchronous Decoupling**: To keep `compute_process` fast, it does not send blocking messages to `safety_process` or `logger_process`. Instead, it writes data to shared memory and sends non-blocking QNX pulses (`MsgSendPulse()`). Pulses carry a tiny payload and are handled by the microkernel asynchronously.

### 2. Lock-Free Seqlocks with ARM64 Memory Barriers
High-frequency data in `/agm_params` is synchronized using a **Sequence Lock (Seqlock)**. This allows the GUI and Safety processes to read parameter structures concurrently without blocking the writer (`compute_process`).

To support out-of-order memory execution on the ARM64 processor of the Raspberry Pi 4B, compiler and memory barriers are inserted (`__sync_synchronize()`). Without these barriers, the CPU could reorder memory writes, making updated sequence numbers visible to reader processes before the payload data is fully committed, resulting in a torn read.

**Writer Protocol:**
```c
shm->write_seq++;              // Increment to odd (signifies write in progress)
__sync_synchronize();          // Memory Barrier: Ensure sequence change is visible first
shm->data = computed_data;     // Write payload structure
__sync_synchronize();          // Memory Barrier: Ensure payload is written before sequence change
shm->write_seq++;              // Increment to even (signifies write complete)
```

**Reader Protocol:**
```c
computed_data_t local_data;
for (;;) {
    uint32_t seq1 = shm->write_seq;
    if (seq1 & 1) {            // Write in progress, spin-wait
        nanosleep(&(struct timespec){0, 1000L}, NULL);
        continue;
    }
    __sync_synchronize();      // Memory Barrier: Ensure sequence is read before payload
    local_data = shm->data;    // Read payload
    __sync_synchronize();      // Memory Barrier: Ensure payload is read before verifying sequence
    uint32_t seq2 = shm->write_seq;
    if (seq1 == seq2) break;   // Success: data was not modified during read
}
```

### 3. Process-Shared Mutex with Priority Inheritance
While physiological data uses seqlocks, the alarms array (`alarms[ALARM_COUNT]`) is updated by `safety_process` and read by `gui_process`. To prevent data corruption, access is protected by a POSIX mutex mapped in shared memory.

To prevent **priority inversion** (where the low-priority GUI holds the mutex and gets preempted by a medium-priority process, blocking the high-priority Safety supervisor), the mutex is initialized with QNX priority inheritance:
```c
pthread_mutexattr_t attr;
pthread_mutexattr_init(&attr);
pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT); // Enables Priority Inheritance
pthread_mutex_init(&shm->mutex, &attr);
```

### 4. Real-Time Priorities (`SCHED_FIFO`)
QNX processes use POSIX FIFO scheduling. The priorities are assigned based on rate-monotonic scheduling and safety criticality:

```
  High Priority  [50] ─── watchdog_process  (Must run to monitor health)
                 [40] ─── safety_process    (Must evaluate alarms immediately)
                 [35] ─── compute_process   (Must process raw ticks)
                 [30] ─── sensor_process    (Periodic acquisition)
                 [15] ─── gui_process       (User interface, 50 Hz UI timers)
  Low Priority   [10] ─── logger_process    (1 Hz background disk log writes)
```

---

## Tech Stack

| Category | Component | Details |
| :--- | :--- | :--- |
| **RTOS** | Microkernel | QNX Neutrino RTOS 7.1 / 8.0 |
| **Language** | Compiler | C (C11 standard), cross-compiled with `qcc` (GCC-based) |
| **UI Framework** | Graphics | LVGL 9.x integrated with the QNX Screen API |
| **Hardware** | Target Board | Raspberry Pi 4B (ARM Cortex-A72 @ 1.5 GHz, AArch64) |
| **Diagnostics** | Metrics | `pidin`, `hogs`, `sin channel` QNX utilities |

---

## Project Structure

```
qnx-anesthesia-gas-monitor/
├── src/
│   ├── common/
│   │   ├── agm_types.h        # Shared message and SHM structure layouts
│   │   └── ipc_common.h       # Shared channel names, pulse codes, and helper functions
│   ├── sensor/
│   │   ├── sim_engine.c       # Simulation equations for flow, pressure, and gas curves
│   │   └── sim_engine.h       # Sim configuration and fault states
│   ├── lvgl/                  # LVGL graphics engine source tree
│   ├── sensor_process.c       # Data acquisition and fault scheduler process
│   ├── compute_process.c      # Respiratory calculations and shared memory writer
│   ├── safety_process.c       # Limit supervisor and alarm generator
│   ├── gui_process.c          # LVGL screen dashboard drawer
│   ├── logger_process.c       # Formatted output writer (decoupled at 1 Hz)
│   ├── watchdog_process.c     # Process heartbeat validator
│   ├── lv_port_disp.c         # LVGL display driver porting layer
│   └── lv_port_disp.h         # LVGL display port definitions
├── Makefile                   # Recursive makefile for ARM64 and x86 targets
├── start.sh                   # Detached system launcher and metrics collector
├── stop.sh                    # Reverse-order system cleanup script
├── .gitignore                 # Excludes build output, local logs, and IDE workspaces
└── README.md                  # System design and developer manual
```

---

## Build & Deployment

### 1. Cross-Compilation (On Host Machine)
You must have the QNX Software Development Platform (SDP) installed and sourced on your Linux host.

```bash
# Source the QNX environment
source ~/qnx710/qnxsdp-env.sh

# Compile for the Raspberry Pi 4B (ARM64 Little Endian)
make PLATFORM=aarch64le BUILD_PROFILE=release

# Compile for an x86_64 emulator/target
make PLATFORM=x86_64 BUILD_PROFILE=release
```
The compiled binaries are written to `build/[platform]-[profile]/bin/`.

### 2. Deploy to the Target
All processes expect to run out of `/tmp/agm` on the target. Transfer the binaries and shell scripts using SCP:

```bash
# 1. Create target directory on the target (Pi/VM)
ssh user@<target-ip> "mkdir -p /tmp/agm"

# 2. Transfer startup/shutdown scripts
scp start.sh stop.sh user@<target-ip>:/tmp/agm/

# 3. Transfer the compiled binaries
scp build/aarch64le-release/bin/* user@<target-ip>:/tmp/agm/
```

### 3. Running the System
Log into the QNX shell on the target device:

```bash
cd /tmp/agm

# Make sure all binaries are executable
chmod +x *

# Start the system
sh start.sh
```

The system will start all six processes in the background. The terminal is returned to you immediately.

To stop the system cleanly:
```bash
sh stop.sh
```

---

## Clinical Parameters & Alarms

### Monitored Parameters
The system evaluates the following physiological variables:
- **Oxygen ($O_2$)**: Fraction of Inspired Oxygen ($FiO_2$) and End-Tidal Oxygen ($EtO_2$). Low $FiO_2$ (< 21%) poses an immediate hypoxia risk.
- **Carbon Dioxide ($CO_2$)**: Fraction of Inspired ($FiCO_2$) and End-Tidal Carbon Dioxide ($EtCO_2$). High $FiCO_2$ (> 5 mmHg) indicates patient is rebreathing expired gas (exhausted soda lime). $EtCO_2$ monitors lung ventilation quality.
- **Nitrous Oxide ($N_2O$)**: Used as an analgesic gas. High levels (> 70%) risk hypoxic delivery.
- **Anesthetic Agent (AA - Sevoflurane)**: Computes the **Minimum Alveolar Concentration (MAC)** based on age. Alarms are raised if MAC is too low (risk of awareness) or too high (overdose).
- **Respiratory Metrics**: Respiratory Rate (RR), Tidal Volume ($V_T$), and Minute Ventilation ($MV = RR \times V_T$).
- **Airway Pressures**: Peak Inspiratory Pressure (PIP), Positive End-Expiratory Pressure (PEEP), and mean pressure. High PIP (> 40 $cmH_2O$) triggers barotrauma protection. Low pressure (< 4 $cmH_2O$) indicates circuit disconnect.

### Watchdog & Recovery Sweep
The watchdog sweep runs every 100 ms:
```mermaid
graph TD
    start[100 ms Watchdog Sweep] --> loop[Loop through all registered processes]
    loop --> check{Elapsed time > Timeout?}
    check -- "Yes (Missed Feed)" --> increment[Increment Missed Count]
    increment --> check_critical{Missed Count >= 3?}
    check_critical -- "Yes" --> dead["Declare CRITICAL DEAD<br>(Trigger Alarm & Restart Process)"]
    check_critical -- "No" --> alert["Declare WATCHDOG FAULT<br>(Warning Alert)"]
    check -- "No (Feed received)" --> reset[Reset Missed Count & Clear Fault State]
    alert --> next[Next process]
    dead --> next
    reset --> next
    next --> loop_end[End of Sweep]
    
    %% Styling
    classDef yellow fill:#fff7e6,stroke:#ffaa00,stroke-width:1px;
    classDef red fill:#ffe6e6,stroke:#ff1010,stroke-width:1px;
    classDef green fill:#e6ffe6,stroke:#00aa00,stroke-width:1px;
    class alert yellow;
    class dead red;
    class reset green;
```

---

## Performance Metrics & Profiling

### 1. Alarm Latency Measurement
The worst-case alarm latency of **1.50 ms** was measured using the QNX high-resolution system clock (`ClockCycles()`). The measurement timer starts at the exact processor cycle where a threshold breach is simulated in `sensor_process`, and stops when the alarm state change is registered in the shared memory table by `safety_process`. 

This fast response is achieved by allocating high scheduling priorities to `compute_process` and `safety_process` (`SCHED_FIFO` priorities 35 and 40), allowing them to instantly preempt other application processes.

### 2. Monitoring Real-Time Metrics
The launcher script `start.sh` automatically runs a background subshell metrics collector. This collector queries system stats every 10 seconds and writes snapshots to `/tmp/agm/logs/metrics.log`.

You can tail this file in real-time to watch CPU utilization, process states, and active channel configurations:

```bash
tail -f /tmp/agm/logs/metrics.log
```

**What the metrics log tracks:**
- `pidin`: Inspects the exact state of the processes (e.g., `Receive`, `Reply`, `Ready`).
- `hogs`: Displays exact CPU usage percentage for each process.
- `pidin mem`: Tracks memory maps to ensure no memory leaks occur in the shared memory mapping.
- `sin channel`: Shows open connections and client associations on the QNX Name Service.

---

## Author

**Lenin Valentine C J**  
B.Tech in Electronics and Communication Engineering, SRM Institute of Science and Technology  
[linkedin.com/in/leninvalentine](https://www.linkedin.com/in/leninvalentine) · [github.com/LeninValentine06](https://github.com/LeninValentine06)
