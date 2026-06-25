/*
 * agm_types.h  —  Shared data structures for AGM Real-Time Monitor
 *
 * All IPC messages, sensor readings, computed parameters, and alarm
 * definitions live here so every process works from the same layout.
 *
 * CHANGES FROM v1:
 *   - Added SHM_BARRIER macro for seqlock memory ordering on ARM64.
 *     Without barriers, the compiler/CPU can reorder write_seq increments
 *     relative to the data write, breaking the seqlock invariant.
 *   - Documented alarm[] sync requirement (fixed in safety_process.c v2).
 */

#ifndef AGM_TYPES_H
#define AGM_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <sys/neutrino.h>

/* =========================================================
 * Memory barrier for seqlock correctness on ARM64
 *
 * The seqlock pattern requires:
 *   write_seq++ (odd)
 *   [BARRIER]
 *   data = new_value
 *   [BARRIER]
 *   write_seq++ (even)
 *
 * Without the barriers, the ARM out-of-order memory model allows
 * the CPU to make the even write_seq visible before the data write,
 * causing readers to see a valid (even) seq but stale data.
 *
 * __sync_synchronize() emits a DMB ISH full barrier on AArch64.
 * ========================================================= */
#define SHM_BARRIER()   __sync_synchronize()


/* =========================================================
 * 1.  RAW SENSOR DATA
 *     Produced by sensor_process every 20 ms.
 *     Sent to compute_process via MsgSend.
 * ========================================================= */
typedef struct {
    uint16_t    type;               /* MSG_TYPE_SENSOR_DATA — must be first */
    uint16_t    _pad;

    uint64_t    timestamp_ns;
    uint32_t    seq_num;

    float       flow_lpm;
    float       airway_pressure_cmH2O;

    float       fio2_pct;
    float       fico2_mmhg;
    float       co2_waveform_mmhg;
    float       fin2o_pct;
    float       fiaa_pct;

    float       gas_temp_c;
    float       humidity_pct;
    float       atm_pressure_pa;

    uint8_t     sensor_frozen;
    uint8_t     apnea_active;
    uint8_t     _flags_pad[2];
} sensor_data_t;


/* =========================================================
 * 2.  COMPUTED PARAMETERS  (25 total)
 *     Written to shared memory by compute_process.
 *     Also sent as a message to logger_process.
 * ========================================================= */
typedef struct {
    uint16_t    type;               /* MSG_TYPE_COMPUTED_DATA */
    uint16_t    _pad;

    uint64_t    timestamp_ns;
    uint32_t    breath_count;

    /* Gas Monitoring (10) */
    float       fio2_pct;
    float       eto2_pct;
    float       fico2_mmhg;
    float       etco2_mmhg;
    float       fin2o_pct;
    float       etn2o_pct;
    float       fiaa_pct;
    float       etaa_pct;
    float       mac;
    float       mac_age;

    /* Respiratory (5) */
    float       resp_rate_bpm;
    float       tidal_vol_i_ml;
    float       tidal_vol_e_ml;
    float       minute_vent_lpm;
    float       flow_rate_lpm;

    /* Pressure (4) */
    float       airway_pressure_cmH2O;
    float       pip_cmH2O;
    float       peep_cmH2O;
    float       pmean_cmH2O;

    /* Derived (2) */
    float       dynamic_compliance;
    float       static_compliance;

    /* Environment (3) */
    float       gas_temp_c;
    float       humidity_pct;
    float       atm_pressure_pa;

    /* Apnea tracking */
    float       time_since_last_breath_s;
} computed_data_t;


/* =========================================================
 * 3.  ALARM DEFINITIONS
 * ========================================================= */
typedef enum {
    ALARM_LOW_FIO2              = 0,
    ALARM_HIGH_FIO2             = 1,
    ALARM_RAPID_FIO2_DROP       = 2,
    ALARM_FIO2_SENSOR_FAILURE   = 3,
    ALARM_FIO2_OUT_OF_RANGE     = 4,

    ALARM_HIGH_ETCO2            = 5,
    ALARM_LOW_ETCO2             = 6,
    ALARM_APNEA                 = 7,
    ALARM_REBREATHING           = 8,
    ALARM_CO2_SENSOR_FAILURE    = 9,
    ALARM_CO2_SATURATION        = 10,

    ALARM_HIGH_N2O              = 11,
    ALARM_N2O_SENSOR_FAILURE    = 12,

    ALARM_HIGH_AA               = 13,
    ALARM_LOW_AA                = 14,
    ALARM_RAPID_AA_CHANGE       = 15,
    ALARM_AA_SENSOR_FAILURE     = 16,

    ALARM_HIGH_RESP_RATE        = 17,
    ALARM_LOW_RESP_RATE         = 18,
    ALARM_LOW_TIDAL_VOL         = 19,
    ALARM_HIGH_TIDAL_VOL        = 20,
    ALARM_LOW_MINUTE_VENT       = 21,
    ALARM_HIGH_MINUTE_VENT      = 22,
    ALARM_FLOW_SENSOR_FAILURE   = 23,

    ALARM_HIGH_PIP              = 24,
    ALARM_LOW_AIRWAY_PRESSURE   = 25,
    ALARM_SUSTAINED_HIGH_PRESS  = 26,
    ALARM_NEGATIVE_PRESSURE     = 27,
    ALARM_PRESSURE_SENSOR_FAIL  = 28,

    ALARM_O2_PIPELINE_LOW       = 29,
    ALARM_GAS_SUPPLY_LOSS       = 30,

    ALARM_HIGH_TEMP             = 31,
    ALARM_LOW_TEMP              = 32,
    ALARM_HIGH_HUMIDITY         = 33,

    ALARM_COUNT                 = 34
} alarm_id_t;

typedef enum {
    ALARM_STATE_INACTIVE    = 0,
    ALARM_STATE_ACTIVE      = 1,
    ALARM_STATE_ACKNOWLEDGED = 2
} alarm_state_t;

typedef enum {
    ALARM_PRIORITY_LOW      = 0,
    ALARM_PRIORITY_MEDIUM   = 1,
    ALARM_PRIORITY_HIGH     = 2,
    ALARM_PRIORITY_CRITICAL = 3
} alarm_priority_t;

/* Per-alarm runtime state — written by safety_process, read by gui_process */
typedef struct {
    alarm_id_t          id;
    alarm_state_t       state;
    alarm_priority_t    priority;
    uint64_t            breach_start_ns;
    uint64_t            last_trigger_ns;
    float               trigger_value;
    char                description[80];
} alarm_t;

typedef struct {
    alarm_id_t          id;
    alarm_priority_t    priority;
    float               threshold;
    float               duration_s;
    const char         *name;
} alarm_config_t;


/* =========================================================
 * 4.  SHARED MEMORY LAYOUT
 *     /agm_params
 *
 *     Writers:  compute_process (data),  safety_process (alarms)
 *     Readers:  safety_process (data),   gui_process (data + alarms)
 *
 *     Seqlock protocol for 'data':
 *       Writer: write_seq++ [BARRIER] data=cd [BARRIER] write_seq++
 *       Reader: loop { seq1=write_seq; if(odd) retry; data=shm->data;
 *                      seq2=write_seq; } while(seq1!=seq2)
 *
 *     Mutex protocol for 'alarms':
 *       safety_process locks mutex, writes alarms[], unlocks.
 *       gui_process locks mutex, reads alarms[], unlocks.
 *       (Mutex is PTHREAD_PROCESS_SHARED + PTHREAD_PRIO_INHERIT)
 * ========================================================= */
typedef struct {
    pthread_mutex_t mutex;
    uint32_t        write_seq;      /* seqlock counter for 'data' field only */
    computed_data_t data;
    alarm_t         alarms[ALARM_COUNT]; /* written by safety_process v2     */
} shared_memory_t;


/* =========================================================
 * 5.  IPC MESSAGE WRAPPERS
 * ========================================================= */
typedef struct {
    int32_t status;
} msg_reply_t;

typedef sensor_data_t   msg_sensor_t;
typedef computed_data_t msg_computed_t;

typedef union {
    struct { uint16_t type; uint16_t subtype; } hdr;
    msg_sensor_t    sensor;
    msg_computed_t  computed;
    struct _pulse   pulse;
    uint8_t         raw[512];
} agm_msg_t;

#endif /* AGM_TYPES_H */
