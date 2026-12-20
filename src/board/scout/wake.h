#pragma once

// Scout: what the internal panda decides while the SoM is off.
//
// No hardware here. board/scout/sleep.h feeds it one voltage reading every 250 ms (and
// 1,000 a second during a burst) and acts on what it returns: nothing, a burst, or wake
// the SoM. The same file is compiled on a Mac by tests/test_wake.c,
// and its wire structs are read by the SoM's userspace driver.
//
// Every wake path ends in a reset of the panda, and a reset turns the SoM on (the board's
// init holds the bootkick line, as stock does). So a bug in here means an early, late or
// extra wake, never a device that can't come back: MAX_ASLEEP wakes it no matter what.

#include <stdint.h>
#include <stdbool.h>

#define SCOUT_PROTO_VERSION 1U

// ---- control requests (board/scout/comms.h). All unused by comma's firmware ----
#define SCOUT_REQ_SET       0x70U   // param1 = key, param2 = value: the next config
#define SCOUT_REQ_ARM       0x71U   // param1 = SCOUT_ARM_MAGIC, param2 = crc16 of the next config
#define SCOUT_REQ_DISARM    0x72U
#define SCOUT_REQ_STATUS    0x73U   // read: scout_status_t
#define SCOUT_REQ_READINGS  0x74U   // read: 64-byte page param1 of scout_readings_t
#define SCOUT_REQ_BOOT_OK   0x75U   // write: the SoM's software booted healthy (stops the boot guard for this wake)
#define SCOUT_REQ_INFO      0x76U   // read: scout_info_t (the kick after a wake, faults, stop mode, the current)
#define SCOUT_ARM_MAGIC     0x5C07U
#define SCOUT_PAGE_SIZE     64U

// ---- the config the SoM sets before it powers off ----
#define SCOUT_KEY_WAKE_MV       0U  // engine running: at or above this for 2 s
#define SCOUT_KEY_CRANK_MV      1U  // starter: under this (or 1.0 V under rest) for 100 ms, then back up
#define SCOUT_KEY_STEP_MV       2U  // a car module waking: a step this big, held 0.5 s
#define SCOUT_KEY_TIMER_MIN     3U  // timer wake every this many minutes (0 = no timer)
#define SCOUT_KEY_TIMER_MIN_MV  4U  // no timer wake under this (held voltage)
#define SCOUT_KEY_FLAGS         5U
#define SCOUT_KEY_PARK_AGE_MIN  6U  // minutes since parking when the SoM powered off (0xFFFF = not known)
#define SCOUT_KEY_COUNT         7U

#define SCOUT_F_ENGINE          (1U << 0)
#define SCOUT_F_CRANK           (1U << 1)
#define SCOUT_F_STEP_UP         (1U << 2)
#define SCOUT_F_STEP_DOWN       (1U << 3)
#define SCOUT_F_TIMER           (1U << 4)
#define SCOUT_F_STEP_WAS_GOOD   (1U << 5)   // the last step wake led to a drive: clear the back-off
// The timer wakes at any voltage. Only the SoM sets it, and only for a device with no car
// harness on a cable that hides the car's voltage (an aftermarket cable that regulates to 12 V
// reads 11.8 V): there the reading says nothing about the battery, and under the 12.1 V
// floor the device would never check in. Without the flag the floor holds exactly as before,
// and the defaults (a power-off without arming) never have it.
#define SCOUT_F_TIMER_ANY_MV    (1U << 6)
#define SCOUT_F_ALL             0x7FU

// scout_info_t.features: what this build can do beyond SCOUT_PROTO_VERSION
#define SCOUT_FEAT_TIMER_ANY_MV (1U << 0)   // it knows SCOUT_F_TIMER_ANY_MV (older builds drop the flag)
#define SCOUT_FEATURES          (SCOUT_FEAT_TIMER_ANY_MV)

// Defaults: what the panda uses when the SoM powers off without arming (a crash,
// AGNOS's power_monitor).
#define SCOUT_DEFAULT_WAKE_MV       13000U
#define SCOUT_DEFAULT_CRANK_MV      11000U
#define SCOUT_DEFAULT_STEP_MV       300U
#define SCOUT_DEFAULT_TIMER_MIN     720U
#define SCOUT_DEFAULT_TIMER_MIN_MV  12100U
#define SCOUT_DEFAULT_FLAGS         (SCOUT_F_ENGINE | SCOUT_F_CRANK | SCOUT_F_STEP_UP | SCOUT_F_STEP_DOWN | SCOUT_F_TIMER)
#define SCOUT_PARK_AGE_UNKNOWN      0xFFFFU

// Limits. A value outside is pulled to the nearest limit, never refused: a bad value can
// make a wake late or early, it can't stop one.
#define SCOUT_WAKE_MV_MIN       12000U
#define SCOUT_WAKE_MV_MAX       15000U
#define SCOUT_CRANK_MV_MIN      6000U
#define SCOUT_CRANK_MV_MAX      12000U
#define SCOUT_STEP_MV_MIN       100U
#define SCOUT_STEP_MV_MAX       2000U
#define SCOUT_TIMER_MIN_MIN     5U
#define SCOUT_TIMER_MIN_MAX     1440U
#define SCOUT_TIMER_FLOOR_MV    12100U      // [DECIDED] floor: no timer wake under 12.1 V held
#define SCOUT_TIMER_MV_MAX      14000U

// ---- timing ----
#define SCOUT_SAMPLE_MS         250U
#define SCOUT_RING              8U          // 2 s of readings: "held" is their median
#define SCOUT_ENGINE_SAMPLES    8U          // 2 s at or above the line
#define SCOUT_STEP_SAMPLES      2U          // 0.5 s past the step
#define SCOUT_FALL_MV           400U        // a reading this far under held starts a burst
#define SCOUT_BURST_MS          3000U
#define SCOUT_BURST_BLOCK       100U        // 100 ms medians at 1 kHz
#define SCOUT_CRANK_MS          100U        // under the crank line this long in all (not in one run) is a dip
#define SCOUT_CRANK_REL_MV      1000U       // the crank line: crank_mv, or this far under the rest voltage if higher
#define SCOUT_CRANK_REST_MAX_MV 12900U      // ...a rest counted at most as this (so the line is never over 11.9 V)
#define SCOUT_CRANK_RECOVER_MV  700U        // a crank comes back up this far from its dip
#define SCOUT_CRANK_WAIT_MS     10000U      // a dip with no recovery in its burst waits this long for one
#define SCOUT_CRANK_HYST_MV     200U        // crossing crank_mv starts a burst only from this far over it
#define SCOUT_BURST_HOLDOFF_MS  10000U      // after a burst, only a big dip starts another (under crank_mv, or 1.0 V)
#define SCOUT_BASE_SETTLE_MS    60000U      // the step baseline needs a minute after the SoM went off
#define SCOUT_MAX_ASLEEP_MS     (25UL * 3600UL * 1000UL)   // 24 hours plus a margin: wake no matter what
#define SCOUT_LOG_EVERY_MIN     30U
#define SCOUT_LOG_LEN           48U
#define SCOUT_MARKS             4U
#define SCOUT_CRANKS            4U
#define SCOUT_STEP_WINDOW_S     3600U       // 3 step wakes in an hour start the back-off
#define SCOUT_STEP_BACKOFF_MAX  3U          // 1, 2, 4, then 8 hours with no step trigger
#define SCOUT_STEP_FORGET_S     86400U      // a day without a step wake clears the back-off
#define SCOUT_STEP_DAY_MAX      12U         // step wakes a day at most (a fixed 24 h window)
#define SCOUT_STEP_BIG_MV       1000U       // a rise this big passes the back-off and the cap...
#define SCOUT_STEP_BIG_ABS_MV   13000U      // ...and so does a step up to this or over
#define SCOUT_LOW_REST_MV       11500U      // rest under this: only the engine and a real crank wake it
#define SCOUT_BAD_READS         8U          // readings in a row the ADC didn't give (0 mV): a fault
#define SCOUT_TEMP_UNKNOWN      (-128)
#define SCOUT_BOOT_GUARD_S      600U        // after a timer or step wake: no boot ok this long, no sign of driving: guard
#define SCOUT_GUARD_REST_MV     300U        // the voltage this far over the rest before the wake is a sign of driving

// ---- why the panda turned the SoM on ----
#define SCOUT_WAKE_NONE         0U
#define SCOUT_WAKE_POWER_ON     1U  // the panda lost power (OBD unplugged, battery changed)
#define SCOUT_WAKE_ENGINE       2U
#define SCOUT_WAKE_CRANK        3U
#define SCOUT_WAKE_STEP         4U  // door, unlock: a car module woke
#define SCOUT_WAKE_TIMER        5U
#define SCOUT_WAKE_MAX_ASLEEP   6U
#define SCOUT_WAKE_IGNITION     7U  // the harness ignition line
#define SCOUT_WAKE_PANDA_RESET  8U  // the panda was reset while asleep (the SoM, a fault)
#define SCOUT_WAKE_SOM          9U  // the SoM came on by itself (power key, PMIC alarm)
#define SCOUT_WAKE_FAULT        10U // a wait timed out or the watchdog fired while asleep (sleep.h)

#define SCOUT_ACT_NONE          0U
#define SCOUT_ACT_BURST         1U
#define SCOUT_ACT_WAKE          2U
#define SCOUT_ACT_FAULT         3U  // SCOUT_BAD_READS readings in a row the ADC didn't give

// ---- wire structs, little endian (the SoM's userspace driver reads these) ----
typedef struct {
  uint16_t v[SCOUT_KEY_COUNT];
} scout_config_t;

typedef struct __attribute__((packed)) {
  uint16_t age_min;     // minutes since parking (since the SoM went off when the park age isn't known)
  uint16_t mv;          // held voltage (2 s median)
  int8_t temp_c;        // panda die temperature, SCOUT_TEMP_UNKNOWN if none
  uint8_t mark;         // 0..3: 30 min, 2 h, 6 h, 24 h
} scout_mark_t;

#define SCOUT_CRANK_AWAKE   (1U << 0)   // taken while the SoM was on or booting
#define SCOUT_CRANK_WOKE    (1U << 1)   // this crank woke the SoM

typedef struct __attribute__((packed)) {
  uint32_t at_s;        // seconds after the SoM went off (awake: after the wake)
  uint16_t dip_mv;      // lowest 100 ms median
  uint16_t rest_mv;     // held voltage just before
  uint16_t below_ms;    // time under the crank line in all (max(crank_mv, rest - 1.0 V))
  int8_t temp_c;
  uint8_t flags;
} scout_crank_t;

typedef struct __attribute__((packed)) {
  uint8_t version;          // SCOUT_PROTO_VERSION
  uint8_t n_marks;
  uint8_t n_cranks;         // total recorded this session; the last SCOUT_CRANKS are kept
  uint8_t n_log;
  uint32_t seq;             // the sleep these belong to
  uint16_t park_age_min;    // as armed (SCOUT_PARK_AGE_UNKNOWN if not)
  uint16_t log_every_min;   // doubles each time the log fills
  scout_mark_t marks[SCOUT_MARKS];
  scout_crank_t cranks[SCOUT_CRANKS];
  uint16_t log[SCOUT_LOG_LEN];   // held voltage, from the moment the SoM went off
  uint32_t crc32;           // of everything before it
} scout_readings_t;

typedef struct __attribute__((packed)) {
  uint8_t version;          // SCOUT_PROTO_VERSION
  uint8_t reason;           // SCOUT_WAKE_*: why the SoM is on
  uint8_t flags;            // SCOUT_ST_*
  uint8_t reset_count;      // panda resets since that wake (pandad resets it at every start)
  uint32_t seq;             // sleeps since the panda last lost power
  uint32_t now_s;           // the panda's clock: seconds since it last lost power
  uint32_t woke_at_s;       // the clock at that wake
  uint32_t slept_s;         // how long that sleep was
  uint16_t wake_mv;         // voltage that woke it
  uint16_t min_mv;          // during that sleep
  uint16_t max_mv;
  uint16_t timer_skips;     // timer wakes skipped for low voltage
  uint16_t bursts;          // fast-sample bursts during that sleep
  uint16_t voltage_mv;      // now
  uint8_t step_backoff;     // 0 none .. SCOUT_STEP_BACKOFF_MAX
  uint8_t arm_ttl_s;        // seconds the arming has left, 0 if not armed
  uint16_t config[SCOUT_KEY_COUNT];   // what a sleep starting now would use
} scout_status_t;

#define SCOUT_ST_ARMED          (1U << 0)   // the SoM armed; config[] is its
#define SCOUT_ST_DEEP           (1U << 1)   // that sleep really entered stop mode (PWR STOPF seen after a WFI)
#define SCOUT_ST_ARMED_SLEEP    (1U << 2)   // that sleep used the SoM's config, not the defaults
#define SCOUT_ST_READINGS       (1U << 3)   // readings belong to that sleep
#define SCOUT_ST_RECORD_LOST    (1U << 4)   // the record didn't check and was started again
#define SCOUT_ST_BOOT_OK        (1U << 5)   // the SoM said it booted healthy since that wake (SCOUT_REQ_BOOT_OK)
#define SCOUT_ST_GUARD          (1U << 6)   // that sleep was a guard sleep: the SoM was held in reset
#define SCOUT_ST_HUNG           (1U << 7)   // the SoM hung (no boot ok, or a shutdown that never ended); on the four it can't be held

// SCOUT_REQ_INFO: what the status has no room for. A request of its own, so
// SCOUT_PROTO_VERSION and the status stay as they are; firmware without it answers nothing.
typedef struct __attribute__((packed)) {
  uint8_t version;          // SCOUT_PROTO_VERSION
  uint8_t rekicks;          // panda resets this wake to kick a SoM that didn't come on (the four, scout_kick_t)
  uint16_t som_on_s;        // seconds from the wake to the SoM's GPIO high; SCOUT_SOM_ON_UNKNOWN: not seen yet, or not a sleep wake
  uint8_t fault;            // what went wrong in the last fault wake (sleep.h SCOUT_FAULT_*)
  uint8_t fault_wakes;      // fault wakes in a row
  uint16_t current_ma;      // the input current now (the four's panda measures it; 0 on the 3X)
  uint32_t stops;           // WFIs that really entered stop mode, last sleep
  uint8_t hw_type;          // the panda's board (comma's HW_TYPE_*: 9 tres, 10 cuatro)
  uint8_t features;         // SCOUT_FEAT_*; 0 from a build before it (the byte was padding)
  uint8_t pad[2];
} scout_info_t;

// Step wakes, kept across sleeps so a car that steps its voltage for no reason backs off.
typedef struct {
  uint32_t last_s[3];       // the panda clock at the last three step wakes, newest first
  uint8_t level;            // 0..SCOUT_STEP_BACKOFF_MAX
  uint8_t day_count;        // step wakes since day_start_s
  uint8_t pad[2];
  uint32_t until_s;         // no step trigger before this (the back-off, or the day's cap)
  uint32_t day_start_s;     // the cap's 24 h window (0: none yet)
} scout_step_hist_t;

// ---- small helpers (no libc on the panda) ----

static inline uint16_t scout_clamp16(uint32_t x, uint32_t lo, uint32_t hi) {
  uint32_t r = x;
  if (r < lo) {
    r = lo;
  }
  if (r > hi) {
    r = hi;
  }
  return (uint16_t)r;
}

static inline void scout_zero(void *p, uint32_t n) {
  uint8_t *b = (uint8_t *)p;
  for (uint32_t i = 0U; i < n; i++) {
    b[i] = 0U;
  }
}

static inline uint32_t scout_crc32(const void *data, uint32_t len) {
  const uint8_t *b = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFU;
  for (uint32_t i = 0U; i < len; i++) {
    crc ^= b[i];
    for (uint8_t k = 0U; k < 8U; k++) {
      crc = ((crc & 1U) != 0U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
    }
  }
  return ~crc;
}

// CRC-16/CCITT-FALSE over the config values, low byte first: the SoM sends it with ARM so
// a half-written config is never armed
static inline uint16_t scout_config_crc(const scout_config_t *c) {
  uint16_t crc = 0xFFFFU;
  for (uint32_t i = 0U; i < SCOUT_KEY_COUNT; i++) {
    for (uint32_t j = 0U; j < 2U; j++) {
      crc ^= (uint16_t)(((uint32_t)(c->v[i] >> (8U * j)) & 0xFFU) << 8);
      for (uint8_t k = 0U; k < 8U; k++) {
        crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

static inline void scout_config_defaults(scout_config_t *c) {
  c->v[SCOUT_KEY_WAKE_MV] = SCOUT_DEFAULT_WAKE_MV;
  c->v[SCOUT_KEY_CRANK_MV] = SCOUT_DEFAULT_CRANK_MV;
  c->v[SCOUT_KEY_STEP_MV] = SCOUT_DEFAULT_STEP_MV;
  c->v[SCOUT_KEY_TIMER_MIN] = SCOUT_DEFAULT_TIMER_MIN;
  c->v[SCOUT_KEY_TIMER_MIN_MV] = SCOUT_DEFAULT_TIMER_MIN_MV;
  c->v[SCOUT_KEY_FLAGS] = SCOUT_DEFAULT_FLAGS;
  c->v[SCOUT_KEY_PARK_AGE_MIN] = SCOUT_PARK_AGE_UNKNOWN;
}

// Pulls every value inside its limits. The floors can't be lowered by the SoM.
static inline void scout_config_clamp(scout_config_t *c) {
  c->v[SCOUT_KEY_WAKE_MV] = scout_clamp16(c->v[SCOUT_KEY_WAKE_MV], SCOUT_WAKE_MV_MIN, SCOUT_WAKE_MV_MAX);
  c->v[SCOUT_KEY_CRANK_MV] = scout_clamp16(c->v[SCOUT_KEY_CRANK_MV], SCOUT_CRANK_MV_MIN, SCOUT_CRANK_MV_MAX);
  c->v[SCOUT_KEY_STEP_MV] = scout_clamp16(c->v[SCOUT_KEY_STEP_MV], SCOUT_STEP_MV_MIN, SCOUT_STEP_MV_MAX);
  if (c->v[SCOUT_KEY_TIMER_MIN] == 0U) {
    c->v[SCOUT_KEY_FLAGS] &= (uint16_t)~SCOUT_F_TIMER;
  } else {
    c->v[SCOUT_KEY_TIMER_MIN] = scout_clamp16(c->v[SCOUT_KEY_TIMER_MIN], SCOUT_TIMER_MIN_MIN, SCOUT_TIMER_MIN_MAX);
  }
  c->v[SCOUT_KEY_TIMER_MIN_MV] = scout_clamp16(c->v[SCOUT_KEY_TIMER_MIN_MV], SCOUT_TIMER_FLOOR_MV, SCOUT_TIMER_MV_MAX);
  c->v[SCOUT_KEY_FLAGS] &= SCOUT_F_ALL;
  // any park age is taken as given: it only places the rest marks
}

static inline void scout_readings_seal(scout_readings_t *r) {
  r->crc32 = scout_crc32(r, (uint32_t)sizeof(*r) - 4U);
}

// median of up to SCOUT_RING values (insertion sort on a copy)
static inline uint16_t scout_median(const uint16_t *v, uint32_t n) {
  uint16_t s[SCOUT_BURST_BLOCK];
  uint32_t m = (n > SCOUT_BURST_BLOCK) ? SCOUT_BURST_BLOCK : n;
  for (uint32_t i = 0U; i < m; i++) {
    uint16_t x = v[i];
    uint32_t j = i;
    while ((j > 0U) && (s[j - 1U] > x)) {
      s[j] = s[j - 1U];
      j--;
    }
    s[j] = x;
  }
  return (m == 0U) ? 0U : s[m / 2U];
}

// ---- a burst: 3 s at 1 kHz, looking for a crank ----

// A crank is a dip and a recovery:
// - the dip: 100 ms in all under the crank line, max(crank_mv, rest - 1.0 V). In all, not in one
//   run, so compression ripple around the line still counts; relative to the rest, so a crank
//   that only reaches 11.3 V from a 12.6 V rest still counts;
// - the recovery: a 100 ms median after the dip at least 0.7 V over it (the engine caught). So
//   a battery that rests under the line (10.8 V) is never a crank, and neither is a slow sag.
typedef struct {
  uint16_t block[SCOUT_BURST_BLOCK];
  uint32_t n;               // readings so far
  uint16_t crank_mv;
  uint16_t rest_mv;
  uint16_t line_mv;         // max(crank_mv, rest - SCOUT_CRANK_REL_MV)
  uint16_t dip_mv;          // lowest block median
  uint32_t below_ms;        // time under the line, in all
  bool recovered;           // a block median after the dip came back SCOUT_CRANK_RECOVER_MV over it
} scout_burst_t;

static inline uint16_t scout_crank_line(uint16_t rest_mv, uint16_t crank_mv) {
  // a rest over a full battery's (a charger, the engine) is taken as a full battery's
  uint32_t rest = (rest_mv > SCOUT_CRANK_REST_MAX_MV) ? SCOUT_CRANK_REST_MAX_MV : rest_mv;
  uint32_t rel = (rest > SCOUT_CRANK_REL_MV) ? (rest - SCOUT_CRANK_REL_MV) : 0U;
  return (uint16_t)((rel > crank_mv) ? rel : crank_mv);
}

static inline void scout_burst_begin(scout_burst_t *b, uint16_t rest_mv, uint16_t crank_mv) {
  scout_zero(b, (uint32_t)sizeof(*b));
  b->rest_mv = rest_mv;
  b->crank_mv = crank_mv;
  b->line_mv = scout_crank_line(rest_mv, crank_mv);
  b->dip_mv = 0xFFFFU;
}

static inline bool scout_burst_dipped(const scout_burst_t *b) {
  return (b->below_ms >= SCOUT_CRANK_MS) && (b->dip_mv < b->line_mv);
}

static inline void scout_burst_feed(scout_burst_t *b, uint16_t mv) {
  b->block[b->n % SCOUT_BURST_BLOCK] = mv;
  b->n++;
  if (mv < b->line_mv) {
    b->below_ms++;
  }
  if ((b->n % SCOUT_BURST_BLOCK) == 0U) {
    uint16_t med = scout_median(b->block, SCOUT_BURST_BLOCK);
    if (med < b->dip_mv) {
      b->dip_mv = med;
    } else if (scout_burst_dipped(b) && ((uint32_t)med >= ((uint32_t)b->dip_mv + SCOUT_CRANK_RECOVER_MV))) {
      b->recovered = true;
    } else {
    }
  }
}

static inline bool scout_burst_done(const scout_burst_t *b) {
  return b->n >= SCOUT_BURST_MS;
}

static inline bool scout_burst_is_crank(const scout_burst_t *b) {
  return scout_burst_dipped(b) && b->recovered;
}

// Does this reading start a burst? `held` is the 2 s median before it. Outside a hold-off: a
// fall of 0.4 V, or a crossing of crank_mv from clearly over it. In a hold-off (just after a
// burst), only a big dip: the crossing, or a fall of SCOUT_CRANK_REL_MV. A reading under a
// held voltage that is itself under the line (a flat battery) starts nothing.
static inline bool scout_burst_starts(uint16_t mv, uint16_t held, uint16_t crank_mv, bool holdoff) {
  bool cross = (mv < crank_mv) && ((uint32_t)held >= ((uint32_t)crank_mv + SCOUT_CRANK_HYST_MV));
  bool big = ((uint32_t)mv + SCOUT_CRANK_REL_MV) < held;
  bool fall = ((uint32_t)mv + SCOUT_FALL_MV) < held;
  return cross || big || (!holdoff && fall);
}

// ---- the 4 Hz logic while the SoM is off ----

typedef struct {
  scout_config_t cfg;
  scout_readings_t *rd;
  scout_step_hist_t *hist;
  uint32_t clock0_s;        // the panda clock when the SoM went off
  uint32_t now_ms;          // since then
  uint16_t ring[SCOUT_RING];
  uint32_t ring_len;
  uint32_t ring_pos;
  uint16_t held_mv;
  uint32_t engine_count;
  int32_t base_mv;
  uint32_t step_count;
  uint32_t burst_ok_ms;     // only a big dip starts a burst before this
  uint32_t crank_wait_ms;   // a dip with no recovery yet: a crank if it recovers before this
  uint32_t recover_count;
  uint32_t bad_reads;       // ADC readings in a row that weren't given
  scout_crank_t crank_pending;
  uint32_t next_timer_ms;
  uint32_t next_log_ms;
  uint16_t timer_skips;
  uint16_t bursts;
  uint16_t min_mv;
  uint16_t max_mv;
  uint8_t marks_done;
  uint8_t reason;           // set with SCOUT_ACT_WAKE
  uint16_t wake_mv;
  int8_t temp_c;
} scout_wake_t;

static const uint16_t scout_mark_min[SCOUT_MARKS] = {30U, 120U, 360U, 1440U};

static inline uint32_t scout_wake_clock_s(const scout_wake_t *w) {
  return w->clock0_s + (w->now_ms / 1000U);
}

static inline bool scout_step_allowed(const scout_wake_t *w) {
  return scout_wake_clock_s(w) >= w->hist->until_s;
}

// Counts a step wake, and starts or lengthens the back-off when they come too often: 3 in an
// hour, or SCOUT_STEP_DAY_MAX in the day's window (46 a day, 31 minutes apart, never makes 3
// in an hour).
static inline void scout_step_record(scout_step_hist_t *h, uint32_t now_s) {
  if ((h->last_s[0] != 0U) && ((now_s - h->last_s[0]) >= SCOUT_STEP_FORGET_S)) {
    h->level = 0U;
  }
  if ((h->day_start_s == 0U) || ((now_s - h->day_start_s) >= SCOUT_STEP_FORGET_S)) {
    h->day_start_s = (now_s == 0U) ? 1U : now_s;
    h->day_count = 0U;
  }
  if (h->day_count < 0xFFU) {
    h->day_count++;
  }
  if ((h->day_count >= SCOUT_STEP_DAY_MAX) && (h->until_s < (h->day_start_s + SCOUT_STEP_FORGET_S))) {
    h->until_s = h->day_start_s + SCOUT_STEP_FORGET_S;
  }
  h->last_s[2] = h->last_s[1];
  h->last_s[1] = h->last_s[0];
  h->last_s[0] = (now_s == 0U) ? 1U : now_s;
  if ((h->last_s[2] != 0U) && ((now_s - h->last_s[2]) < SCOUT_STEP_WINDOW_S)) {
    uint32_t hours = 1UL << h->level;
    uint32_t until = now_s + (hours * 3600U);
    if (until > h->until_s) {
      h->until_s = until;
    }
    if (h->level < SCOUT_STEP_BACKOFF_MAX) {
      h->level++;
    }
    h->last_s[1] = 0U;
    h->last_s[2] = 0U;
  }
}

static inline void scout_wake_init(scout_wake_t *w, const scout_config_t *cfg, scout_readings_t *rd,
                                   scout_step_hist_t *hist, uint32_t clock_s, uint32_t seq) {
  scout_zero(w, (uint32_t)sizeof(*w));
  w->cfg = *cfg;
  scout_config_clamp(&w->cfg);
  w->rd = rd;
  w->hist = hist;
  w->clock0_s = clock_s;
  w->min_mv = 0xFFFFU;
  w->temp_c = SCOUT_TEMP_UNKNOWN;
  w->next_timer_ms = (uint32_t)w->cfg.v[SCOUT_KEY_TIMER_MIN] * 60000U;
  if ((w->cfg.v[SCOUT_KEY_FLAGS] & SCOUT_F_STEP_WAS_GOOD) != 0U) {
    scout_zero(hist, (uint32_t)sizeof(*hist));
  }
  if ((hist->last_s[0] != 0U) && ((clock_s - hist->last_s[0]) >= SCOUT_STEP_FORGET_S)) {
    hist->level = 0U;
  }

  scout_zero(rd, (uint32_t)sizeof(*rd));
  rd->version = SCOUT_PROTO_VERSION;
  rd->seq = seq;
  rd->park_age_min = w->cfg.v[SCOUT_KEY_PARK_AGE_MIN];
  rd->log_every_min = SCOUT_LOG_EVERY_MIN;
  // marks the SoM was awake for are its own to take
  for (uint32_t i = 0U; i < SCOUT_MARKS; i++) {
    if ((rd->park_age_min != SCOUT_PARK_AGE_UNKNOWN) && (rd->park_age_min >= scout_mark_min[i])) {
      w->marks_done |= (uint8_t)(1U << i);
    }
  }
  scout_readings_seal(rd);
}

static inline void scout_wake_put_crank(scout_readings_t *rd, const scout_crank_t *c) {
  rd->cranks[rd->n_cranks % SCOUT_CRANKS] = *c;
  if (rd->n_cranks < 0xFFU) {
    rd->n_cranks++;
  }
  scout_readings_seal(rd);
}

static inline void scout_wake_add_crank(scout_readings_t *rd, const scout_burst_t *b, uint32_t at_s, int8_t temp_c, uint8_t flags) {
  scout_crank_t c;
  c.at_s = at_s;
  c.dip_mv = b->dip_mv;
  c.rest_mv = b->rest_mv;
  c.below_ms = (uint16_t)((b->below_ms > 0xFFFFU) ? 0xFFFFU : b->below_ms);
  c.temp_c = temp_c;
  c.flags = flags;
  scout_wake_put_crank(rd, &c);
}

static inline uint8_t scout_wake_now(scout_wake_t *w, uint8_t reason, uint16_t mv) {
  w->reason = reason;
  w->wake_mv = mv;
  if (reason == SCOUT_WAKE_STEP) {
    scout_step_record(w->hist, scout_wake_clock_s(w));
  }
  return SCOUT_ACT_WAKE;
}

static inline void scout_wake_readings(scout_wake_t *w) {
  scout_readings_t *rd = w->rd;
  uint32_t now_min = w->now_ms / 60000U;
  bool changed = false;

  // the log: one held reading every log_every_min, from the first; when it fills, every other one goes
  if (w->now_ms >= w->next_log_ms) {
    if (rd->n_log >= SCOUT_LOG_LEN) {
      for (uint32_t i = 0U; i < (SCOUT_LOG_LEN / 2U); i++) {
        rd->log[i] = rd->log[2U * i];
      }
      rd->n_log = (uint8_t)(SCOUT_LOG_LEN / 2U);
      rd->log_every_min = (uint16_t)(rd->log_every_min * 2U);
    }
    if ((uint32_t)rd->n_log * rd->log_every_min <= now_min) {
      rd->log[rd->n_log] = w->held_mv;
      rd->n_log++;
    }
    w->next_log_ms = (uint32_t)rd->n_log * rd->log_every_min * 60000U;
    changed = true;
  }

  // rest marks: 30 min, 2, 6 and 24 h after parking
  uint32_t age_min = (rd->park_age_min == SCOUT_PARK_AGE_UNKNOWN) ? now_min : (rd->park_age_min + now_min);
  for (uint32_t i = 0U; i < SCOUT_MARKS; i++) {
    if (((w->marks_done & (1U << i)) == 0U) && (age_min >= scout_mark_min[i]) && (rd->n_marks < SCOUT_MARKS)) {
      scout_mark_t *m = &rd->marks[rd->n_marks];
      m->age_min = (uint16_t)((age_min > 0xFFFFU) ? 0xFFFFU : age_min);
      m->mv = w->held_mv;
      m->temp_c = w->temp_c;
      m->mark = (uint8_t)i;
      rd->n_marks++;
      w->marks_done |= (uint8_t)(1U << i);
      changed = true;
    }
  }
  if (changed) {
    scout_readings_seal(rd);
  }
}

// One reading, every SCOUT_SAMPLE_MS. Returns SCOUT_ACT_*; with SCOUT_ACT_WAKE, w->reason says why.
// mv 0 is a reading the ADC didn't give (the panda runs from this rail, so 0 V is never real):
// it is skipped, only the backstop runs, and SCOUT_BAD_READS in a row return SCOUT_ACT_FAULT.
static inline uint8_t scout_wake_sample(scout_wake_t *w, uint16_t mv, int8_t temp_c) {
  const uint16_t flags = w->cfg.v[SCOUT_KEY_FLAGS];
  uint8_t act = SCOUT_ACT_NONE;
  bool first = (w->ring_len == 0U);

  if (mv == 0U) {
    w->bad_reads++;
    if (w->now_ms >= SCOUT_MAX_ASLEEP_MS) {
      act = scout_wake_now(w, SCOUT_WAKE_MAX_ASLEEP, w->held_mv);
    } else if (w->bad_reads >= SCOUT_BAD_READS) {
      w->bad_reads = 0U;
      act = SCOUT_ACT_FAULT;
    } else {
    }
    w->now_ms += SCOUT_SAMPLE_MS;
    return act;
  }
  w->bad_reads = 0U;

  if (temp_c != SCOUT_TEMP_UNKNOWN) {
    w->temp_c = temp_c;
  }
  w->ring[w->ring_pos] = mv;
  w->ring_pos = (w->ring_pos + 1U) % SCOUT_RING;
  if (w->ring_len < SCOUT_RING) {
    w->ring_len++;
  }
  uint16_t prev_held = w->held_mv;
  w->held_mv = scout_median(w->ring, w->ring_len);
  if (first) {
    prev_held = w->held_mv;
    w->base_mv = (int32_t)w->held_mv;
  }
  if (mv < w->min_mv) {
    w->min_mv = mv;
  }
  if (mv > w->max_mv) {
    w->max_mv = mv;
  }

  scout_wake_readings(w);

  // the backstop: whatever else happens, the SoM comes on after a day and an hour
  if (w->now_ms >= SCOUT_MAX_ASLEEP_MS) {
    act = scout_wake_now(w, SCOUT_WAKE_MAX_ASLEEP, mv);
  }

  // engine running: the alternator holds the line for 2 s
  if (act == SCOUT_ACT_NONE) {
    w->engine_count = (mv >= w->cfg.v[SCOUT_KEY_WAKE_MV]) ? (w->engine_count + 1U) : 0U;
    if (((flags & SCOUT_F_ENGINE) != 0U) && (w->engine_count >= SCOUT_ENGINE_SAMPLES)) {
      act = scout_wake_now(w, SCOUT_WAKE_ENGINE, mv);
    }
  }

  // a dip the last burst saw, still waiting for the engine to catch (a crank longer than the burst)
  if ((act == SCOUT_ACT_NONE) && (w->crank_wait_ms != 0U)) {
    if (w->now_ms >= w->crank_wait_ms) {
      w->crank_wait_ms = 0U;
      w->recover_count = 0U;
    } else if ((uint32_t)mv >= ((uint32_t)w->crank_pending.dip_mv + SCOUT_CRANK_RECOVER_MV)) {
      w->recover_count++;
      if (w->recover_count >= SCOUT_STEP_SAMPLES) {
        scout_wake_put_crank(w->rd, &w->crank_pending);
        w->crank_wait_ms = 0U;
        act = scout_wake_now(w, SCOUT_WAKE_CRANK, w->crank_pending.dip_mv);
      }
    } else {
      w->recover_count = 0U;
    }
  }

  // a fast fall: look closer, it may be the starter
  if ((act == SCOUT_ACT_NONE) && ((flags & SCOUT_F_CRANK) != 0U) && !first && (w->crank_wait_ms == 0U)) {
    if (scout_burst_starts(mv, prev_held, w->cfg.v[SCOUT_KEY_CRANK_MV], w->now_ms < w->burst_ok_ms)) {
      act = SCOUT_ACT_BURST;
    }
  }

  // a step: a car module woke (unlock, door). Held 0.5 s, against a slow baseline. Not under a
  // very low rest: there only the engine and a real crank wake it
  // (and not while a crank's dip waits for its recovery: that fall is the starter's)
  if ((act == SCOUT_ACT_NONE) && !first && (w->crank_wait_ms == 0U)) {
    int32_t d = (int32_t)mv - w->base_mv;
    int32_t step = (int32_t)w->cfg.v[SCOUT_KEY_STEP_MV];
    // a rise to the engine line is the engine's, 2 s later
    bool engine_line = ((flags & SCOUT_F_ENGINE) != 0U) && (mv >= w->cfg.v[SCOUT_KEY_WAKE_MV]);
    bool up = ((flags & SCOUT_F_STEP_UP) != 0U) && (d >= step) && !engine_line;
    bool down = ((flags & SCOUT_F_STEP_DOWN) != 0U) && (d <= -step);
    bool settled = w->now_ms >= SCOUT_BASE_SETTLE_MS;
    // a big rise (an alternator under the engine line) passes the back-off and the day's cap
    bool big = up && ((d >= (int32_t)SCOUT_STEP_BIG_MV) || (mv >= SCOUT_STEP_BIG_ABS_MV));
    bool low_rest = w->base_mv < (int32_t)SCOUT_LOW_REST_MV;
    if ((up || down) && settled && !low_rest && (big || scout_step_allowed(w))) {
      w->step_count++;
      if (w->step_count >= SCOUT_STEP_SAMPLES) {
        act = scout_wake_now(w, SCOUT_WAKE_STEP, mv);
      }
    } else {
      w->step_count = 0U;
      // follows in about 16 s once settled, 2 s before (the voltage recovers after the SoM's load goes)
      int32_t div = settled ? 64 : 8;
      w->base_mv += ((int32_t)w->held_mv - w->base_mv) / div;
    }
  }

  // the timer, only above the line (never under 12.1 V, so never under a very low rest),
  // unless the SoM said the voltage means nothing here (SCOUT_F_TIMER_ANY_MV)
  if ((act == SCOUT_ACT_NONE) && ((flags & SCOUT_F_TIMER) != 0U) && (w->now_ms >= w->next_timer_ms)) {
    bool any_mv = (flags & SCOUT_F_TIMER_ANY_MV) != 0U;
    if (any_mv || ((w->held_mv >= w->cfg.v[SCOUT_KEY_TIMER_MIN_MV]) && (w->held_mv >= SCOUT_LOW_REST_MV))) {
      act = scout_wake_now(w, SCOUT_WAKE_TIMER, mv);
    } else {
      if (w->timer_skips < 0xFFFFU) {
        w->timer_skips++;
      }
      w->next_timer_ms += (uint32_t)w->cfg.v[SCOUT_KEY_TIMER_MIN] * 60000U;
    }
  }

  if (act != SCOUT_ACT_BURST) {
    w->now_ms += SCOUT_SAMPLE_MS;
  }
  return act;
}

// After a burst started by scout_wake_sample. The burst took SCOUT_BURST_MS of wall time.
static inline uint8_t scout_wake_burst_result(scout_wake_t *w, const scout_burst_t *b) {
  uint8_t act = SCOUT_ACT_NONE;
  if (w->bursts < 0xFFFFU) {
    w->bursts++;
  }
  w->now_ms += SCOUT_SAMPLE_MS + SCOUT_BURST_MS;
  w->burst_ok_ms = w->now_ms + SCOUT_BURST_HOLDOFF_MS;
  if (scout_burst_is_crank(b)) {
    scout_wake_add_crank(w->rd, b, scout_wake_clock_s(w) - w->clock0_s, w->temp_c, SCOUT_CRANK_WOKE);
    act = scout_wake_now(w, SCOUT_WAKE_CRANK, b->dip_mv);
  } else if (scout_burst_dipped(b)) {
    // the starter still turning when the burst ended: a crank if it comes back up soon
    scout_crank_t *c = &w->crank_pending;
    c->at_s = scout_wake_clock_s(w) - w->clock0_s;
    c->dip_mv = b->dip_mv;
    c->rest_mv = b->rest_mv;
    c->below_ms = (uint16_t)((b->below_ms > 0xFFFFU) ? 0xFFFFU : b->below_ms);
    c->temp_c = w->temp_c;
    c->flags = SCOUT_CRANK_WOKE;
    w->crank_wait_ms = w->now_ms + SCOUT_CRANK_WAIT_MS;
    w->recover_count = 0U;
  } else {
  }
  return act;
}

// A burst asked for but not taken (a degraded sleep: no full clock): the time a sample took
static inline uint8_t scout_wake_no_burst(scout_wake_t *w) {
  w->now_ms += SCOUT_SAMPLE_MS;
  w->burst_ok_ms = w->now_ms + SCOUT_BURST_HOLDOFF_MS;
  return SCOUT_ACT_NONE;
}

// ---- while the SoM is on: watch for a crank at 8 Hz, so it can be measured ----

typedef struct {
  uint16_t ring[SCOUT_RING];
  uint32_t ring_len;
  uint32_t ring_pos;
  uint32_t holdoff;         // ticks
} scout_watch_t;

#define SCOUT_WATCH_HOLDOFF_TICKS 80U   // 10 s at 8 Hz

// One reading at 8 Hz. True: start a burst now. In the hold-off only a big dip starts one
// (scout_burst_starts), so a crank right after a door dip is still measured.
static inline bool scout_watch_tick(scout_watch_t *s, uint16_t mv, uint16_t crank_mv, uint16_t *rest_mv) {
  bool burst = false;
  uint16_t held = scout_median(s->ring, s->ring_len);
  if (s->holdoff > 0U) {
    s->holdoff--;
  }
  if ((s->ring_len >= SCOUT_RING) && (mv != 0U) && scout_burst_starts(mv, held, crank_mv, s->holdoff > 0U)) {
    burst = true;
    *rest_mv = held;
    s->holdoff = SCOUT_WATCH_HOLDOFF_TICKS;
  }
  s->ring[s->ring_pos] = mv;
  s->ring_pos = (s->ring_pos + 1U) % SCOUT_RING;
  if (s->ring_len < SCOUT_RING) {
    s->ring_len++;
  }
  return burst;
}

// ---- the boot guard: a SoM that hangs after one of the panda's own wakes ----
//
// After a sleep wake the SoM's GPIO is high whether it booted or hung, so the 1 Hz check
// never sees it off and the panda would never sleep again. The SoM sends SCOUT_REQ_BOOT_OK
// once its software is up (and again until the panda shows it). If it
// hasn't within SCOUT_BOOT_GUARD_S, the panda holds the SoM in reset and sleeps
// (board/scout/sleep.h). Once per wake.
//
// Only after a timer, step or backstop wake: the wakes a parked car gets. Never after an
// engine, crank, ignition or som_on wake, and never once this wake shows any sign of
// driving: the ignition line, a crank measured while the SoM is on, the voltage at the wake
// line the last sleep used, or SCOUT_GUARD_REST_MV over the rest voltage held just before
// the wake (an alternator that charges under the wake line). One sign turns the guard off
// for the rest of the wake: a smart alternator can fall back to the rest voltage while the
// car drives, so no later reading can say the drive is over. A cold power-on or a panda
// reset while asleep has no guard: those boots aren't the panda's own wakes, and a bench
// session starts that way.
//
// Lives in the backup SRAM record: pandad resets the panda at every start.

#define SCOUT_GUARD_IDLE        0U  // nothing to watch: not such a wake, boot ok, driving, or already fired
#define SCOUT_GUARD_WATCHING    1U

typedef struct {
  uint32_t from_s;          // the wake
  uint16_t line_mv;         // the wake line the last sleep used (0: not known, the engine counts as on)
  uint16_t rest_mv;         // held voltage just before the wake (0: not known)
  uint8_t state;            // SCOUT_GUARD_*
  uint8_t pad[3];
} scout_guard_t;

// The wakes a parked car gets. Not engine, crank, ignition, som_on, power_on, panda_reset, fault.
static inline bool scout_guard_applies(uint8_t reason) {
  return (reason == SCOUT_WAKE_STEP) || (reason == SCOUT_WAKE_TIMER) || (reason == SCOUT_WAKE_MAX_ASLEEP);
}

// When a sleep starts: the line its engine wake uses. Nothing is watched while asleep.
static inline void scout_guard_sleep(scout_guard_t *g, uint16_t line_mv) {
  g->line_mv = line_mv;
  g->rest_mv = 0U;
  g->state = SCOUT_GUARD_IDLE;
  g->from_s = 0U;
}

// At the wake, before the reset that turns the SoM on. rest_mv: the held voltage then.
static inline void scout_guard_wake(scout_guard_t *g, uint8_t reason, uint32_t woke_at_s, uint16_t rest_mv) {
  g->from_s = woke_at_s;
  g->rest_mv = rest_mv;
  g->state = scout_guard_applies(reason) ? SCOUT_GUARD_WATCHING : SCOUT_GUARD_IDLE;
}

static inline bool scout_guard_driving(const scout_guard_t *g, uint16_t mv, bool ignition, bool crank) {
  bool charging = (g->rest_mv != 0U) && ((uint32_t)mv >= ((uint32_t)g->rest_mv + SCOUT_GUARD_REST_MV));
  return ignition || crank || (mv >= g->line_mv) || charging;
}

// Once a second while the SoM is on. crank: a crank was measured since the last tick.
// True once: hold the SoM in reset and sleep now.
static inline bool scout_guard_tick(scout_guard_t *g, uint32_t now_s, uint16_t mv, bool ignition, bool crank, bool boot_ok) {
  bool guard = false;
  if (g->state == SCOUT_GUARD_WATCHING) {
    if (boot_ok || scout_guard_driving(g, mv, ignition, crank)) {
      g->state = SCOUT_GUARD_IDLE;
    } else if ((now_s - g->from_s) >= SCOUT_BOOT_GUARD_S) {
      g->state = SCOUT_GUARD_IDLE;
      guard = true;
    } else {
    }
  }
  return guard;
}

// ---- a SoM that hangs while it shuts down ----
//
// It armed, so it meant to power off, but its GPIO stays high and nothing (no heartbeat, no
// Scout request) has come for SCOUT_SHUTDOWN_HANG_S. The panda holds it in reset and sleeps
// with the armed config (3X only, sleep.h).
#define SCOUT_SHUTDOWN_HANG_S   300U

static inline bool scout_shutdown_hung(bool armed, bool som_gpio, uint32_t heartbeat_age_s, uint32_t since_request_s) {
  return armed && som_gpio && (heartbeat_age_s >= SCOUT_SHUTDOWN_HANG_S) && (since_request_s >= SCOUT_SHUTDOWN_HANG_S);
}

// ---- a SoM that doesn't come on after a wake (the comma four) ----
//
// Every wake from a sleep is a panda reset, and comma's init then holds the bootkick lines.
// On the four those are the power key (PA0) and DC_IN_EN_N (PC11), whose falling edge gives
// the DC_IN rising edge that wakes the SoM from ship mode (cuatro.h). If that edge doesn't
// turn the SoM on, a sleeping four would sit off until the next
// wake. So: SCOUT_REKICK_S after the wake, the SoM's GPIO never seen high and the input
// current that of a SoM that is off, the panda resets itself again, which releases the
// lines and kicks again. At most SCOUT_REKICK_MAX times per wake, SCOUT_REKICK_S apart.
// After that the ordinary sleep entry (5 minutes with the SoM off) sleeps on the defaults,
// and the next wake tries again.
//
// The current check keeps a kick away from a SoM that is booting but hasn't raised its GPIO
// yet: booting, it draws hundreds of mA; off, a few (the off-state floor is near the ADC's
// zero, so 0 counts as off). Only the four kicks again: the 3X can't read its current, and
// comma's init and bootkick_tick stay its only kicks, as before. The time to the SoM's GPIO
// is kept on both boards (SCOUT_REQ_INFO), for the bench's boot timing.
//
// Only after the panda's own wakes from a sleep: never after a power-on (an EDL session on
// the auxiliary port starts with one) or a reset by the SoM (pandad).
//
// Lives in the backup SRAM record: the kick is itself a panda reset.
#define SCOUT_REKICK_S          60U
#define SCOUT_REKICK_MAX        3U
#define SCOUT_REKICK_OFF_MA     50U         // under this the SoM is off (about 0.6 W at 12 V)
#define SCOUT_SOM_ON_UNKNOWN    0xFFFFU

#define SCOUT_KICK_IDLE         0U
#define SCOUT_KICK_WATCHING     1U

typedef struct {
  uint32_t from_s;          // the wake
  uint16_t som_on_s;        // seconds from the wake to the SoM's GPIO high (SCOUT_SOM_ON_UNKNOWN: not yet)
  uint8_t state;            // SCOUT_KICK_*
  uint8_t rekicks;          // resets done this wake
} scout_kick_t;

// The panda's own wakes from a sleep. Not power_on, panda_reset (the SoM is on), som_on, none.
static inline bool scout_kick_applies(uint8_t reason) {
  return (reason == SCOUT_WAKE_ENGINE) || (reason == SCOUT_WAKE_CRANK) || (reason == SCOUT_WAKE_STEP) ||
         (reason == SCOUT_WAKE_TIMER) || (reason == SCOUT_WAKE_MAX_ASLEEP) || (reason == SCOUT_WAKE_IGNITION) ||
         (reason == SCOUT_WAKE_FAULT);
}

static inline void scout_kick_clear(scout_kick_t *k) {
  k->from_s = 0U;
  k->som_on_s = SCOUT_SOM_ON_UNKNOWN;
  k->state = SCOUT_KICK_IDLE;
  k->rekicks = 0U;
}

// At the wake (or at the first boot after a reset while asleep)
static inline void scout_kick_wake(scout_kick_t *k, uint8_t reason, uint32_t woke_at_s) {
  scout_kick_clear(k);
  k->from_s = woke_at_s;
  k->state = scout_kick_applies(reason) ? SCOUT_KICK_WATCHING : SCOUT_KICK_IDLE;
}

// Once a second while awake. True: reset the panda now (the caller seals the record first).
// can_kick: this board kicks again (the four); current_ma: its input current.
static inline bool scout_kick_tick(scout_kick_t *k, uint32_t now_s, bool som_gpio, bool can_kick, uint16_t current_ma) {
  bool kick = false;
  if (k->state == SCOUT_KICK_WATCHING) {
    uint32_t age = now_s - k->from_s;
    if (som_gpio) {
      k->som_on_s = (uint16_t)((age < (uint32_t)SCOUT_SOM_ON_UNKNOWN) ? age : ((uint32_t)SCOUT_SOM_ON_UNKNOWN - 1U));
      k->state = SCOUT_KICK_IDLE;
    } else if (can_kick && (current_ma < SCOUT_REKICK_OFF_MA) && (k->rekicks < SCOUT_REKICK_MAX) &&
               (age >= ((uint32_t)SCOUT_REKICK_S * ((uint32_t)k->rekicks + 1U)))) {
      k->rekicks++;
      kick = true;
    } else {
    }
  }
  return kick;
}
