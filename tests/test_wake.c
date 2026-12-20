// Host tests of the panda's wake logic (board/scout/wake.h), the exact header the firmware
// compiles. Run with `make test`, or by hand:
//
//   cc -std=gnu11 -Wall -Wextra -Werror -I src tests/test_wake.c -o /tmp/t && /tmp/t
//
// With --guard it runs only the boot guard's tests, with --kick only the four's kick after a wake. With --dump it prints the wire structs after a fixed scenario, as hex and as JSON, for the
// SoM's userspace driver to parse and compare.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board/scout/wake.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static scout_readings_t rd;
static scout_step_hist_t hist;
static scout_wake_t w;

static void start(const scout_config_t *c, uint32_t clock_s) {
  scout_wake_init(&w, c, &rd, &hist, clock_s, 1U);
}

static void start_defaults(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  memset(&hist, 0, sizeof(hist));
  start(&c, 1000U);
}

static uint32_t lcg = 12345U;
static int32_t noise(int32_t amp) {
  lcg = lcg * 1103515245U + 12345U;
  return (int32_t)((lcg >> 16) % (uint32_t)(2 * amp + 1)) - amp;
}

// feeds `n` samples of `mv` (plus noise); returns the first action that isn't NONE (a burst
// is answered with a burst that holds `mv`), with *at the sample index
static uint8_t run(uint32_t n, uint16_t mv, int32_t amp, uint32_t *at) {
  for (uint32_t i = 0U; i < n; i++) {
    uint16_t v = (uint16_t)((int32_t)mv + noise(amp));
    uint8_t act = scout_wake_sample(&w, v, 20);
    if (act == SCOUT_ACT_BURST) {
      scout_burst_t b;
      scout_burst_begin(&b, w.held_mv, w.cfg.v[SCOUT_KEY_CRANK_MV]);
      for (uint32_t k = 0U; k < SCOUT_BURST_MS; k++) {
        scout_burst_feed(&b, v);
      }
      act = scout_wake_burst_result(&w, &b);
    }
    if (act != SCOUT_ACT_NONE) {
      if (at != NULL) {
        *at = i;
      }
      return act;
    }
  }
  return SCOUT_ACT_NONE;
}

static void test_config(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN_MV] = 11000U;     // under the floor
  c.v[SCOUT_KEY_WAKE_MV] = 20000U;
  c.v[SCOUT_KEY_CRANK_MV] = 1000U;
  c.v[SCOUT_KEY_STEP_MV] = 5U;
  c.v[SCOUT_KEY_TIMER_MIN] = 1U;
  c.v[SCOUT_KEY_FLAGS] = 0xFFFFU;
  scout_config_clamp(&c);
  CHECK(c.v[SCOUT_KEY_TIMER_MIN_MV] == SCOUT_TIMER_FLOOR_MV);
  CHECK(c.v[SCOUT_KEY_WAKE_MV] == SCOUT_WAKE_MV_MAX);
  CHECK(c.v[SCOUT_KEY_CRANK_MV] == SCOUT_CRANK_MV_MIN);
  CHECK(c.v[SCOUT_KEY_STEP_MV] == SCOUT_STEP_MV_MIN);
  CHECK(c.v[SCOUT_KEY_TIMER_MIN] == SCOUT_TIMER_MIN_MIN);
  CHECK(c.v[SCOUT_KEY_FLAGS] == SCOUT_F_ALL);

  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  scout_config_clamp(&c);
  CHECK((c.v[SCOUT_KEY_FLAGS] & SCOUT_F_TIMER) == 0U);

  // CRC-16/CCITT-FALSE of "123456789" is 0x29B1; here over u16 values low byte first
  scout_config_t z;
  memset(&z, 0, sizeof(z));
  z.v[0] = (uint16_t)('1' | ('2' << 8));
  z.v[1] = (uint16_t)('3' | ('4' << 8));
  CHECK(scout_config_crc(&z) != 0U);
  scout_config_defaults(&c);
  scout_config_t d = c;
  d.v[SCOUT_KEY_STEP_MV]++;
  CHECK(scout_config_crc(&c) != scout_config_crc(&d));

  // CRC-32 check value
  CHECK(scout_crc32("123456789", 9U) == 0xCBF43926U);
}

static void test_sizes(void) {
  CHECK(sizeof(scout_mark_t) == 6U);
  CHECK(sizeof(scout_crank_t) == 12U);
  CHECK(sizeof(scout_readings_t) == 184U);
  CHECK(sizeof(scout_status_t) == 48U);
  CHECK(sizeof(scout_status_t) <= 64U);
  CHECK(sizeof(scout_info_t) == 16U);
  CHECK(sizeof(scout_kick_t) == 8U);
}

static void test_quiet_car_sleeps_until_the_backstop(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  memset(&hist, 0, sizeof(hist));
  start(&c, 0U);
  uint32_t at = 0U;
  uint32_t per_hour = 3600U * 4U;
  CHECK(run(25U * per_hour + 10U, 12450U, 40, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_MAX_ASLEEP);
  CHECK(at == 25U * per_hour);
  CHECK(w.bursts == 0U);
}

static void test_engine(void) {
  start_defaults();
  uint32_t at = 0U;
  CHECK(run(4U * 600U, 12500U, 30, NULL) == SCOUT_ACT_NONE);
  // 1.75 s over the line is not enough
  CHECK(run(7U, 14100U, 30, NULL) == SCOUT_ACT_NONE);
  CHECK(run(1U, 12500U, 0, NULL) == SCOUT_ACT_NONE);
  CHECK(run(20U, 14100U, 30, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_ENGINE);
  CHECK(at == SCOUT_ENGINE_SAMPLES - 1U);
  // a rise that stops short of the line is a step (the car's modules, a charger)
  start_defaults();
  CHECK(run(4U * 600U, 12500U, 30, NULL) == SCOUT_ACT_NONE);
  CHECK(run(20U, 12900U, 30, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_STEP);
  // with the step off, only the engine
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_FLAGS] &= (uint16_t)~(SCOUT_F_STEP_UP | SCOUT_F_STEP_DOWN);
  memset(&hist, 0, sizeof(hist));
  start(&c, 0U);
  CHECK(run(4U * 600U, 12500U, 30, NULL) == SCOUT_ACT_NONE);
  CHECK(run(20U, 14100U, 30, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_ENGINE);
  CHECK(at == SCOUT_ENGINE_SAMPLES - 1U);
}

static void test_crank(void) {
  start_defaults();
  CHECK(run(4U * 600U, 12500U, 30, NULL) == SCOUT_ACT_NONE);
  // the first reading of the starter
  CHECK(scout_wake_sample(&w, 9900U, 20) == SCOUT_ACT_BURST);
  scout_burst_t b;
  scout_burst_begin(&b, w.held_mv, w.cfg.v[SCOUT_KEY_CRANK_MV]);
  for (uint32_t k = 0U; k < SCOUT_BURST_MS; k++) {
    uint16_t v;
    if (k < 40U) {
      v = 8200U;                            // inrush
    } else if (k < 900U) {
      v = (uint16_t)(9600 + noise(150));    // cranking
    } else {
      v = (uint16_t)(13900 + noise(50));    // running
    }
    scout_burst_feed(&b, v);
  }
  CHECK(scout_burst_done(&b));
  CHECK(scout_burst_is_crank(&b));
  CHECK(b.below_ms >= 850U);
  CHECK(b.dip_mv >= 9400U && b.dip_mv <= 9700U);   // the 100 ms medians drop the inrush
  CHECK(scout_wake_burst_result(&w, &b) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_CRANK);
  CHECK(rd.n_cranks == 1U);
  CHECK(rd.cranks[0].dip_mv == b.dip_mv);
  CHECK(rd.cranks[0].rest_mv >= 12400U && rd.cranks[0].rest_mv <= 12600U);
  CHECK(rd.cranks[0].flags == SCOUT_CRANK_WOKE);
  CHECK(rd.cranks[0].temp_c == 20);
  CHECK(rd.crc32 == scout_crc32(&rd, sizeof(rd) - 4U));
}

static void test_a_short_dip_is_not_a_crank(void) {
  start_defaults();
  CHECK(run(4U * 600U, 12500U, 30, NULL) == SCOUT_ACT_NONE);
  CHECK(scout_wake_sample(&w, 10800U, 20) == SCOUT_ACT_BURST);
  scout_burst_t b;
  scout_burst_begin(&b, w.held_mv, w.cfg.v[SCOUT_KEY_CRANK_MV]);
  for (uint32_t k = 0U; k < SCOUT_BURST_MS; k++) {
    scout_burst_feed(&b, (k < 60U) ? 10500U : 12450U);
  }
  CHECK(!scout_burst_is_crank(&b));
  CHECK(scout_wake_burst_result(&w, &b) == SCOUT_ACT_NONE);
  // held off: a 0.5 V dip inside 10 s starts no burst...
  uint8_t act = scout_wake_sample(&w, 11950U, 20);
  CHECK(act != SCOUT_ACT_BURST);
  CHECK(w.bursts == 1U);
  CHECK(rd.n_cranks == 0U);
  // ...but a big one does (a crank right after a door dip)
  CHECK(scout_wake_sample(&w, 10200U, 20) == SCOUT_ACT_BURST);
}

static void test_step(void) {
  start_defaults();
  uint32_t at = 0U;
  // right after the SoM goes off the voltage recovers by 0.3 V: not a step
  CHECK(run(40U, 12200U, 10, NULL) == SCOUT_ACT_NONE);
  CHECK(run(4U * 120U, 12500U, 10, NULL) == SCOUT_ACT_NONE);
  // a door: the car's modules wake and pull it down 0.35 V
  CHECK(run(10U, 12150U, 10, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_STEP);
  CHECK(at == SCOUT_STEP_SAMPLES - 1U);
  CHECK(hist.last_s[0] != 0U);
}

static void test_one_noisy_reading_is_not_a_step(void) {
  start_defaults();
  CHECK(run(4U * 600U, 12500U, 20, NULL) == SCOUT_ACT_NONE);
  CHECK(scout_wake_sample(&w, 12880U, 20) == SCOUT_ACT_NONE);
  CHECK(run(4U * 60U, 12500U, 20, NULL) == SCOUT_ACT_NONE);
}

static void test_slow_drift_is_not_a_step(void) {
  start_defaults();
  scout_config_t c = w.cfg;
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  start(&c, 0U);
  // 12.70 V down to 12.35 V over 3 hours: surface charge going
  for (uint32_t i = 0U; i < (3U * 3600U * 4U); i++) {
    uint16_t v = (uint16_t)(12700U - (350U * i) / (3U * 3600U * 4U));
    CHECK(scout_wake_sample(&w, v, 20) == SCOUT_ACT_NONE);
  }
}

static void test_timer(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 120U;
  memset(&hist, 0, sizeof(hist));
  start(&c, 0U);
  uint32_t at = 0U;
  CHECK(run(10U * 3600U * 4U, 12400U, 20, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_TIMER);
  CHECK(at == 2U * 3600U * 4U);
}

static void test_no_timer_wake_under_the_line(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 120U;
  c.v[SCOUT_KEY_TIMER_MIN_MV] = 12250U;      // the SoM's learned line
  memset(&hist, 0, sizeof(hist));
  start(&c, 0U);
  uint32_t at = 0U;
  // a weak battery: 12.05 V. Only the backstop wakes it
  CHECK(run(26U * 3600U * 4U, 12050U, 15, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_MAX_ASLEEP);
  CHECK(w.timer_skips == 12U);
  // the floor holds even when the SoM asks for less
  c.v[SCOUT_KEY_TIMER_MIN_MV] = 11500U;
  start(&c, 0U);
  CHECK(run(3U * 3600U * 4U, 12050U, 15, &at) == SCOUT_ACT_NONE);
  CHECK(w.timer_skips == 1U);
}

// SCOUT_F_TIMER_ANY_MV: a device with no car harness on a cable that regulates to 12 V reads
// 11.8 to 11.9 V whatever the battery does. With the flag the timer wakes it there; without
// it, and with the defaults, the 12.1 V floor holds exactly as before.
static void test_timer_at_any_voltage_only_with_the_flag(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  CHECK((c.v[SCOUT_KEY_FLAGS] & SCOUT_F_TIMER_ANY_MV) == 0U);   // never by default
  c.v[SCOUT_KEY_TIMER_MIN] = 60U;
  memset(&hist, 0, sizeof(hist));
  uint32_t at = 0U;

  // the flag off: 11.87 V is under the floor, every timer wake is skipped
  start(&c, 0U);
  CHECK(run(5U * 3600U * 4U, 11870U, 15, &at) == SCOUT_ACT_NONE);
  CHECK(w.timer_skips == 4U);                                   // at 1, 2, 3 and 4 hours

  // the flag on: the first check-in comes at 60 minutes
  c.v[SCOUT_KEY_FLAGS] |= SCOUT_F_TIMER_ANY_MV;
  scout_config_clamp(&c);
  CHECK((c.v[SCOUT_KEY_FLAGS] & SCOUT_F_TIMER_ANY_MV) != 0U);   // the clamp keeps it
  start(&c, 0U);
  CHECK(run(5U * 3600U * 4U, 11870U, 15, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_TIMER);
  CHECK(at == 3600U * 4U);
  CHECK(w.timer_skips == 0U);

  // and under the very low rest line too (11.2 V): the reading is the cable's, not the battery's
  start(&c, 0U);
  CHECK(run(5U * 3600U * 4U, 11200U, 15, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_TIMER);

  // a timer of 0 is still no timer, flag or not; the backstop still wakes it
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  start(&c, 0U);
  CHECK(run(26U * 3600U * 4U, 11870U, 15, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_MAX_ASLEEP);

  // with real car power (a harness: the SoM never sets the flag) nothing changes: above the
  // line the timer fires, under it it is skipped
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 60U;
  start(&c, 0U);
  CHECK(run(2U * 3600U * 4U, 12400U, 15, &at) == SCOUT_ACT_WAKE);
  CHECK(w.reason == SCOUT_WAKE_TIMER);
  start(&c, 0U);
  CHECK(run(2U * 3600U * 4U, 12050U, 15, &at) == SCOUT_ACT_NONE);
  CHECK(w.timer_skips == 1U);
}

static void step_wake(uint32_t clock_s) {
  scout_config_t c;
  scout_config_defaults(&c);
  start(&c, clock_s);
  run(4U * 90U, 12500U, 5, NULL);
  uint32_t at = 0U;
  uint8_t act = run(4U, 12100U, 5, &at);
  CHECK(act == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_STEP);
}

static void test_step_back_off(void) {
  memset(&hist, 0, sizeof(hist));
  step_wake(10000U);
  step_wake(11000U);
  CHECK(hist.until_s == 0U);
  step_wake(12000U);                      // three in an hour
  CHECK(hist.until_s >= 12000U + 3600U);
  CHECK(hist.level == 1U);
  // inside the back-off a step does nothing
  scout_config_t c;
  scout_config_defaults(&c);
  start(&c, 12500U);
  run(4U * 90U, 12500U, 5, NULL);
  CHECK(run(20U, 12100U, 5, NULL) == SCOUT_ACT_NONE);
  // the engine still wakes it
  CHECK(run(20U, 14000U, 5, NULL) == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_ENGINE);
  // three more after it: two hours this time
  step_wake(20000U);
  step_wake(20500U);
  step_wake(21000U);
  CHECK(hist.level == 2U && hist.until_s >= 21000U + 7200U);
  // a drive after a step wake clears it
  c.v[SCOUT_KEY_FLAGS] |= SCOUT_F_STEP_WAS_GOOD;
  start(&c, 21100U);
  CHECK(hist.level == 0U && hist.until_s == 0U);
  // a day without a step wake clears the level
  memset(&hist, 0, sizeof(hist));
  step_wake(1000U);
  step_wake(1500U);
  step_wake(2000U);
  CHECK(hist.level == 1U);
  scout_config_defaults(&c);
  start(&c, 2200U + SCOUT_STEP_FORGET_S);
  CHECK(hist.level == 0U);
}

static void test_rest_marks_and_log(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  c.v[SCOUT_KEY_PARK_AGE_MIN] = 10U;      // the SoM went off 10 minutes after parking
  memset(&hist, 0, sizeof(hist));
  start(&c, 0U);
  for (uint32_t i = 0U; i < (24U * 3600U * 4U); i++) {
    uint16_t v = (i < (2U * 3600U * 4U)) ? 12620U : 12580U;
    CHECK(scout_wake_sample(&w, v, 5) == SCOUT_ACT_NONE);
  }
  CHECK(rd.n_marks == 4U);
  CHECK(rd.marks[0].mark == 0U && rd.marks[0].age_min == 30U && rd.marks[0].mv == 12620U);
  CHECK(rd.marks[1].mark == 1U && rd.marks[1].age_min == 120U);
  CHECK(rd.marks[2].mark == 2U && rd.marks[2].age_min == 360U && rd.marks[2].mv == 12580U);
  CHECK(rd.marks[3].mark == 3U && rd.marks[3].age_min == 1440U);
  CHECK(rd.marks[3].temp_c == 5);
  CHECK(rd.n_log == SCOUT_LOG_LEN);
  CHECK(rd.log_every_min == 30U);
  CHECK(rd.log[0] == 12620U && rd.log[47] == 12580U);
  CHECK(rd.crc32 == scout_crc32(&rd, sizeof(rd) - 4U));
  // the log fills at 24 h: every other point goes and the interval doubles
  run(10U, 12580U, 0, NULL);
  CHECK(rd.n_log == 25U && rd.log_every_min == 60U);

  // marks the SoM was awake for are left to it
  c.v[SCOUT_KEY_PARK_AGE_MIN] = 200U;
  start(&c, 0U);
  run(4U * 3600U * 4U, 12500U, 0, NULL);
  CHECK(rd.n_marks == 1U && rd.marks[0].mark == 2U && rd.marks[0].age_min == 360U);

  // park age not known: marks count from the SoM going off
  c.v[SCOUT_KEY_PARK_AGE_MIN] = SCOUT_PARK_AGE_UNKNOWN;
  start(&c, 0U);
  run(4U * 60U * 31U, 12500U, 0, NULL);
  CHECK(rd.n_marks == 1U && rd.marks[0].age_min == 30U);
}

static void test_watch(void) {
  scout_watch_t s;
  memset(&s, 0, sizeof(s));
  uint16_t rest = 0U;
  for (uint32_t i = 0U; i < 16U; i++) {
    CHECK(!scout_watch_tick(&s, 12300U, 11000U, &rest));
  }
  // the SoM's own load: 0.25 V, no burst
  CHECK(!scout_watch_tick(&s, 12050U, 11000U, &rest));
  for (uint32_t i = 0U; i < 16U; i++) {
    (void)scout_watch_tick(&s, 12050U, 11000U, &rest);
  }
  CHECK(scout_watch_tick(&s, 10100U, 11000U, &rest));
  CHECK(rest == 12050U);
  // held off for 10 s: a 0.5 V fall starts nothing...
  for (uint32_t i = 0U; i < 16U; i++) {
    (void)scout_watch_tick(&s, 12050U, 11000U, &rest);
  }
  CHECK(!scout_watch_tick(&s, 11550U, 11000U, &rest));
  // ...a crank does (a start-stop restart soon after another)
  CHECK(scout_watch_tick(&s, 10400U, 11000U, &rest));
  // a flat battery at 10.8 V never starts one
  memset(&s, 0, sizeof(s));
  for (uint32_t i = 0U; i < 2000U; i++) {
    CHECK(!scout_watch_tick(&s, (uint16_t)(10800 + noise(30)), 11000U, &rest));
  }
}


// ---- whole waveforms at 1 kHz, run the way sleep.h runs them ----
//
// wave(t_ms) is the input voltage. A 4 Hz sample reads it at t; a burst reads the next
// 3,000 ms at 1 kHz. Returns the action that ended it (or NONE at `until_ms`), *at_ms when.

typedef uint16_t (*wave_fn)(uint32_t t_ms);

static uint8_t sim(wave_fn wave, uint32_t until_ms, uint32_t *at_ms) {
  uint32_t t = 0U;
  while (t < until_ms) {
    uint8_t act = scout_wake_sample(&w, wave(t), 20);
    if (act == SCOUT_ACT_BURST) {
      scout_burst_t b;
      scout_burst_begin(&b, w.held_mv, w.cfg.v[SCOUT_KEY_CRANK_MV]);
      for (uint32_t k = 1U; k <= SCOUT_BURST_MS; k++) {
        scout_burst_feed(&b, wave(t + k));
      }
      act = scout_wake_burst_result(&w, &b);
      t += SCOUT_BURST_MS;
    }
    t += SCOUT_SAMPLE_MS;
    if (act != SCOUT_ACT_NONE) {
      if (at_ms != NULL) {
        *at_ms = t;
      }
      return act;
    }
  }
  return SCOUT_ACT_NONE;
}

#define T_CRANK 600000U     // 10 minutes into the sleep, the baseline long settled
static uint16_t w_rest = 12500U;
static uint16_t jitter(uint16_t mv, int32_t amp) {
  return (uint16_t)((int32_t)mv + noise(amp));
}

// healthy: 50 ms inrush to 8.5 V, 900 ms at 10.0 V, then 14.0 V
static uint16_t wave_healthy(uint32_t t) {
  if (t < T_CRANK) { return jitter(w_rest, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 50U) { return jitter(8500U, 100); }
  if (d < 950U) { return jitter(10000U, 250); }
  return jitter(14000U, 40);
}

// a plateau at 11.3 V (a strong battery, a light starter), then charging at 12.7 V: never
// under 11.0 V, never at the 13.0 V line
static uint16_t wave_plateau(uint32_t t) {
  if (t < T_CRANK) { return jitter(w_rest, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 700U) { return jitter(11300U, 60); }
  return jitter(12700U, 40);
}

// compression ripple around 11.0 V: 10 Hz, 0.5 V either way, 1.2 s; alternator 12.8 V
static uint16_t wave_ripple(uint32_t t) {
  if (t < T_CRANK) { return jitter(12200U, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 1200U) {
    int32_t ph = (int32_t)(d % 100U);
    int32_t tri = (ph < 50) ? (ph * 20) - 500 : 1500 - (ph * 20);   // -500 .. +500
    return (uint16_t)(11000 + tri + noise(30));
  }
  return jitter(12800U, 40);
}

// a door dip (modules, 0.6 V for 300 ms) and 5 s later the crank: 10.2 V, then 12.7 V
static uint16_t wave_door_then_crank(uint32_t t) {
  if (t < T_CRANK) { return jitter(w_rest, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 300U) { return jitter((uint16_t)(w_rest - 600U), 30); }
  if (d < 5000U) { return jitter(w_rest, 20); }
  if (d < 5800U) { return jitter(10200U, 200); }
  return jitter(12700U, 40);
}

// weak: from a 12.2 V rest down to 8.8 V for 2.5 s, slowly, then a smart alternator at 12.6 V
static uint16_t wave_weak(uint32_t t) {
  if (t < T_CRANK) { return jitter(12200U, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 2500U) { return jitter((uint16_t)(8800U + ((d % 250U) * 2U)), 150); }
  return jitter(12600U, 40);
}

// longer than a burst: 4.5 s at 9.8 V before it catches, then 12.7 V
static uint16_t wave_long(uint32_t t) {
  if (t < T_CRANK) { return jitter(w_rest, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 4500U) { return jitter(9800U, 200); }
  return jitter(12700U, 40);
}

// start-stop restart: an AGM at 12.4 V, 300 ms to 10.6 V, then 14.2 V
static uint16_t wave_start_stop(uint32_t t) {
  if (t < T_CRANK) { return jitter(12400U, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 300U) { return jitter(10600U, 150); }
  return jitter(14200U, 40);
}

// smart alternator: a crank to 10.3 V, then 12.6 to 13.0 V wandering (never the line)
static uint16_t wave_smart(uint32_t t) {
  if (t < T_CRANK) { return jitter(w_rest, 20); }
  uint32_t d = t - T_CRANK;
  if (d < 600U) { return jitter(10300U, 200); }
  return (uint16_t)(12600U + ((d / 1000U) % 400U) + (uint16_t)noise(20));
}

// a flat battery resting under the crank line
static uint16_t wave_flat(uint32_t t) {
  (void)t;
  return jitter(10800U, 30);
}

// the same flat battery, cranked: 10.8 V, 8.0 V for 1 s, then 12.3 V
static uint16_t wave_flat_crank(uint32_t t) {
  if (t < T_CRANK) { return jitter(10800U, 30); }
  uint32_t d = t - T_CRANK;
  if (d < 1000U) { return jitter(8000U, 150); }
  return jitter(12300U, 40);
}

// a low rest (11.2 V) and a door: modules up 0.4 V. No step wake down here
static uint16_t wave_low_rest_door(uint32_t t) {
  if (t < T_CRANK) { return jitter(11200U, 20); }
  return jitter(11600U, 20);
}

// a battery sagging slowly through 11.0 V over an hour, with noise
static uint16_t wave_sag(uint32_t t) {
  uint32_t drop = (t / 1000U) * 600U / 3600U;   // 11.3 V to 10.7 V in an hour
  return jitter((uint16_t)(11300U - drop), 60);
}

static void sim_start(uint16_t flags) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  if (flags != 0U) {
    c.v[SCOUT_KEY_FLAGS] = flags;
  }
  memset(&hist, 0, sizeof(hist));
  start(&c, 1000U);
}

static void expect_crank(wave_fn wave, uint16_t flags, const char *name) {
  sim_start(flags);
  uint32_t at = 0U;
  uint8_t act = sim(wave, T_CRANK + 60000U, &at);
  bool ok = (act == SCOUT_ACT_WAKE) && (w.reason == SCOUT_WAKE_CRANK) && (at >= T_CRANK) && (at < (T_CRANK + 20000U));
  if (!ok) {
    printf("  %s: act %u reason %u at %u ms\n", name, act, w.reason, at);
  }
  CHECK(ok);
  CHECK(rd.n_cranks == 1U && (rd.cranks[0].flags & SCOUT_CRANK_WOKE) != 0U);
  CHECK(rd.cranks[0].below_ms >= SCOUT_CRANK_MS);
}

static void test_crank_waveforms(void) {
  const uint16_t no_step = SCOUT_F_ENGINE | SCOUT_F_CRANK | SCOUT_F_TIMER;
  w_rest = 12500U;
  expect_crank(wave_healthy, 0U, "healthy");
  CHECK(rd.cranks[0].dip_mv >= 9600U && rd.cranks[0].dip_mv <= 10400U);
  CHECK(rd.cranks[0].rest_mv >= 12400U && rd.cranks[0].rest_mv <= 12600U);
  // the three the audit found
  expect_crank(wave_plateau, 0U, "plateau 11.3 V");
  CHECK(rd.cranks[0].dip_mv >= 11150U && rd.cranks[0].dip_mv <= 11450U);
  expect_crank(wave_ripple, 0U, "ripple around 11.0 V");
  expect_crank(wave_door_then_crank, no_step, "door dip then crank");
  CHECK(w.bursts == 2U);
  // and the rest of a real car's starts
  expect_crank(wave_weak, 0U, "weak");
  CHECK(rd.cranks[0].dip_mv < 9300U);
  expect_crank(wave_long, 0U, "longer than a burst");
  expect_crank(wave_start_stop, 0U, "start-stop restart");
  expect_crank(wave_smart, 0U, "smart alternator");
  expect_crank(wave_flat_crank, 0U, "flat battery, cranked");
  // a rest over a full battery's doesn't raise the line: 14.1 V to 12.5 V is no crank
  CHECK(scout_crank_line(14100U, 11000U) == 11900U && scout_crank_line(12200U, 11000U) == 11200U);
  CHECK(scout_crank_line(11500U, 11000U) == 11000U);
}

// finding: a battery resting at 10.8 V read as a crank 3 s into every sleep, forever
static void test_flat_battery_never_wakes_and_never_bursts(void) {
  sim_start(0U);
  uint32_t at = 0U;
  CHECK(sim(wave_flat, 24U * 3600U * 1000U, &at) == SCOUT_ACT_NONE);
  CHECK(w.bursts == 0U && rd.n_cranks == 0U);
  // only the backstop, a day and an hour in
  CHECK(sim(wave_flat, 2U * 3600U * 1000U, &at) == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_MAX_ASLEEP);
  // a sag through the line: a burst or two, no wake
  sim_start(0U);
  CHECK(sim(wave_sag, 3600U * 1000U, &at) == SCOUT_ACT_NONE);
  CHECK(w.bursts <= 3U && rd.n_cranks == 0U);
  // under a very low rest a door is no wake; a crank still is (above)
  sim_start(0U);
  CHECK(sim(wave_low_rest_door, T_CRANK + 600000U, &at) == SCOUT_ACT_NONE);
}

// a step up big enough to be an alternator passes the back-off and the day's cap
static void test_big_steps_pass_the_back_off(void) {
  memset(&hist, 0, sizeof(hist));
  hist.until_s = 1000000U;                 // backed off for days
  hist.level = SCOUT_STEP_BACKOFF_MAX;
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  c.v[SCOUT_KEY_WAKE_MV] = 13500U;         // a learned line over the alternator
  start(&c, 1000U);
  CHECK(run(4U * 600U, 12300U, 10, NULL) == SCOUT_ACT_NONE);
  // 0.5 V: an ordinary step, backed off
  CHECK(run(40U, 12800U, 10, NULL) == SCOUT_ACT_NONE);
  // to 13.1 V: over 13.0 V
  start(&c, 1000U);
  CHECK(run(4U * 600U, 12300U, 10, NULL) == SCOUT_ACT_NONE);
  uint32_t at = 0U;
  CHECK(run(40U, 13100U, 10, &at) == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_STEP);
  // 1.0 V up from a low rest, still under 13.0 V
  start(&c, 1000U);
  CHECK(run(4U * 600U, 11800U, 10, NULL) == SCOUT_ACT_NONE);
  CHECK(run(40U, 12850U, 10, &at) == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_STEP);
  // a big step down is not let through
  start(&c, 1000U);
  CHECK(run(4U * 600U, 12600U, 10, NULL) == SCOUT_ACT_NONE);
  CHECK(run(40U, 11550U, 10, NULL) != SCOUT_ACT_WAKE || w.reason != SCOUT_WAKE_STEP);
}

// finding: step wakes 31 minutes apart (46 a day) never made 3 in an hour
static void test_step_day_cap(void) {
  memset(&hist, 0, sizeof(hist));
  uint32_t woke = 0U;
  uint32_t t0 = 100000U;
  for (uint32_t i = 0U; i < 46U; i++) {
    scout_config_t c;
    scout_config_defaults(&c);
    c.v[SCOUT_KEY_TIMER_MIN] = 0U;
    start(&c, t0 + (i * 31U * 60U));
    run(4U * 90U, 12500U, 5, NULL);
    uint32_t at = 0U;
    if ((run(8U, 12100U, 5, &at) == SCOUT_ACT_WAKE) && (w.reason == SCOUT_WAKE_STEP)) {
      woke++;
    }
  }
  CHECK(woke == SCOUT_STEP_DAY_MAX);
  CHECK(hist.day_start_s > t0 && hist.day_start_s < (t0 + 200U));
  CHECK(hist.until_s == hist.day_start_s + SCOUT_STEP_FORGET_S);
  // the next day they wake again
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  start(&c, t0 + SCOUT_STEP_FORGET_S + 60U);
  run(4U * 90U, 12500U, 5, NULL);
  uint32_t at = 0U;
  CHECK(run(8U, 12100U, 5, &at) == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_STEP);
  CHECK(hist.day_count == 1U);
}

// readings the ADC didn't give: skipped, a fault after 8 in a row, the backstop still runs
static void test_bad_readings(void) {
  sim_start(0U);
  CHECK(run(40U, 12500U, 10, NULL) == SCOUT_ACT_NONE);
  uint32_t before = w.now_ms;
  for (uint32_t i = 0U; i < (SCOUT_BAD_READS - 1U); i++) {
    CHECK(scout_wake_sample(&w, 0U, 20) == SCOUT_ACT_NONE);
  }
  CHECK(w.now_ms == before + ((SCOUT_BAD_READS - 1U) * SCOUT_SAMPLE_MS));
  CHECK(scout_wake_sample(&w, 0U, 20) == SCOUT_ACT_FAULT);
  CHECK(w.min_mv > 12000U);                 // never logged as a reading
  // one good reading in between starts the count again
  for (uint32_t i = 0U; i < (SCOUT_BAD_READS - 1U); i++) {
    (void)scout_wake_sample(&w, 0U, 20);
  }
  CHECK(scout_wake_sample(&w, 12500U, 20) == SCOUT_ACT_NONE);
  CHECK(scout_wake_sample(&w, 0U, 20) == SCOUT_ACT_NONE);
  // a dead ADC for a day: the backstop
  sim_start(0U);
  uint32_t n = 0U;
  uint8_t act = SCOUT_ACT_NONE;
  while ((act != SCOUT_ACT_WAKE) && (n < (26U * 3600U * 4U))) {
    act = scout_wake_sample(&w, 0U, 20);
    n++;
  }
  CHECK(act == SCOUT_ACT_WAKE && w.reason == SCOUT_WAKE_MAX_ASLEEP);
  // a degraded sleep's skipped burst still takes its time
  sim_start(0U);
  uint32_t t = w.now_ms;
  CHECK(scout_wake_no_burst(&w) == SCOUT_ACT_NONE && w.now_ms == t + SCOUT_SAMPLE_MS);
}

// ---- the boot guard ----

// One tick a second from `from_s` for `n` seconds; returns the second it fired at (0 if never)
static uint32_t guard_run(scout_guard_t *g, uint32_t from_s, uint32_t n, uint16_t mv, bool ignition, bool boot_ok, uint32_t *fires) {
  uint32_t at = 0U;
  for (uint32_t t = from_s; t < (from_s + n); t++) {
    if (scout_guard_tick(g, t, mv, ignition, false, boot_ok)) {
      (*fires)++;
      if (at == 0U) {
        at = t;
      }
    }
  }
  return at;
}

static void guard_start(scout_guard_t *g, uint8_t reason, uint32_t at, uint16_t rest) {
  memset(g, 0, sizeof(*g));
  scout_guard_sleep(g, 13000U);
  scout_guard_wake(g, reason, at, rest);
}

static void test_guard_fires_at_600_s_without_boot_ok(void) {
  scout_guard_t g;
  guard_start(&g, SCOUT_WAKE_TIMER, 5000U, 12500U);
  uint32_t fires = 0U;
  // the SoM's load holds it under the rest; the first tick comes a second after the wake
  CHECK(guard_run(&g, 5001U, 1200U, 12300U, false, false, &fires) == 5000U + SCOUT_BOOT_GUARD_S);
  CHECK(SCOUT_BOOT_GUARD_S == 600U);
  CHECK(fires == 1U);                       // once per wake
  CHECK(g.state == SCOUT_GUARD_IDLE);
  // only the wakes a parked car gets
  const uint8_t guarded[] = {SCOUT_WAKE_STEP, SCOUT_WAKE_TIMER, SCOUT_WAKE_MAX_ASLEEP};
  for (uint32_t i = 0U; i < sizeof(guarded); i++) {
    guard_start(&g, guarded[i], 100U, 12500U);
    fires = 0U;
    CHECK(guard_run(&g, 101U, 800U, 12400U, false, false, &fires) == 100U + SCOUT_BOOT_GUARD_S);
    CHECK(fires == 1U);
  }
  // a second short of it, nothing
  guard_start(&g, SCOUT_WAKE_STEP, 100U, 12500U);
  fires = 0U;
  CHECK(guard_run(&g, 101U, SCOUT_BOOT_GUARD_S - 1U, 12400U, false, false, &fires) == 0U && fires == 0U);
}

static void test_guard_never_after_a_drive_wake(void) {
  const uint8_t unguarded[] = {SCOUT_WAKE_NONE, SCOUT_WAKE_POWER_ON, SCOUT_WAKE_PANDA_RESET, SCOUT_WAKE_ENGINE,
                               SCOUT_WAKE_CRANK, SCOUT_WAKE_IGNITION, SCOUT_WAKE_SOM, SCOUT_WAKE_FAULT};
  for (uint32_t i = 0U; i < sizeof(unguarded); i++) {
    scout_guard_t g;
    guard_start(&g, unguarded[i], 0U, 12500U);
    uint32_t fires = 0U;
    // an hour of a car that charges under the wake line and under rest + 0.3 V
    CHECK(guard_run(&g, 1U, 3600U, 12400U, false, false, &fires) == 0U && fires == 0U);
    CHECK(!scout_guard_applies(unguarded[i]));
  }
  // a zeroed record (a cold power-on) watches nothing
  scout_guard_t z;
  memset(&z, 0, sizeof(z));
  uint32_t fires = 0U;
  CHECK(guard_run(&z, 1U, 3600U, 12400U, false, false, &fires) == 0U && fires == 0U);
}

static void test_guard_never_with_boot_ok(void) {
  scout_guard_t g;
  guard_start(&g, SCOUT_WAKE_TIMER, 0U, 12500U);
  uint32_t fires = 0U;
  // the SoM's software up after 90 s
  CHECK(guard_run(&g, 1U, 90U, 12400U, false, false, &fires) == 0U);
  CHECK(guard_run(&g, 91U, 3600U, 12400U, false, true, &fires) == 0U);
  // and the boot ok isn't needed again for the rest of the wake
  CHECK(guard_run(&g, 3691U, 3600U, 12400U, false, false, &fires) == 0U);
  CHECK(fires == 0U && g.state == SCOUT_GUARD_IDLE);
  // a boot ok that comes late (the sender retries) still counts, at 599 s
  guard_start(&g, SCOUT_WAKE_STEP, 0U, 12500U);
  fires = 0U;
  CHECK(guard_run(&g, 1U, 598U, 12400U, false, false, &fires) == 0U);
  CHECK(guard_run(&g, 599U, 3600U, 12400U, false, true, &fires) == 0U && fires == 0U);
}

static void test_guard_never_with_a_sign_of_driving(void) {
  scout_guard_t g;
  uint32_t fires = 0U;
  // a step wake (unlock), then the car is started and driven with a smart alternator at
  // 12.8 V: under the 13.0 V line, but 0.3 V over the 12.5 V rest
  guard_start(&g, SCOUT_WAKE_STEP, 0U, 12500U);
  CHECK(guard_run(&g, 1U, 60U, 12300U, false, false, &fires) == 0U);
  CHECK(guard_run(&g, 61U, 5U, 12800U, false, false, &fires) == 0U);
  // and then the alternator rests the battery at 12.4 V for an hour's drive: still never
  CHECK(guard_run(&g, 66U, 3600U, 12400U, false, false, &fires) == 0U && fires == 0U);
  CHECK(g.state == SCOUT_GUARD_IDLE);
  // a crank measured while the SoM boots (the watch), with no voltage sign at all
  guard_start(&g, SCOUT_WAKE_TIMER, 0U, 12600U);
  CHECK(!scout_guard_tick(&g, 30U, 12300U, false, true, false));
  CHECK(guard_run(&g, 31U, 3600U, 12500U, false, false, &fires) == 0U && fires == 0U);
  // the engine line, and the harness ignition whatever the voltage
  guard_start(&g, SCOUT_WAKE_TIMER, 0U, 12500U);
  CHECK(guard_run(&g, 1U, 3U, 13100U, false, false, &fires) == 0U);
  CHECK(guard_run(&g, 4U, 3600U, 12400U, false, false, &fires) == 0U && fires == 0U);
  guard_start(&g, SCOUT_WAKE_TIMER, 0U, 12500U);
  CHECK(guard_run(&g, 1U, 2U, 12300U, true, false, &fires) == 0U);
  CHECK(guard_run(&g, 3U, 3600U, 12300U, false, false, &fires) == 0U && fires == 0U);
  // just under rest + 0.3 V is not a sign (a surface charge coming back): guarded
  guard_start(&g, SCOUT_WAKE_TIMER, 0U, 12500U);
  CHECK(guard_run(&g, 1U, 800U, 12790U, false, false, &fires) == SCOUT_BOOT_GUARD_S && fires == 1U);
  // the line is the last sleep's: under a 13.5 V line, 13.2 V is a sign only through the rest
  memset(&g, 0, sizeof(g));
  scout_guard_sleep(&g, 13500U);
  scout_guard_wake(&g, SCOUT_WAKE_TIMER, 0U, 0U);    // rest not known
  fires = 0U;
  CHECK(guard_run(&g, 1U, 800U, 13200U, false, false, &fires) == SCOUT_BOOT_GUARD_S);
  // no line known (0): the engine counts as on, never guarded
  memset(&g, 0, sizeof(g));
  scout_guard_sleep(&g, 0U);
  scout_guard_wake(&g, SCOUT_WAKE_TIMER, 0U, 12500U);
  fires = 0U;
  CHECK(guard_run(&g, 1U, 3600U, 12000U, false, false, &fires) == 0U && fires == 0U);
}

static void test_guard_once_per_wake(void) {
  scout_guard_t g;
  guard_start(&g, SCOUT_WAKE_STEP, 0U, 12500U);
  uint32_t fires = 0U;
  (void)guard_run(&g, 1U, 3600U, 12400U, false, false, &fires);
  CHECK(fires == 1U);
  (void)guard_run(&g, 3601U, 3600U, 12400U, false, false, &fires);
  CHECK(fires == 1U);
  // a new sleep and wake watches again
  scout_guard_sleep(&g, 13000U);
  CHECK(g.state == SCOUT_GUARD_IDLE);
  scout_guard_wake(&g, SCOUT_WAKE_TIMER, 10000U, 12500U);
  (void)guard_run(&g, 10001U, 800U, 12400U, false, false, &fires);
  CHECK(fires == 2U);
  CHECK(sizeof(scout_guard_t) == 12U);
}

static void test_shutdown_hang(void) {
  // armed, GPIO high, nothing heard for 5 minutes: hung
  CHECK(scout_shutdown_hung(true, true, 300U, 300U));
  CHECK(!scout_shutdown_hung(true, true, 299U, 300U));    // a heartbeat a second ago
  CHECK(!scout_shutdown_hung(true, true, 300U, 299U));    // a Scout request a second ago
  CHECK(!scout_shutdown_hung(false, true, 3600U, 3600U)); // never armed (a crash: the guard's job)
  CHECK(!scout_shutdown_hung(true, false, 3600U, 3600U)); // the GPIO fell: the ordinary sleep entry
  CHECK(SCOUT_SHUTDOWN_HANG_S == 300U);
}

static void guard_tests(void) {
  test_guard_fires_at_600_s_without_boot_ok();
  test_guard_never_after_a_drive_wake();
  test_guard_never_with_boot_ok();
  test_guard_never_with_a_sign_of_driving();
  test_guard_once_per_wake();
  test_shutdown_hang();
}


// ---- the four's kick after a wake ----

static void test_kick_after_a_wake_with_the_som_off(void) {
  scout_kick_t k;
  scout_kick_wake(&k, SCOUT_WAKE_TIMER, 1000U);
  CHECK(k.state == SCOUT_KICK_WATCHING && k.rekicks == 0U && k.som_on_s == SCOUT_SOM_ON_UNKNOWN);
  // nothing for 59 s
  for (uint32_t t = 1000U; t < 1059U; t++) {
    CHECK(!scout_kick_tick(&k, t, false, true, 8U));
  }
  CHECK(scout_kick_tick(&k, 1060U, false, true, 8U));      // 60 s: the first kick
  CHECK(k.rekicks == 1U);
  // the record keeps through the reset: the next at 120 s, then 180 s, then no more
  for (uint32_t t = 1061U; t < 1120U; t++) {
    CHECK(!scout_kick_tick(&k, t, false, true, 8U));
  }
  CHECK(scout_kick_tick(&k, 1120U, false, true, 0U));      // 0 mA: off (the floor is near the ADC's zero)
  CHECK(scout_kick_tick(&k, 1180U, false, true, 8U));
  CHECK(k.rekicks == SCOUT_REKICK_MAX);
  for (uint32_t t = 1181U; t < 5000U; t++) {
    CHECK(!scout_kick_tick(&k, t, false, true, 8U));      // 3 a wake at most
  }
  CHECK(k.state == SCOUT_KICK_WATCHING);                   // still watching for the SoM's GPIO
  CHECK(!scout_kick_tick(&k, 5000U, true, true, 400U));
  CHECK(k.state == SCOUT_KICK_IDLE && k.som_on_s == 4000U);
}

static void test_no_kick_once_the_som_is_on(void) {
  scout_kick_t k;
  scout_kick_wake(&k, SCOUT_WAKE_ENGINE, 0U);
  CHECK(!scout_kick_tick(&k, 14U, true, true, 700U));       // GPIO high at 14 s
  CHECK(k.som_on_s == 14U && k.state == SCOUT_KICK_IDLE);
  // its GPIO low later (a shutdown, a sudo poweroff on the bench): never a kick
  for (uint32_t t = 15U; t < 2000U; t++) {
    CHECK(!scout_kick_tick(&k, t, false, true, 5U));
  }
  CHECK(k.som_on_s == 14U && k.rekicks == 0U);
}

static void test_no_kick_while_it_draws_like_a_booting_som(void) {
  scout_kick_t k;
  scout_kick_wake(&k, SCOUT_WAKE_STEP, 100U);
  for (uint32_t t = 100U; t < 400U; t++) {
    CHECK(!scout_kick_tick(&k, t, false, true, 300U));     // 300 mA: booting, GPIO not up yet
  }
  CHECK(!scout_kick_tick(&k, 400U, false, true, SCOUT_REKICK_OFF_MA));   // at the line: still not off
  CHECK(scout_kick_tick(&k, 401U, false, true, SCOUT_REKICK_OFF_MA - 1U));   // it fell to off: kick
  CHECK(k.rekicks == 1U);
}

static void test_no_kick_on_the_3x(void) {
  scout_kick_t k;
  scout_kick_wake(&k, SCOUT_WAKE_TIMER, 0U);
  for (uint32_t t = 0U; t < 1000U; t++) {
    CHECK(!scout_kick_tick(&k, t, false, false, 0U));      // tres: comma's kick only
  }
  CHECK(!scout_kick_tick(&k, 1000U, true, false, 0U));
  CHECK(k.som_on_s == 1000U);                              // the time is still kept
}

static void test_kick_only_after_the_pandas_own_wakes(void) {
  const uint8_t yes[] = {SCOUT_WAKE_ENGINE, SCOUT_WAKE_CRANK, SCOUT_WAKE_STEP, SCOUT_WAKE_TIMER,
                         SCOUT_WAKE_MAX_ASLEEP, SCOUT_WAKE_IGNITION, SCOUT_WAKE_FAULT};
  const uint8_t no[] = {SCOUT_WAKE_NONE, SCOUT_WAKE_POWER_ON, SCOUT_WAKE_PANDA_RESET, SCOUT_WAKE_SOM};
  for (uint32_t i = 0U; i < sizeof(yes); i++) {
    scout_kick_t k;
    scout_kick_wake(&k, yes[i], 0U);
    CHECK(k.state == SCOUT_KICK_WATCHING);
  }
  for (uint32_t i = 0U; i < sizeof(no); i++) {
    scout_kick_t k;
    scout_kick_wake(&k, no[i], 0U);
    CHECK(k.state == SCOUT_KICK_IDLE);
    for (uint32_t t = 0U; t < 600U; t++) {
      CHECK(!scout_kick_tick(&k, t, false, true, 0U));    // a power-on (an EDL session) is never kicked
    }
    CHECK(k.som_on_s == SCOUT_SOM_ON_UNKNOWN);
  }
  scout_kick_t k;
  scout_kick_clear(&k);
  CHECK(k.state == SCOUT_KICK_IDLE && k.rekicks == 0U && k.som_on_s == SCOUT_SOM_ON_UNKNOWN);
  // a new wake starts the count again
  scout_kick_wake(&k, SCOUT_WAKE_TIMER, 0U);
  CHECK(scout_kick_tick(&k, 60U, false, true, 0U));
  scout_kick_wake(&k, SCOUT_WAKE_TIMER, 9000U);
  CHECK(k.rekicks == 0U && !scout_kick_tick(&k, 9059U, false, true, 0U) && scout_kick_tick(&k, 9060U, false, true, 0U));
}

static void kick_tests(void) {
  test_kick_after_a_wake_with_the_som_off();
  test_no_kick_once_the_som_is_on();
  test_no_kick_while_it_draws_like_a_booting_som();
  test_no_kick_on_the_3x();
  test_kick_only_after_the_pandas_own_wakes();
  CHECK(SCOUT_REKICK_S == 60U && SCOUT_REKICK_MAX == 3U);
}

static void hex(const char *name, const void *p, size_t n) {
  const uint8_t *b = (const uint8_t *)p;
  printf("\"%s\": \"", name);
  for (size_t i = 0U; i < n; i++) {
    printf("%02x", b[i]);
  }
  printf("\"");
}

// A fixed sleep: park age 10 min, a crank at the end. Prints the readings and a status as
// the firmware would fill them, with the values the Python side must read back.
static int dump(void) {
  scout_config_t c;
  scout_config_defaults(&c);
  c.v[SCOUT_KEY_PARK_AGE_MIN] = 10U;
  c.v[SCOUT_KEY_TIMER_MIN] = 0U;
  memset(&hist, 0, sizeof(hist));
  scout_wake_init(&w, &c, &rd, &hist, 5000U, 7U);
  for (uint32_t i = 0U; i < (3U * 3600U * 4U); i++) {
    (void)scout_wake_sample(&w, (uint16_t)(12610U - (i / 14400U) * 20U), -3);
  }
  (void)scout_wake_sample(&w, 9900U, -3);
  scout_burst_t b;
  scout_burst_begin(&b, w.held_mv, w.cfg.v[SCOUT_KEY_CRANK_MV]);
  for (uint32_t k = 0U; k < SCOUT_BURST_MS; k++) {
    scout_burst_feed(&b, (k < 700U) ? 9550U : 13800U);
  }
  (void)scout_wake_burst_result(&w, &b);

  scout_status_t st;
  memset(&st, 0, sizeof(st));
  st.version = SCOUT_PROTO_VERSION;
  st.reason = w.reason;
  st.flags = SCOUT_ST_DEEP | SCOUT_ST_ARMED_SLEEP | SCOUT_ST_READINGS | SCOUT_ST_GUARD;
  st.reset_count = 2U;
  st.seq = 7U;
  st.now_s = 5000U + (w.now_ms / 1000U) + 40U;
  st.woke_at_s = 5000U + (w.now_ms / 1000U);
  st.slept_s = w.now_ms / 1000U;
  st.wake_mv = w.wake_mv;
  st.min_mv = w.min_mv;
  st.max_mv = w.max_mv;
  st.timer_skips = w.timer_skips;
  st.bursts = w.bursts;
  st.voltage_mv = 13950U;
  st.step_backoff = 0U;
  st.arm_ttl_s = 0U;
  for (uint32_t i = 0U; i < SCOUT_KEY_COUNT; i++) {
    st.config[i] = w.cfg.v[i];
  }
  scout_config_t d;
  scout_config_defaults(&d);
  printf("{");
  hex("readings", &rd, sizeof(rd));
  printf(", ");
  hex("status", &st, sizeof(st));
  printf(", \"reason\": %u, \"slept_s\": %u, \"n_marks\": %u, \"n_log\": %u, \"dip_mv\": %u, \"rest_mv\": %u, \"below_ms\": %u",
         st.reason, st.slept_s, rd.n_marks, rd.n_log, rd.cranks[0].dip_mv, rd.cranks[0].rest_mv, rd.cranks[0].below_ms);
  printf(", \"marks\": [");
  for (uint32_t i = 0U; i < rd.n_marks; i++) {
    printf("%s[%u, %u, %d, %u]", (i > 0U) ? ", " : "", rd.marks[i].mark, rd.marks[i].age_min, rd.marks[i].temp_c, rd.marks[i].mv);
  }
  printf("], \"default_crc\": %u", scout_config_crc(&d));
  printf(", \"flags\": %u, \"st_boot_ok\": %u, \"st_guard\": %u, \"req_boot_ok\": %u",
         st.flags, SCOUT_ST_BOOT_OK, SCOUT_ST_GUARD, SCOUT_REQ_BOOT_OK);
  printf(", \"crc_of_1_to_7\": %u", scout_config_crc(&(scout_config_t){{1U, 2U, 3U, 4U, 5U, 6U, 7U}}));
  scout_info_t info;
  memset(&info, 0, sizeof(info));
  info.version = SCOUT_PROTO_VERSION;
  info.rekicks = 2U;
  info.som_on_s = 131U;
  info.fault = 3U;
  info.fault_wakes = 1U;
  info.current_ma = 412U;
  info.stops = 86400U;
  info.hw_type = 10U;
  printf(", ");
  hex("info", &info, sizeof(info));
  printf(", \"req_info\": %u, \"som_on_unknown\": %u", SCOUT_REQ_INFO, SCOUT_SOM_ON_UNKNOWN);
  printf("}\n");
  return 0;
}

int main(int argc, char **argv) {
  if ((argc > 1) && (strcmp(argv[1], "--dump") == 0)) {
    return dump();
  }
  if ((argc > 1) && (strcmp(argv[1], "--guard") == 0)) {
    guard_tests();
    printf("guard: %d checks, %d failed\n", checks, failures);
    return (failures == 0) ? 0 : 1;
  }
  if ((argc > 1) && (strcmp(argv[1], "--kick") == 0)) {
    kick_tests();
    printf("kick: %d checks, %d failed\n", checks, failures);
    return (failures == 0) ? 0 : 1;
  }
  test_config();
  test_sizes();
  test_quiet_car_sleeps_until_the_backstop();
  test_engine();
  test_crank();
  test_a_short_dip_is_not_a_crank();
  test_step();
  test_one_noisy_reading_is_not_a_step();
  test_slow_drift_is_not_a_step();
  test_timer();
  test_no_timer_wake_under_the_line();
  test_timer_at_any_voltage_only_with_the_flag();
  test_step_back_off();
  test_rest_marks_and_log();
  test_watch();
  test_crank_waveforms();
  test_flat_battery_never_wakes_and_never_bursts();
  test_big_steps_pass_the_back_off();
  test_step_day_cap();
  test_bad_readings();
  guard_tests();
  kick_tests();
  printf("%d checks, %d failed\n", checks, failures);
  return (failures == 0) ? 0 : 1;
}
