#pragma once

// Scout: sleep with the SoM off, and wake it (board/scout/wake.h decides when).
//
// While the SoM is on, the panda runs comma's firmware unchanged, plus:
// - a clock and a record in backup SRAM, which keep through a reset but not a power loss,
//   so the SoM can read why it was turned on and what happened while it was off;
// - an 8 Hz watch on the voltage that measures a crank at 1 kHz when it sees one start.
//
// When the SoM has been off for a while (10 s after it armed, 5 minutes if it didn't),
// the panda quiets everything (CAN transceivers, fan, IR, USB regulator, ADC2, DTS, every
// GPIO but the SoM's two lines) and sleeps in stop mode, woken by the RTC 4 times a second
// to read the input voltage. Every wake is a reset: comma's init then turns the SoM on.
//
// Asleep, interrupts are off and nothing returns but a reset, so nothing may hang there:
// - the independent watchdog (IWDG1, on the LSI, about 8 s) runs from the start of the sleep
//   and is kicked at every reading and every 100 ms of a burst. It keeps running in stop mode
//   (option bit FZ_IWDG_STOP = 1, the factory value, checked at each sleep: if it is 0 the
//   panda doesn't use stop mode, so a stuck WFI is still caught). A hang ends in a watchdog
//   reset, and every reset turns the SoM on: the wake reason is `fault`;
// - every wait on the hardware (clocks, ADC, DTS, RTC, IWDG) has its own limit. A clock or
//   ADC that doesn't come up is a `fault` wake too. After SCOUT_FAULT_WAKES of those in a
//   row the next sleep runs degraded: no full clock (so no bursts, no temperature) and no
//   stop mode, only the 4 Hz readings, the engine wake and the backstop;
// - before each stop: every EXTI line masked but 19 (the RTC wakeup), every pending bit
//   cleared, EXTI and NVIC first and the RTC's WUTF last, and the WFI skipped if WUTF is
//   already set again (a tick that came in between). `deep` in the status means the chip
//   really entered stop mode (PWR STOPF after a WFI), not just that the RTC started.
//
// The boot guard (wake.h): after a timer, step or backstop wake, a SoM that hasn't said
// "booted ok" within 10 minutes with no sign of driving is held in reset and the panda
// sleeps again. And a SoM that armed but hangs in its shutdown (GPIO high, no heartbeat and
// no request for 5 minutes) is held in reset and the panda sleeps on the armed config.
// Only on the 3X (tres), whose panda drives the SoM's reset line (GPIOC12). The comma four
// (cuatro) has no reset line: there the panda can only say so (status flag `hung`) and wait
// for the SoM's own way off (AGNOS power_monitor powers it off an hour after its software's
// watchdog file goes stale, then the ordinary sleep entry below runs on the defaults).
//
// The kick after a wake (wake.h scout_kick_t, the four only): a SoM whose GPIO is still low
// and whose input current is a SoM's that is off, 60 s after a wake from a sleep, gets the
// panda reset again (comma's init kicks it again), up to 3 times a wake.
//
// Only built with -DSCOUT (README.md).

#include "board/scout/wake.h"

void set_safety_mode(uint16_t mode, uint16_t param);

#define SCOUT_BKP_MAGIC         0x32544353U   // "SCT2"
#define SCOUT_ARM_TTL_S         600U          // an arming lasts this long while the SoM's GPIO is high...
                                              // ...and doesn't lapse once it is low (the sleep follows)
#define SCOUT_OFF_ARMED_S       10U           // SoM off this long after arming: sleep
#define SCOUT_OFF_UNARMED_S     300U          // SoM off this long without arming: sleep on the defaults
#define SCOUT_NO_HEARTBEAT_S    3U
#define SCOUT_TEMP_EVERY        3600U         // samples: a temperature every 15 minutes
#define SCOUT_PERSIST_EVERY     240U          // samples: the record is saved every minute
#define SCOUT_SOM_ON_SAMPLES    2U
#define SCOUT_RTC_WUTR          499U          // LSI 32 kHz / 16 = 2 kHz: 500 counts, 250 ms
#define SCOUT_EXTI_RTC_WKUP     19U
#define SCOUT_IWDG_PR           4U            // LSI / 64: 500 Hz
#define SCOUT_IWDG_RLR          3999U         // 4000 counts: 8 s
#define SCOUT_SPIN              2000000U      // the limit on any wait for a hardware bit (tens of ms)
#define SCOUT_FAULT_WAKES       3U            // fault wakes in a row: the next sleep runs degraded

// what scout_sleep is for
#define SCOUT_SLEEP_NORMAL      0U            // the SoM is off
#define SCOUT_SLEEP_GUARD       1U            // no boot ok: the SoM held in reset, the defaults
#define SCOUT_SLEEP_HUNG        2U            // armed, but its shutdown never ended: held in reset, the armed config

// sleeping: what the record says about the last sleep
#define SCOUT_SLEEP_NO          0U
#define SCOUT_SLEEP_ASLEEP      1U            // a reset now was not one of ours
#define SCOUT_SLEEP_WOKE        2U            // our own reset, the first boot after it

// fault: what went wrong in the last fault wake (kept in the record, for the bench)
#define SCOUT_FAULT_NONE        0U
#define SCOUT_FAULT_CLOCK       1U            // HSE, PLL1 or the voltage scaling didn't come up
#define SCOUT_FAULT_ADC         2U            // ADC1 didn't come up, or gave no readings
#define SCOUT_FAULT_WATCHDOG    3U            // the IWDG reset the panda while asleep
#define SCOUT_FAULT_HANDLER     4U            // a HardFault or NMI reset it while asleep

typedef struct {
  uint32_t magic;
  uint32_t size;
  uint32_t seq;
  uint32_t clock_s;
  uint32_t woke_at_s;
  uint32_t slept_s;
  uint8_t reason;
  uint8_t flags;
  uint8_t reset_count;
  uint8_t sleeping;
  uint16_t wake_mv;
  uint16_t min_mv;
  uint16_t max_mv;
  uint16_t timer_skips;
  uint16_t bursts;
  uint8_t fault;            // SCOUT_FAULT_*
  uint8_t fault_wakes;      // fault wakes in a row
  uint32_t stops;           // WFIs that really entered stop mode, that sleep
  scout_guard_t guard;      // the boot guard for this wake
  scout_kick_t kick;        // the kick after a wake (the four)
  scout_step_hist_t hist;
  scout_readings_t rd;
  uint32_t crc;
} scout_bkp_t;

// Backup SRAM (0x38800000): not cleared by the boot RAM test, kept through resets
__attribute__((section(".backup_sram"))) static scout_bkp_t scout_bkp;

static scout_config_t scout_next_cfg;       // what SCOUT_REQ_SET writes
static scout_config_t scout_armed_cfg;      // what SCOUT_REQ_ARM took
static uint32_t scout_armed_until_s = 0U;   // 0: not armed
static uint32_t scout_last_req_s = 0U;      // the clock at the last Scout request
static uint32_t scout_som_off_s = 0U;
static volatile bool scout_sleep_pending = false;
static volatile bool scout_burst_pending = false;
static volatile bool scout_guard_pending = false;
static volatile bool scout_hung_pending = false;
static volatile bool scout_saw_crank = false;    // an awake burst measured a crank (the guard's sign of driving)
static volatile bool scout_rekick_pending = false;  // the four's SoM didn't come on after a wake: reset again
static uint16_t scout_burst_rest_mv = 0U;
static scout_watch_t scout_watch;
static scout_wake_t scout_w;
static scout_burst_t scout_b;

static void scout_bkp_seal(void) {
  scout_bkp.crc = scout_crc32(&scout_bkp, (uint32_t)sizeof(scout_bkp) - 4U);
}

static bool scout_bkp_valid(void) {
  return (scout_bkp.magic == SCOUT_BKP_MAGIC) && (scout_bkp.size == sizeof(scout_bkp)) &&
         (scout_bkp.crc == scout_crc32(&scout_bkp, (uint32_t)sizeof(scout_bkp) - 4U));
}

static bool scout_armed(void) {
  return scout_armed_until_s != 0U;
}

static void scout_current_config(scout_config_t *c) {
  if (scout_armed()) {
    *c = scout_armed_cfg;
  } else {
    scout_config_defaults(c);
  }
  scout_config_clamp(c);
}

static inline void scout_iwdg_kick(void) {
  IND_WDG->KR = 0xAAAAU;      // no effect on a watchdog that isn't running
}

// Called once from main(), before RCC->RSR is cleared.
void scout_boot_init(void) {
  register_set_bits(&(RCC->AHB4ENR), RCC_AHB4ENR_BKPRAMEN);
  register_set_bits(&(PWR->CR1), PWR_CR1_DBP);
  uint32_t spin = SCOUT_SPIN;
  while (((PWR->CR1 & PWR_CR1_DBP) == 0U) && (spin > 0U)) {
    spin--;
  }

  // A power-on leaves backup SRAM (and its ECC) undefined: written whole, by words, before
  // anything reads it
  uint32_t rsr = RCC->RSR;
  bool power_lost = (rsr & (RCC_RSR_PORRSTF | RCC_RSR_BORRSTF)) != 0U;
  if (power_lost || !scout_bkp_valid()) {
    volatile uint32_t *p = (volatile uint32_t *)&scout_bkp;
    for (uint32_t i = 0U; i < (sizeof(scout_bkp) / 4U); i++) {
      p[i] = 0U;
    }
    scout_bkp.magic = SCOUT_BKP_MAGIC;
    scout_bkp.size = sizeof(scout_bkp);
    scout_bkp.reason = power_lost ? SCOUT_WAKE_POWER_ON : SCOUT_WAKE_PANDA_RESET;
    scout_bkp.flags = power_lost ? 0U : SCOUT_ST_RECORD_LOST;
    scout_bkp.rd.version = SCOUT_PROTO_VERSION;
    scout_readings_seal(&scout_bkp.rd);
    scout_kick_clear(&scout_bkp.kick);
  } else if (scout_bkp.sleeping == SCOUT_SLEEP_ASLEEP) {
    // reset while asleep, and not by us: the watchdog or a fault handler (a hang or a crash
    // in the sleep loop), or the SoM's reset pin (pandad resets the panda)
    bool wdg = (rsr & RCC_RSR_IWDG1RSTF) != 0U;
    bool soft = (rsr & RCC_RSR_SFTRSTF) != 0U;   // our wakes reset this way too, but mark the record WOKE first
    scout_bkp.sleeping = SCOUT_SLEEP_NO;
    scout_bkp.reason = (wdg || soft) ? SCOUT_WAKE_FAULT : SCOUT_WAKE_PANDA_RESET;
    if (wdg || soft) {
      scout_bkp.fault = wdg ? SCOUT_FAULT_WATCHDOG : SCOUT_FAULT_HANDLER;
      if (scout_bkp.fault_wakes < 0xFFU) {
        scout_bkp.fault_wakes++;
      }
    }
    scout_bkp.woke_at_s = scout_bkp.clock_s;
    scout_bkp.reset_count = 0U;
    scout_guard_wake(&scout_bkp.guard, scout_bkp.reason, scout_bkp.clock_s, 0U);   // no guard
    scout_kick_wake(&scout_bkp.kick, scout_bkp.reason, scout_bkp.clock_s);         // a fault wake is kicked again
  } else if (scout_bkp.sleeping == SCOUT_SLEEP_WOKE) {
    scout_bkp.sleeping = SCOUT_SLEEP_NO;
  } else {
    if (scout_bkp.reset_count < 0xFFU) {
      scout_bkp.reset_count++;
    }
  }
  scout_bkp_seal();
  scout_config_defaults(&scout_next_cfg);
  scout_config_defaults(&scout_armed_cfg);
}

// ---- while the SoM is on ----

// Any Scout control request (comms.h): the SoM is alive
void scout_request_seen(void) {
  scout_last_req_s = scout_bkp.clock_s;
}

// 1 Hz, from the tick handler
void scout_tick_1hz(bool started, uint32_t heartbeat_age_s) {
  scout_bkp.clock_s++;
  bool som_gpio = current_board->read_som_gpio();

  // the arming lapses only while the SoM is still up: once its GPIO is low it holds until the sleep
  if (scout_armed() && som_gpio && (scout_bkp.clock_s >= scout_armed_until_s)) {
    scout_armed_until_s = 0U;
  }
  bool som_off = !som_gpio && (heartbeat_age_s >= SCOUT_NO_HEARTBEAT_S);
  scout_som_off_s = (som_off && !started) ? (scout_som_off_s + 1U) : 0U;
  uint32_t need = scout_armed() ? SCOUT_OFF_ARMED_S : SCOUT_OFF_UNARMED_S;
  if (scout_som_off_s >= need) {
    scout_sleep_pending = true;
  }

  // the boot guard: a SoM up since a timer or step wake that never said boot ok
  uint16_t mv = (uint16_t)MIN(current_board->read_voltage_mV(), 0xFFFFU);
  bool boot_ok = (scout_bkp.flags & SCOUT_ST_BOOT_OK) != 0U;
  bool crank = scout_saw_crank;
  scout_saw_crank = false;
  bool fire = scout_guard_tick(&scout_bkp.guard, scout_bkp.clock_s, mv, started, crank, boot_ok);

  // a SoM that armed but never finished powering off
  bool hung = scout_shutdown_hung(scout_armed(), som_gpio, heartbeat_age_s, scout_bkp.clock_s - scout_last_req_s) && !started;

  // the four: a SoM that didn't come on after a wake gets a second kick (wake.h)
  uint16_t ma = (uint16_t)MIN(current_board->read_current_mA(), 0xFFFFU);
  if (scout_kick_tick(&scout_bkp.kick, scout_bkp.clock_s, som_gpio, hw_type == HW_TYPE_CUATRO, ma)) {
    scout_rekick_pending = true;
  }

  if (fire || hung) {
    // only the 3X can hold its SoM in reset. The four can only say so and wait for the SoM
    // to power itself off (power_monitor), after which the ordinary sleep entry runs
    scout_bkp.flags |= SCOUT_ST_HUNG;
    if (hw_type == HW_TYPE_TRES) {
      if (hung) {
        scout_hung_pending = true;
      } else {
        scout_guard_pending = true;
      }
    } else if (hung) {
      scout_armed_until_s = 0U;     // checked once; the defaults apply if it ever powers off
    } else {
    }
  }
  scout_bkp_seal();
}

// SCOUT_REQ_BOOT_OK, from the control handler
void scout_boot_ok(void) {
  ENTER_CRITICAL();
  scout_bkp.flags |= SCOUT_ST_BOOT_OK;
  scout_bkp_seal();
  EXIT_CRITICAL();
}

// 8 Hz, from the tick handler: is a crank starting?
void scout_tick_8hz(void) {
  // if a sleep's watchdog survived the wake's reset (it shouldn't, bench check), this keeps
  // it from resetting comma's firmware
  scout_iwdg_kick();
  if (!scout_burst_pending) {
    scout_config_t c;
    scout_current_config(&c);
    uint16_t mv = (uint16_t)MIN(current_board->read_voltage_mV(), 0xFFFFU);
    uint16_t rest = 0U;
    if (scout_watch_tick(&scout_watch, mv, c.v[SCOUT_KEY_CRANK_MV], &rest)) {
      scout_burst_rest_mv = rest;
      scout_burst_pending = true;
    }
  }
}

static uint16_t scout_read_mv_locked(void) {
  ENTER_CRITICAL();
  uint32_t mv = current_board->read_voltage_mV();
  EXIT_CRITICAL();
  return (uint16_t)MIN(mv, 0xFFFFU);
}

// 3 s at 1 kHz in the main loop, interrupts still served between readings
static void scout_awake_burst(void) {
  scout_config_t c;
  scout_current_config(&c);
  scout_burst_begin(&scout_b, scout_burst_rest_mv, c.v[SCOUT_KEY_CRANK_MV]);
  uint32_t t0 = microsecond_timer_get();
  for (uint32_t i = 0U; i < SCOUT_BURST_MS; i++) {
    while (get_ts_elapsed(microsecond_timer_get(), t0) < (i * 1000U)) {}
    scout_burst_feed(&scout_b, scout_read_mv_locked());
  }
  if (scout_burst_is_crank(&scout_b)) {
    scout_saw_crank = true;
    float t = dts_get_temperature();
    int8_t temp = (int8_t)CLAMP(t, -40.0f, 125.0f);
    ENTER_CRITICAL();
    scout_wake_add_crank(&scout_bkp.rd, &scout_b, scout_bkp.clock_s - scout_bkp.woke_at_s, temp, SCOUT_CRANK_AWAKE);
    scout_bkp_seal();
    EXIT_CRITICAL();
  }
}

static void scout_sleep(uint8_t why);

// From the main loop
void scout_main_poll(void) {
  if (scout_rekick_pending) {
    // the record (with the kick counted) was sealed by the tick. comma's init kicks the SoM
    // again after this reset, as at every wake
    __DSB();
    NVIC_SystemReset();
  }
  if (scout_burst_pending) {
    scout_awake_burst();
    scout_burst_pending = false;
  }
  if (!harness_check_ignition()) {
    if (scout_hung_pending) {
      scout_sleep(SCOUT_SLEEP_HUNG);
    }
    if (scout_guard_pending) {
      scout_sleep(SCOUT_SLEEP_GUARD);
    }
    if (scout_sleep_pending) {
      scout_sleep(SCOUT_SLEEP_NORMAL);
    }
  }
  scout_hung_pending = false;
  scout_guard_pending = false;
  scout_sleep_pending = false;
}

// ---- asleep: interrupts off, nothing returns from here but a reset ----

static bool scout_wait_bits(volatile uint32_t *reg, uint32_t mask, uint32_t want) {
  uint32_t spin = SCOUT_SPIN;
  while (((*reg & mask) != want) && (spin > 0U)) {
    spin--;
  }
  return spin > 0U;
}

// IWDG1 from the LSI, about 8 s. Once started it runs until a reset.
static void scout_iwdg_start(void) {
  IND_WDG->KR = 0xCCCCU;                  // start (turns the LSI on)
  IND_WDG->KR = 0x5555U;                  // unlock PR and RLR
  IND_WDG->PR = SCOUT_IWDG_PR;
  IND_WDG->RLR = SCOUT_IWDG_RLR;
  // if the update never lands, the reset value (about 0.5 s) stays: still a watchdog, and
  // the kicks at every reading come faster than that except during a burst
  (void)scout_wait_bits(&(IND_WDG->SR), 0x7U, 0U);
  scout_iwdg_kick();
}

// FZ_IWDG_STOP = 1 (the factory value): the watchdog keeps counting in stop mode
static bool scout_iwdg_runs_in_stop(void) {
  return (FLASH->OPTSR_CUR & FLASH_OPTSR_FZ_IWDG_STOP) != 0U;
}

// hold: the SoM held in reset (3X only, the caller checks)
static void scout_hw_quiet(bool hold) {
  // every GPIO analog (no input buffer, no pulls), then the few that must hold a level
  register_set(&(GPIOA->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(GPIOB->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(GPIOC->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(GPIOD->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(GPIOE->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(GPIOF->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);
  register_set(&(GPIOG->MODER), 0xFFFFFFFFU, 0xFFFFFFFFU);

  // the SoM's power and reset lines stay driven: released (BOOT_STANDBY), or held low
  // (BOOT_RESET, tres GPIOC12). Interrupts are off, so comma's bootkick_tick can't rewrite
  // it; the next wake is a panda reset and comma's init releases it
  current_board->set_bootkick(hold ? BOOT_RESET : BOOT_STANDBY);
  current_board->set_amp_enabled(false);
  // every CAN transceiver off, the main bus too: no CAN wake, by design
  for (uint8_t i = 1U; i <= 4U; i++) {
    current_board->enable_can_transceiver(i, false);
  }
  if (hw_type == HW_TYPE_TRES) {
    // fan and IR power off, not floating
    set_gpio_output(GPIOD, 3, false);
    // the USB block's regulators (tres_init turns them on)
    PWR->CR3 &= ~(PWR_CR3_USB33DEN | PWR_CR3_USBREGEN);
  }
  // inputs read while asleep: the SoM's GPIO (is it on?) and the harness ignition line
  set_gpio_mode(GPIOC, 2, MODE_INPUT);
  set_gpio_pullup(GPIOC, 2, PULL_DOWN);
  set_gpio_mode(current_board->harness_config->GPIO_SBU1, current_board->harness_config->pin_SBU1, MODE_INPUT);
  set_gpio_mode(current_board->harness_config->GPIO_SBU2, current_board->harness_config->pin_SBU2, MODE_INPUT);

  // ADC2 (AVDD check) and the temperature sensor off; ADC1 is powered only to read
  ADC2->CR &= ~(ADC_CR_ADEN);
  ADC2->CR |= ADC_CR_DEEPPWD;
  register_clear_bits(&(DTS->CFGR1), DTS_CFGR1_TS1_START);
  register_clear_bits(&(DTS->CFGR1), DTS_CFGR1_TS1_EN);
  register_clear_bits(&(RCC->APB4ENR), RCC_APB4ENR_DTSEN);
  register_clear_bits(&(RCC->CR), RCC_CR_HSI48ON);
}

// comma's adc_init(ADC1), with every wait bounded. False: ADC1 didn't come up.
static bool scout_adc1_on(void) {
  ADC1->CR &= ~(ADC_CR_ADEN);
  ADC1->CR &= ~(ADC_CR_DEEPPWD);
  ADC1->CR |= ADC_CR_ADVREGEN;
  bool ok = scout_wait_bits(&(ADC1->ISR), ADC_ISR_LDORDY, ADC_ISR_LDORDY);
  if (ok) {
    ADC1->CR &= ~(ADC_CR_ADCALDIF);
    ADC1->CR |= ADC_CR_ADCALLIN;
    ADC1->CR |= ADC_CR_ADCAL;
    ok = scout_wait_bits(&(ADC1->CR), ADC_CR_ADCAL, 0U);
  }
  if (ok) {
    ADC1->ISR |= ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    ok = scout_wait_bits(&(ADC1->ISR), ADC_ISR_ADRDY, ADC_ISR_ADRDY);
  }
  return ok;
}

static void scout_adc1_off(void) {
  if ((ADC1->CR & ADC_CR_ADEN) != 0U) {
    ADC1->CR |= ADC_CR_ADDIS;
    (void)scout_wait_bits(&(ADC1->CR), ADC_CR_ADEN, 0U);
  }
  ADC1->CR &= ~(ADC_CR_ADVREGEN);
  ADC1->CR |= ADC_CR_DEEPPWD;
}

// HSE and PLL1, as comma's clock_init leaves them, every wait bounded. Stop mode drops to the
// HSI with HSE and the PLLs off; the dividers, flash latency and supply set at boot are kept,
// so only the oscillator, the PLL and the switch are redone. False: the clock didn't come up.
static bool scout_full_clock(void) {
  bool ok = true;
  if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL1) {
    register_set(&(PWR->D3CR), PWR_D3CR_VOS_1 | PWR_D3CR_VOS_0, 0xC000U);   // VOS1, as clock_init
    ok = scout_wait_bits(&(PWR->CSR1), PWR_CSR1_ACTVOSRDY, PWR_CSR1_ACTVOSRDY);
    if (ok) {
      register_set_bits(&(RCC->CR), RCC_CR_HSEON);
      ok = scout_wait_bits(&(RCC->CR), RCC_CR_HSERDY, RCC_CR_HSERDY);
    }
    if (ok) {
      register_set_bits(&(RCC->CR), RCC_CR_PLL1ON);
      ok = scout_wait_bits(&(RCC->CR), RCC_CR_PLL1RDY, RCC_CR_PLL1RDY);
    }
    if (ok) {
      register_set(&(RCC->CFGR), RCC_CFGR_SW_PLL1, 0x7U);
      ok = scout_wait_bits(&(RCC->CFGR), RCC_CFGR_SWS, RCC_CFGR_SWS_PLL1);
    }
  }
  return ok;
}

// us at full clock (the microsecond timer counts microseconds only then), bounded by a spin
// count too in case the timer doesn't run
static void scout_wait_us(uint32_t us) {
  uint32_t t0 = microsecond_timer_get();
  uint32_t spin = us * 50U;
  while ((get_ts_elapsed(microsecond_timer_get(), t0) < us) && (spin > 0U)) {
    spin--;
  }
}

// 0: no reading (ADC1 didn't come up, or a stuck conversion: comma's adc_get_raw reads 0)
static uint16_t scout_sleep_read_mv(void) {
  uint32_t mv = 0U;
  if (scout_adc1_on()) {
    mv = current_board->read_voltage_mV();
  }
  scout_adc1_off();
  return (uint16_t)MIN(mv, 0xFFFFU);
}

// the die temperature, at full clock (the DTS formula assumes a 60 MHz APB4). Unknown when
// the clock or the sensor doesn't come up.
static int8_t scout_sleep_temp_c(bool clock_ok) {
  int8_t r = (int8_t)SCOUT_TEMP_UNKNOWN;
  if (clock_ok) {
    register_set_bits(&(RCC->APB4ENR), RCC_APB4ENR_DTSEN);
    // comma's dts_init, its wait bounded
    register_set(&(DTS->CFGR1), (((uint32_t) DTS_SMP_TIME << DTS_CFGR1_TS1_SMP_TIME_Pos) | ((uint32_t) DTS_HSREF_DIV << DTS_CFGR1_HSREF_CLK_DIV_Pos)),
      (DTS_CFGR1_TS1_SMP_TIME_Msk | DTS_CFGR1_REFCLK_SEL_Msk | DTS_CFGR1_Q_MEAS_OPT_Msk | DTS_CFGR1_HSREF_CLK_DIV_Msk | DTS_CFGR1_TS1_INTRIG_SEL_Msk));
    register_set_bits(&(DTS->CFGR1), DTS_CFGR1_TS1_EN);
    if (scout_wait_bits(&(DTS->SR), DTS_SR_TS1_RDY, DTS_SR_TS1_RDY)) {
      register_set_bits(&(DTS->CFGR1), DTS_CFGR1_TS1_START);
      scout_wait_us(2000U);   // a few measurements
      float t = dts_get_temperature();
      r = (t == 0.0f) ? (int8_t)SCOUT_TEMP_UNKNOWN : (int8_t)CLAMP(t, -40.0f, 125.0f);
    }
    register_clear_bits(&(DTS->CFGR1), DTS_CFGR1_TS1_START);
    register_clear_bits(&(DTS->CFGR1), DTS_CFGR1_TS1_EN);
    register_clear_bits(&(RCC->APB4ENR), RCC_APB4ENR_DTSEN);
    register_clear_bits(&(RCC->CR), RCC_CR_HSI48ON);
  }
  return r;
}

// Every EXTI line masked but the RTC wakeup (19), as interrupt and as event, on every
// register bank (the direct lines are unmasked after reset), no D3 pending mask, and every
// pending bit cleared. A line left unmasked can keep the chip out of stop mode or end a WFI.
static void scout_exti_rtc_only(void) {
  EXTI->IMR1 = (1UL << SCOUT_EXTI_RTC_WKUP);
  EXTI->EMR1 = 0U;
  EXTI->IMR2 = 0U;
  EXTI->EMR2 = 0U;
  EXTI->IMR3 = 0U;
  EXTI->EMR3 = 0U;
  EXTI->D3PMR1 = 0U;
  EXTI->D3PMR2 = 0U;
  EXTI->D3PMR3 = 0U;
  EXTI->RTSR1 = (1UL << SCOUT_EXTI_RTC_WKUP);
  EXTI->FTSR1 = 0U;
  EXTI->RTSR2 = 0U;
  EXTI->FTSR2 = 0U;
  EXTI->RTSR3 = 0U;
  EXTI->FTSR3 = 0U;
  EXTI->PR1 = 0xFFFFFFFFU;
  EXTI->PR2 = 0xFFFFFFFFU;
  EXTI->PR3 = 0xFFFFFFFFU;
}

// The RTC's wakeup timer on the LSI, which keeps running in stop mode. False when the
// backup domain already has another RTC clock: then the panda waits awake instead.
static bool scout_rtc_start(void) {
  RCC->CSR |= RCC_CSR_LSION;
  bool ok = scout_wait_bits(&(RCC->CSR), RCC_CSR_LSIRDY, RCC_CSR_LSIRDY);
  uint32_t sel = RCC->BDCR & RCC_BDCR_RTCSEL;
  if (ok && (sel == 0U)) {
    RCC->BDCR |= RCC_BDCR_RTCSEL_1;          // LSI
  } else if (sel != RCC_BDCR_RTCSEL_1) {
    ok = false;
  } else {
  }
  if (ok) {
    RCC->BDCR |= RCC_BDCR_RTCEN;
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN;
    RTC->WPR = 0xCAU;
    RTC->WPR = 0x53U;
    RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
    ok = scout_wait_bits(&(RTC->ISR), RTC_ISR_WUTWF, RTC_ISR_WUTWF);
    if (ok) {
      RTC->WUTR = SCOUT_RTC_WUTR;
      RTC->CR = (RTC->CR & ~RTC_CR_WUCKSEL) | RTC_CR_WUTIE | RTC_CR_WUTE;   // WUCKSEL 0: RTC clock / 16
      RTC->ISR &= ~RTC_ISR_WUTF;
    }
    RTC->WPR = 0xFFU;
  }
  scout_exti_rtc_only();
  if (ok) {
    NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
    // enabled but never taken: PRIMASK is set, so it only ends the WFI
    NVIC_EnableIRQ(RTC_WKUP_IRQn);
  }
  return ok;
}

// A spin of about `ms` on the HSI, for when nothing else can time a wait (no RTC, no clock)
static void scout_spin_ms(uint32_t ms) {
  for (uint32_t i = 0U; i < ms; i++) {
    scout_iwdg_kick();
    for (volatile uint32_t k = 0U; k < 60000U; k++) {}
  }
}

// Until the next 250 ms tick. rtc: the RTC wakeup runs. stop: stop mode is allowed (else a
// plain WFI, still woken by the RTC). True when this wait really was stop mode.
static bool scout_sleep_wait(bool rtc, bool stop, bool degraded) {
  bool stopped = false;
  if (rtc) {
    // the pending bits first and the RTC's flag last: a tick between them then leaves
    // a pending bit (an early WFI exit), never a WUTF that is high with nothing pending
    EXTI->PR1 = (1UL << SCOUT_EXTI_RTC_WKUP);
    NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
    RTC->WPR = 0xCAU;
    RTC->WPR = 0x53U;
    RTC->ISR &= ~RTC_ISR_WUTF;
    RTC->WPR = 0xFFU;
    __DSB();
    // a tick that already came: its edge may be gone, so don't wait for it
    if ((RTC->ISR & RTC_ISR_WUTF) == 0U) {
      PWR->CPUCR |= PWR_CPUCR_CSSF;
      if (stop) {
        // stop mode (not standby) in every domain, D3 not held in run, lowest stop voltage, flash in low power
        PWR->CPUCR &= ~(PWR_CPUCR_PDDS_D1 | PWR_CPUCR_PDDS_D2 | PWR_CPUCR_PDDS_D3 | PWR_CPUCR_RUN_D3);
        PWR->CR1 = (PWR->CR1 & ~(PWR_CR1_SVOS | PWR_CR1_FLPS)) | PWR_CR1_SVOS_0 | PWR_CR1_FLPS;
        SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
      } else {
        SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
      }
      __DSB();
      __ISB();
      // cppcheck-suppress misra-c2012-17.3 ; CMSIS __WFI macro expands to inline asm
      __WFI();
      SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
      stopped = stop && ((PWR->CPUCR & PWR_CPUCR_STOPF) != 0U);
      // after stop: on the HSI (64 MHz), PLLs off: enough for the ADC
    }
  } else if (!degraded && scout_full_clock()) {
    scout_wait_us(SCOUT_SAMPLE_MS * 1000U);
  } else {
    scout_spin_ms(SCOUT_SAMPLE_MS);
  }
  return stopped;
}

// 0 when the clock didn't come up (the caller treats it as a fault)
static uint8_t scout_sleep_burst(scout_wake_t *w, bool *clock_ok) {
  *clock_ok = scout_full_clock();     // the microsecond timer counts microseconds again
  uint8_t act = SCOUT_ACT_NONE;
  if (*clock_ok && scout_adc1_on()) {
    scout_burst_begin(&scout_b, w->held_mv, w->cfg.v[SCOUT_KEY_CRANK_MV]);
    uint32_t t0 = microsecond_timer_get();
    for (uint32_t i = 0U; i < SCOUT_BURST_MS; i++) {
      uint32_t spin = 30000U;
      while ((get_ts_elapsed(microsecond_timer_get(), t0) < (i * 1000U)) && (spin > 0U)) {
        spin--;
      }
      if ((i % SCOUT_BURST_BLOCK) == 0U) {
        scout_iwdg_kick();
      }
      scout_burst_feed(&scout_b, (uint16_t)MIN(current_board->read_voltage_mV(), 0xFFFFU));
    }
    act = scout_wake_burst_result(w, &scout_b);
  } else {
    *clock_ok = false;
  }
  scout_adc1_off();
  return act;
}

static void scout_sleep_save(const scout_wake_t *w) {
  uint32_t slept = w->now_ms / 1000U;
  scout_bkp.clock_s = w->clock0_s + slept;
  scout_bkp.slept_s = slept;
  scout_bkp.min_mv = w->min_mv;
  scout_bkp.max_mv = w->max_mv;
  scout_bkp.timer_skips = w->timer_skips;
  scout_bkp.bursts = w->bursts;
  scout_bkp_seal();
}

static void scout_sleep_wake(const scout_wake_t *w, uint8_t fault) {
  scout_sleep_save(w);
  scout_bkp.reason = w->reason;
  scout_bkp.wake_mv = w->wake_mv;
  scout_bkp.woke_at_s = scout_bkp.clock_s;
  scout_bkp.reset_count = 0U;
  if (w->reason == SCOUT_WAKE_FAULT) {
    scout_bkp.fault = fault;
    if (scout_bkp.fault_wakes < 0xFFU) {
      scout_bkp.fault_wakes++;
    }
  } else {
    scout_bkp.fault_wakes = 0U;
  }
  scout_guard_wake(&scout_bkp.guard, w->reason, scout_bkp.clock_s, w->held_mv);
  scout_kick_wake(&scout_bkp.kick, w->reason, scout_bkp.clock_s);
  scout_bkp.sleeping = SCOUT_SLEEP_WOKE;
  scout_bkp_seal();
  __DSB();
  // comma's init holds the bootkick line: the SoM turns on
  NVIC_SystemReset();
}

static void scout_sleep_fault(scout_wake_t *w, uint8_t fault) {
  w->reason = SCOUT_WAKE_FAULT;
  w->wake_mv = w->held_mv;
  scout_sleep_wake(w, fault);
}

// why: SCOUT_SLEEP_*. The guard's sleep takes the defaults, a hung shutdown's the armed
// config; both hold the SoM in reset (3X only) and have no som_on wake (the SoM can't come
// on by itself while held, and PC2 may read anything)
static void scout_sleep(uint8_t why) {
  scout_config_t cfg;
  bool hold = (why != SCOUT_SLEEP_NORMAL) && (hw_type == HW_TYPE_TRES);
  if ((why != SCOUT_SLEEP_NORMAL) && !hold) {
    return;   // the four: nothing to hold the SoM with
  }
  bool armed = scout_armed() && (why != SCOUT_SLEEP_GUARD);
  if (why == SCOUT_SLEEP_GUARD) {
    scout_config_defaults(&cfg);
    scout_config_clamp(&cfg);
  } else {
    scout_current_config(&cfg);
  }

  // the car side quiet first, while interrupts still run
  set_safety_mode(SAFETY_SILENT, 0U);
  set_power_save_state(true);
  current_board->set_ir_power(0U);
  fan_set_power(0U);
  current_board->set_siren(false);

  disable_interrupts();
  // from here a hang anywhere ends in a watchdog reset, which turns the SoM on
  scout_iwdg_start();
  for (uint32_t i = 0U; i < 8U; i++) {
    NVIC->ICER[i] = 0xFFFFFFFFU;
    NVIC->ICPR[i] = 0xFFFFFFFFU;
  }

  // faults in a row: run this sleep degraded, with nothing that has hung before
  bool degraded = scout_bkp.fault_wakes >= SCOUT_FAULT_WAKES;

  scout_bkp.seq++;
  scout_bkp.sleeping = SCOUT_SLEEP_ASLEEP;
  scout_bkp.reason = SCOUT_WAKE_NONE;
  scout_bkp.reset_count = 0U;
  scout_bkp.stops = 0U;
  // a new sleep clears the boot ok
  scout_bkp.flags = SCOUT_ST_READINGS | (armed ? SCOUT_ST_ARMED_SLEEP : 0U) |
                    (hold ? (SCOUT_ST_GUARD | SCOUT_ST_HUNG) : 0U);
  scout_guard_sleep(&scout_bkp.guard, cfg.v[SCOUT_KEY_WAKE_MV]);
  scout_wake_init(&scout_w, &cfg, &scout_bkp.rd, &scout_bkp.hist, scout_bkp.clock_s, scout_bkp.seq);
  scout_armed_until_s = 0U;
  scout_bkp_seal();

  bool clock_ok = !degraded && scout_full_clock();
  if (!degraded && !clock_ok) {
    scout_sleep_fault(&scout_w, SCOUT_FAULT_CLOCK);
  }
  int8_t temp = scout_sleep_temp_c(clock_ok);
  scout_hw_quiet(hold);
  bool rtc = scout_rtc_start();
  bool stop = rtc && !degraded && scout_iwdg_runs_in_stop();
  scout_bkp_seal();

  uint32_t n = 0U;
  uint32_t som_on = 0U;
  while (true) {
    scout_iwdg_kick();
    if (!degraded && (n > 0U) && ((n % SCOUT_TEMP_EVERY) == 0U)) {
      clock_ok = scout_full_clock();
      if (!clock_ok) {
        scout_sleep_fault(&scout_w, SCOUT_FAULT_CLOCK);
      }
      temp = scout_sleep_temp_c(clock_ok);
    }
    uint8_t act = scout_wake_sample(&scout_w, scout_sleep_read_mv(), temp);
    if (act == SCOUT_ACT_FAULT) {
      if (!degraded) {
        scout_sleep_fault(&scout_w, SCOUT_FAULT_ADC);
      }
      act = SCOUT_ACT_NONE;
    }
    if (act == SCOUT_ACT_BURST) {
      if (degraded) {
        act = scout_wake_no_burst(&scout_w);
      } else {
        bool burst_clock = false;
        act = scout_sleep_burst(&scout_w, &burst_clock);
        if (!burst_clock) {
          scout_sleep_fault(&scout_w, SCOUT_FAULT_CLOCK);
        }
      }
    }
    if ((act != SCOUT_ACT_WAKE) && harness_check_ignition()) {
      scout_w.reason = SCOUT_WAKE_IGNITION;
      scout_w.wake_mv = scout_w.held_mv;
      act = SCOUT_ACT_WAKE;
    }
    som_on = (get_gpio_input(GPIOC, 2) != 0) ? (som_on + 1U) : 0U;
    if ((act != SCOUT_ACT_WAKE) && !hold && (som_on >= SCOUT_SOM_ON_SAMPLES)) {
      scout_w.reason = SCOUT_WAKE_SOM;
      scout_w.wake_mv = scout_w.held_mv;
      act = SCOUT_ACT_WAKE;
    }
    if (act == SCOUT_ACT_WAKE) {
      scout_sleep_wake(&scout_w, SCOUT_FAULT_NONE);
    }
    n++;
    if ((n % SCOUT_PERSIST_EVERY) == 0U) {
      scout_sleep_save(&scout_w);
    }
    if (scout_sleep_wait(rtc, stop, degraded)) {
      if (scout_bkp.stops == 0U) {
        scout_bkp.flags |= SCOUT_ST_DEEP;    // stop mode really entered
        scout_bkp_seal();
      }
      scout_bkp.stops++;
    }
  }
}
