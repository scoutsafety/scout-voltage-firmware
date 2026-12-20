# Scout voltage firmware

Firmware for the STM32H7 in a comma 3X or comma four, the small chip that stays powered
from the car while the main computer is off. It watches the car battery's voltage and
decides when to turn the main computer back on: when the engine starts, when someone opens
a door, on a timer, or after 25 hours no matter what. In between, the chip sits in stop
mode and draws almost nothing.

It runs on comma's [panda](https://github.com/commaai/panda) firmware. The change to comma's
own files is one small patch, every line behind `#ifdef SCOUT`; the rest is new code in
`src/board/scout/`.

## What it does

The main computer (the SoM) arms the chip before it powers off. Then the chip:

- **Sleeps in stop mode**, woken by the RTC 4 times a second to read the input voltage.
  CAN transceivers, fan, IR, the USB regulator, ADC2 and the temperature sensor are off,
  and every EXTI line but the RTC's is masked.
- **Wakes the SoM** on any of these:

| Wake | When |
| --- | --- |
| `engine` | At or over 13.0 V for 2 s (the alternator is charging) |
| `crank` | The starter's dip: under 11.0 V, or 1.0 V under rest, for 100 ms in all, then a 0.7 V recovery. Sampled at 1 kHz in a 3 s burst that starts on a 0.4 V fall |
| `step` | A 0.3 V step up or down held 0.5 s, from a 16 s baseline. A door or an unlock wakes the car's own modules, and the battery shows it |
| `timer` | Every N minutes, only while the held voltage is at or over 12.1 V |
| `ignition` | The harness ignition line |
| `som_on` | The SoM turned itself on |
| `max_asleep` | 25 hours asleep |
| `fault` | The watchdog fired, a clock or the ADC didn't come up, or readings went missing |

- **Protects a weak battery.** Under a rest voltage of 11.5 V, only the engine and a real
  crank wake it. Step wakes back off by themselves: 3 in an hour turn them off for 1, then
  2, 4 and 8 hours, and 12 in a day turn them off for the rest of the day.
- **Keeps a record** in backup SRAM that survives the reset: why it woke, how long it
  slept, the lowest and highest voltage, rest readings at 30 minutes, 2, 6 and 24 hours
  after parking, a voltage log every 30 minutes, and every crank (lowest 100 ms median,
  the voltage before it, time under the line, chip temperature). The SoM reads it at boot
  over control requests `0x70` to `0x76`.

## Nothing can hang asleep

Asleep, interrupts are off and only a reset ends the loop, so a hang would last until
someone unplugs the device.

- The independent watchdog (about 8 s) runs for the whole sleep and keeps counting in stop
  mode. The firmware checks the option bit that allows that at every sleep, and skips stop
  mode if it's off rather than lose the watchdog.
- Every wait on the hardware has a limit: HSE, PLL, voltage scaling, the ADC's regulator,
  calibration and ready, the temperature sensor, the LSI, the RTC.
- Every wake is a panda reset, and comma's init turns the SoM on at every reset. So a bug
  means an early, late or extra wake, never a device that can't come back.
- After 3 fault wakes in a row, the next sleep runs degraded (no bursts, no stop mode) but
  still wakes on the engine, the timer and the 25-hour backstop.
- **Boot guard (3X):** after a timer, step or backstop wake, if the SoM doesn't report a
  healthy boot within 10 minutes and nothing looks like driving, the chip holds it in reset
  and sleeps again. A SoM that hangs in its own shutdown gets the same.
- **Second kick (four):** the four's SoM wakes from ship mode on an edge of `DC_IN_EN_N`.
  If 60 s after a wake the SoM's GPIO never went high and the input current is that of a
  SoM that's off, the chip resets itself and kicks again, up to 3 times.

## Layout

| Path | What |
| --- | --- |
| `src/board/scout/wake.h` | The decisions: the 4 Hz logic, crank bursts, step back-off, readings, the boot guard, the wire structs. No hardware access, only `stdint.h` and `stdbool.h` |
| `src/board/scout/sleep.h` | The hardware: backup SRAM record, the 1 Hz and 8 Hz hooks, stop mode, RTC, ADC, the watchdog |
| `src/board/scout/comms.h` | The control requests the SoM uses |
| `patches/0001-scout-sleep-and-two-key-bootstub.patch` | The only change to comma's files: build flags, four calls in `main.c`, the new requests, and a bootstub that accepts a second signing key so comma's own firmware still runs under it |
| `tests/test_wake.c` | Host tests of `wake.h` |

## Tests

`wake.h` is the exact header the firmware compiles, and it builds on a laptop:

```sh
make test
```

That runs about 400,000 checks: engine, cranks (strong and weak batteries, plateaus, slow
recoveries), short dips, steps and slow drift, timers and the voltage floor, the back-off,
rest marks, the log, the boot guard and the four's second kick.

## Build

On a copy of comma's panda at `bf14f32`: apply the patch, copy `src/board/scout/` into
its `board/`, and put your public key at `board/crypto/certs/scout.pub`. Then build with
comma's toolchain (`comma-deps-gcc-arm-none-eabi` 13.2.1 and scons 4.11.1, both on PyPI):

```sh
git apply patches/0001-scout-sleep-and-two-key-bootstub.patch
SCOUT=1 RELEASE=1 CERT=board/crypto/certs/debug \
  scons -j8 board/obj/panda_h7.bin.signed board/obj/bootstub.panda_h7.bin
```

Sign the application with your own key afterwards; `CERT` only signs scons' throwaway copy.

A Scout build is always a release build, because a debug bootstub would also accept comma's
public debug key.

Running on comma four and comma 3X devices since November 2026.

## License

MIT. comma's panda is MIT too.
