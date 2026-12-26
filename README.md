# Gaz Tech Industries RC PWM

RC PWM receiver decoder for ESP32 (Arduino core 3.x). It measures the servo pulses (about 1000 to 2000 µs, usually at 50 Hz) from a PWM receiver on up to 8 pins.

On chips with an **MCPWM** unit (ESP32, ESP32-S3, ESP32-C6) the pulse edges are timestamped by the MCPWM capture hardware. The time is latched when the edge happens and the interrupt only reads it later, so a late interrupt from Wi-Fi, LED updates or flash writes can't stretch or shrink a reading. Chips without MCPWM (ESP32-C3, ESP32-S2) fall back to GPIO interrupts that timestamp the edge themselves, which jitters more. It was written for [PixelDrift](https://github.com/Cobalt6700/pixeldrift), where interrupt-timed readings jumped around while the LEDs and Wi-Fi were busy.

## Wiring (ESP32)

```
Receiver CHn signal ── 1k ── any free GPIO
Receiver GND ─────────────── ESP32 GND
```

Each input gets the chip's internal pull-down, so an unplugged lead reads as no signal. ESP32 pins are 3.3 V only. Most receivers' signal pins are 3.3 V, but check yours; if it is above 3.3 V, use a divider or level shifter.

## Installing

PlatformIO (`platformio.ini`), pinned to a release tag:

```ini
lib_deps =
    https://github.com/GazTech-Industries/RC_PWM_Decoder.git#v1.0.1
```

Arduino IDE: download the repository as a zip and use *Sketch > Include Library > Add .ZIP Library*.

## Usage

```cpp
#include "rc_pwm_decoder.h"

const uint8_t PINS[] = {5, 6, 7};  // CH1, CH2, CH3
gti::PwmRx pwm_rx;

void setup() {
  pwm_rx.Begin(PINS, sizeof(PINS));
}

void loop() {
  if (pwm_rx.Read(0)) {
    uint16_t steering_us = pwm_rx.data(0).us;
  }
}
```

The full example is [examples/arduino/pwm_example](examples/arduino/pwm_example/pwm_example.ino).

| Call | Purpose |
|------|---------|
| `Begin(pins, num_pins)` | Starts measuring on the given GPIOs; input 0 is `pins[0]`. Returns false if `num_pins` is 0 or more than `MAX_INPUTS` (8). Call it once. |
| `Read(input)` | Returns true if a new pulse came in on this input since the last call. |
| `data(input)` | The latest pulse: `us` (0 until the first one) and `count`, the number of good pulses so far. Watch `count` yourself instead of calling `Read()` if you prefer. |
| `method()` | `"MCPWM capture"`, `"GPIO interrupt"` or `"not started"`, for a boot log or status page. |
| `num_inputs()` | How many inputs `Begin()` started. |

Pulses outside 800..2200 µs (`PwmRx::VALID_MIN_US` / `VALID_MAX_US`) are thrown away as glitches. The library gives the raw pulses; filtering is up to you. What works well on a car: a median of the last three pulses (throws out a lone glitch), a neutral learned from the first half second after power-up (within 100 µs of 1500, otherwise 1500), and a small deadband around it.

### Signal loss

PWM receivers either stop sending pulses or send their failsafe positions when they lose the transmitter. Track the time since `Read()` last returned true for an input, as the example does.

## MCPWM capture details

- Each MCPWM group has one capture timer with 3 channels. Inputs fill group 0 first, then group 1, so the ESP32 and ESP32-S3 (2 groups) can capture 6 inputs and the ESP32-C6 (1 group) 3. With more inputs than that, all inputs use GPIO interrupts.
- If any part of the capture setup fails, everything it made is taken down again and all inputs use GPIO interrupts. `method()` says which one is in use.
- ESP-IDF 6's capture driver has no pull-up/pull-down flags, so the pins are set to pull-down only with `gpio_set_pull_mode()` after the channel is made. This also turns off the pull-up some pins have after reset (GPIO44/RX on the ESP32-S3).
- The library takes the MCPWM capture timers it needs, so don't use those MCPWM groups' capture units for anything else.

## Tests

The tests run on a PC with a fake capture driver and fake pins (`test/core`). They cover pulse widths, lost edges, the pull-downs and the fallback to GPIO interrupts.

```
cd test
g++ -std=c++11 -Wall -Wextra -DESP32 -Icore -I../src ../src/rc_pwm_decoder.cpp test_rc_pwm.cc -o test_rc_pwm
./test_rc_pwm
```

GitHub Actions runs these tests and builds the example for an ESP32-S3 and an ESP32-C3 on every push.

## Licence

MIT, see [LICENSE](LICENSE).
