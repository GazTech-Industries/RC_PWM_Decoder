/*
* Host tests for rc_pwm_decoder.cpp, using the fake capture driver and pins
* in core/ (no ESP32 needed):
*   cd test
*   g++ -std=c++11 -Wall -Wextra -DESP32 -Icore -I../src ../src/rc_pwm_decoder.cpp test_rc_pwm.cc -o test_rc_pwm
*   ./test_rc_pwm
*/

#include <cstdio>
#include <cstring>
#include "rc_pwm_decoder.h"

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { \
  std::printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

/* Pins as they are after reset. On the ESP32-S3, GPIO44 (U0RXD, "RX") comes
* out of reset with its pull-up on. */
static void Reset() {
  for (int i = 0; i < 49; i++) Pad(i) = FakePad();
  Pad(44).pull_up = true;
  std::memset(FakeTimers(), 0, 2 * sizeof(FakeTimer));
  std::memset(static_cast<void *>(FakeChannels()), 0, 6 * sizeof(FakeChannel));
  FailOnGpio() = -1;
}

/* The capture interrupt on a pin, with the time the hardware latched */
static void Edge(int pin, bool rising, uint32_t ticks) {
  for (int i = 0; i < 6; i++) {
    FakeChannel *c = &FakeChannels()[i];
    if (!c->used || !c->enabled || !c->timer->running || c->gpio != pin) continue;
    mcpwm_capture_event_data_t e;
    e.cap_value = ticks;
    e.cap_edge = rising ? MCPWM_CAP_EDGE_POS : MCPWM_CAP_EDGE_NEG;
    c->cbs.on_cap(c, &e, c->ctx);
  }
}

/* A pin change seen by the GPIO interrupt fallback */
static void Level(int pin, bool level, int64_t us) {
  FakeMicros() = us;
  Pad(pin).level = level;
  if (Pad(pin).isr) Pad(pin).isr(Pad(pin).arg);
}

int main() {
  const uint32_t T = FAKE_CAPTURE_HZ / 1000000;  /* ticks per us */

  /* Every input ends up with only its pull-down, whatever it had before, so
  * an unplugged lead reads as no signal. With the pull-up left on as well the
  * pin would float at about half the supply. Checked for hardware capture
  * and for the interrupt fallback. */
  for (int fallback = 0; fallback < 2; fallback++) {
    Reset();
    const uint8_t pins[] = {44, 5};
    if (fallback) FailOnGpio() = 5;
    gti::PwmRx rx;
    CHECK(rx.Begin(pins, 2));
    CHECK(!std::strcmp(rx.method(), fallback ? "GPIO interrupt" : "MCPWM capture"));
    for (int i = 0; i < 2; i++) {
      CHECK(Pad(pins[i]).pull_down);
      CHECK(!Pad(pins[i]).pull_up);
    }
  }

  /* Pulse widths by hardware capture */
  {
    Reset();
    const uint8_t pins[] = {5, 6, 7, 8};
    gti::PwmRx rx;
    CHECK(!rx.Begin(pins, 0));
    CHECK(!rx.Begin(pins, 9));
    CHECK(rx.Begin(pins, 4));  /* needs both MCPWM groups */
    CHECK(!rx.Read(0));
    CHECK(!rx.Read(9));
    Edge(8, true, 1000);
    Edge(8, false, 1000 + 1520 * T);
    CHECK(!rx.Read(0));
    CHECK(rx.Read(3));
    CHECK(!rx.Read(3));
    CHECK(rx.data(3).us == 1520);
    /* the timer wraps between the edges */
    Edge(5, true, 0xFFFFFF00u);
    Edge(5, false, 0xFFFFFF00u + 1100 * T);
    CHECK(rx.Read(0));
    CHECK(rx.data(0).us == 1100);
    /* the limits */
    const int widths[] = {799, 800, 2200, 2201};
    for (int i = 0; i < 4; i++) {
      Edge(6, true, 5000);
      Edge(6, false, 5000 + uint32_t(widths[i]) * T);
      CHECK(rx.Read(1) == (i == 1 || i == 2));
    }
    /* A long hold-up (a flash write) loses edges, because the hardware only
    * keeps the last one. Neither a lost rising nor a lost falling edge may
    * give a pulse; the next whole pulse is right. */
    Edge(7, false, 100000 * T);
    CHECK(!rx.Read(2));
    Edge(7, true, 120000 * T);
    Edge(7, true, 140000 * T);
    Edge(7, false, 141500 * T);
    CHECK(rx.Read(2));
    CHECK(rx.data(2).us == 1500);
    CHECK(rx.data(2).count == 1);
    Edge(7, true, 160000 * T);
    Edge(7, false, 181500 * T);
    CHECK(!rx.Read(2));
  }

  /* A channel that fails to start: everything is taken down and all inputs
  * use GPIO interrupts */
  {
    Reset();
    FailOnGpio() = 40;
    const uint8_t pins[] = {5, 6, 7, 40};
    gti::PwmRx rx;
    CHECK(rx.Begin(pins, 4));
    CHECK(!std::strcmp(rx.method(), "GPIO interrupt"));
    for (int i = 0; i < 6; i++) CHECK(!FakeChannels()[i].used);
    for (int i = 0; i < 2; i++) CHECK(!FakeTimers()[i].used);
    Level(40, true, 10000);
    Level(40, false, 11750);
    CHECK(rx.Read(3));
    CHECK(rx.data(3).us == 1750);
  }

  /* More inputs than there are capture channels */
  {
    Reset();
    const uint8_t pins[] = {1, 2, 3, 4, 5, 6, 7};
    gti::PwmRx rx;
    CHECK(rx.Begin(pins, 7));
    CHECK(!std::strcmp(rx.method(), "GPIO interrupt"));
  }

  if (failures == 0) std::printf("All RC PWM tests passed\n");
  return failures == 0 ? 0 : 1;
}
