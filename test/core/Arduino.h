/*
* Minimal stand-in for the parts of the ESP32 Arduino core and ESP-IDF the
* decoder uses, so rc_pwm_decoder.cpp can be built and tested on a PC. Not
* used in Arduino builds. The other headers in core/ just include this one.
*
* The capture driver and gpio functions behave as in ESP-IDF 6.1: making a
* capture channel leaves the pin's pull-up and pull-down as they were.
*/

#ifndef GAZ_TECH_INDUSTRIES_RC_PWM_TEST_CORE_ARDUINO_H_
#define GAZ_TECH_INDUSTRIES_RC_PWM_TEST_CORE_ARDUINO_H_

#include <stddef.h>
#include <stdint.h>

#define IRAM_ATTR
#define log_w(...) do {} while (0)

/* Pins */
struct FakePad {
  bool pull_up, pull_down, level;
  void (*isr)(void *);
  void *arg;
};
inline FakePad &Pad(int pin) {
  static FakePad pads[49] = {};
  return pads[pin];
}
#define INPUT_PULLDOWN 0x09
#define CHANGE 3
inline void pinMode(uint8_t pin, uint8_t) {
  Pad(pin).pull_up = false;
  Pad(pin).pull_down = true;
}
inline void attachInterruptArg(uint8_t pin, void (*isr)(void *), void *arg, int) {
  Pad(pin).isr = isr;
  Pad(pin).arg = arg;
}
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
typedef int gpio_num_t;
enum gpio_pull_mode_t {GPIO_PULLUP_ONLY, GPIO_PULLDOWN_ONLY};
inline esp_err_t gpio_pulldown_en(gpio_num_t pin) {
  Pad(pin).pull_down = true;
  return ESP_OK;
}
inline esp_err_t gpio_set_pull_mode(gpio_num_t pin, gpio_pull_mode_t mode) {
  Pad(pin).pull_up = mode == GPIO_PULLUP_ONLY;
  Pad(pin).pull_down = mode == GPIO_PULLDOWN_ONLY;
  return ESP_OK;
}
#define GPIO_IN_REG 0
#define GPIO_IN1_REG 1
inline uint32_t REG_READ(int reg) {
  uint32_t v = 0;
  for (int i = 0; i < 32 && reg * 32 + i < 49; i++) {
    if (Pad(reg * 32 + i).level) v |= uint32_t(1) << i;
  }
  return v;
}

/* Time */
inline int64_t &FakeMicros() {
  static int64_t t = 0;
  return t;
}
inline int64_t esp_timer_get_time() {return FakeMicros();}

/* MCPWM capture: 2 groups with 3 channels each, as on the ESP32-S3 */
#define SOC_MCPWM_SUPPORTED 1
struct FakeChannel;
struct FakeTimer {
  bool used, enabled, running;
  int channels;
};
typedef FakeTimer *mcpwm_cap_timer_handle_t;
typedef FakeChannel *mcpwm_cap_channel_handle_t;
enum mcpwm_capture_edge_t {MCPWM_CAP_EDGE_POS, MCPWM_CAP_EDGE_NEG};
struct mcpwm_capture_event_data_t {
  uint32_t cap_value;
  mcpwm_capture_edge_t cap_edge;
};
struct mcpwm_capture_event_callbacks_t {
  bool (*on_cap)(mcpwm_cap_channel_handle_t, const mcpwm_capture_event_data_t *,
                 void *);
};
struct FakeChannel {
  bool used, enabled;
  int gpio;
  FakeTimer *timer;
  mcpwm_capture_event_callbacks_t cbs;
  void *ctx;
};
#define MCPWM_CAPTURE_CLK_SRC_DEFAULT 0
struct mcpwm_capture_timer_config_t {
  int group_id, clk_src;
  uint32_t resolution_hz;
};
struct mcpwm_capture_channel_config_t {
  int gpio_num;
  uint32_t prescale;
  struct {uint32_t pos_edge, neg_edge;} flags;
};
constexpr uint32_t FAKE_CAPTURE_HZ = 80000000;
inline FakeTimer *FakeTimers() {
  static FakeTimer t[2] = {};
  return t;
}
inline FakeChannel *FakeChannels() {
  static FakeChannel c[6] = {};
  return c;
}
/* A test sets this to the GPIO whose channel must fail to start */
inline int &FailOnGpio() {
  static int g = -1;
  return g;
}
inline esp_err_t mcpwm_new_capture_timer(const mcpwm_capture_timer_config_t *c,
                                         mcpwm_cap_timer_handle_t *out) {
  FakeTimer *t = &FakeTimers()[c->group_id];
  if (c->group_id > 1 || t->used) return ESP_FAIL;
  t->used = true;
  *out = t;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_timer_get_resolution(mcpwm_cap_timer_handle_t,
                                                    uint32_t *hz) {
  *hz = FAKE_CAPTURE_HZ;
  return ESP_OK;
}
inline esp_err_t mcpwm_new_capture_channel(mcpwm_cap_timer_handle_t t,
                                           const mcpwm_capture_channel_config_t *c,
                                           mcpwm_cap_channel_handle_t *out) {
  if (c->gpio_num == FailOnGpio() || t->channels == 3) return ESP_FAIL;
  for (int i = 0; i < 6; i++) {
    FakeChannel *ch = &FakeChannels()[i];
    if (ch->used) continue;
    ch->used = true;
    ch->enabled = false;
    ch->gpio = c->gpio_num;
    ch->timer = t;
    t->channels++;
    *out = ch;
    return ESP_OK;
  }
  return ESP_FAIL;
}
inline esp_err_t mcpwm_capture_channel_register_event_callbacks(
    mcpwm_cap_channel_handle_t c, const mcpwm_capture_event_callbacks_t *cbs,
    void *ctx) {
  c->cbs = *cbs;
  c->ctx = ctx;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_channel_enable(mcpwm_cap_channel_handle_t c) {
  c->enabled = true;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_channel_disable(mcpwm_cap_channel_handle_t c) {
  c->enabled = false;
  return ESP_OK;
}
inline esp_err_t mcpwm_del_capture_channel(mcpwm_cap_channel_handle_t c) {
  if (c->enabled) return ESP_FAIL;
  c->used = false;
  c->timer->channels--;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_timer_enable(mcpwm_cap_timer_handle_t t) {
  t->enabled = true;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_timer_start(mcpwm_cap_timer_handle_t t) {
  t->running = true;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_timer_stop(mcpwm_cap_timer_handle_t t) {
  t->running = false;
  return ESP_OK;
}
inline esp_err_t mcpwm_capture_timer_disable(mcpwm_cap_timer_handle_t t) {
  t->enabled = false;
  return ESP_OK;
}
inline esp_err_t mcpwm_del_capture_timer(mcpwm_cap_timer_handle_t t) {
  if (t->enabled || t->channels > 0) return ESP_FAIL;
  t->used = false;
  return ESP_OK;
}

#endif  // GAZ_TECH_INDUSTRIES_RC_PWM_TEST_CORE_ARDUINO_H_
