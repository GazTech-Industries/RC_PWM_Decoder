/*
* Gaz Tech Industries
* RC PWM receiver decoder for ESP32
*
* Every input gets both edges. A rising edge stores its time; the falling
* edge that follows gives the pulse width. Times are in timer ticks: the
* MCPWM capture timer's (80 MHz by default) or esp_timer's microseconds.
* The subtraction is unsigned, so a timer wrap between the edges is fine.
*/

#include "rc_pwm_decoder.h"  // NOLINT

#include <esp_timer.h>
#include <soc/soc_caps.h>
#include <soc/gpio_reg.h>
#include <driver/gpio.h>
#include <esp_idf_version.h>

/* Hardware capture uses whichever MCPWM driver this ESP-IDF has: the capture
 * driver that came with ESP-IDF 5 (Arduino core 3.x), or the older MCPWM
 * driver on ESP-IDF 4.x (Arduino core 2.x). The two can't be mixed in one
 * build. Chips without MCPWM use GPIO interrupts. */
#if SOC_MCPWM_SUPPORTED && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
#define GTI_PWM_HW_CAPTURE 1
#define GTI_PWM_CAPTURE_IDF4 0
#include <driver/mcpwm_cap.h>
#elif SOC_MCPWM_SUPPORTED
#define GTI_PWM_HW_CAPTURE 1
#define GTI_PWM_CAPTURE_IDF4 1
#include <driver/mcpwm.h>
#else
#define GTI_PWM_HW_CAPTURE 0
#define GTI_PWM_CAPTURE_IDF4 0
#endif

namespace gti {
namespace {

using Input = PwmRx::Input;

/* One edge on one input, with the time it happened */
void IRAM_ATTR OnEdge(Input *in, bool rising, uint32_t ticks) {
  if (rising) {
    in->rise_ticks = ticks;
    in->high = true;
    return;
  }
  if (!in->high) return;  /* a falling edge without its rising edge */
  in->high = false;
  const uint32_t us = (ticks - in->rise_ticks) / in->ticks_per_us;
  if (us >= PwmRx::VALID_MIN_US && us <= PwmRx::VALID_MAX_US) {
    in->us = uint16_t(us);
    in->count = in->count + 1;
  }
}

#if GTI_PWM_HW_CAPTURE && GTI_PWM_CAPTURE_IDF4
bool IRAM_ATTR OnCapture(mcpwm_unit_t, mcpwm_capture_channel_id_t,
                         const cap_event_data_t *e, void *ctx) {
  OnEdge(static_cast<Input *>(ctx), e->cap_edge == MCPWM_POS_EDGE,
         e->cap_value);
  return false;
}
#elif GTI_PWM_HW_CAPTURE
bool IRAM_ATTR OnCapture(mcpwm_cap_channel_handle_t,
                         const mcpwm_capture_event_data_t *e, void *ctx) {
  OnEdge(static_cast<Input *>(ctx), e->cap_edge == MCPWM_CAP_EDGE_POS,
         e->cap_value);
  return false;
}
#endif

#if GTI_PWM_HW_CAPTURE

/* Capture channels: each MCPWM group has one capture timer with a few
* channels (3 on current chips), so inputs fill group 0 first, then 1.
* Newer ESP-IDF versions no longer publish these counts in soc_caps.h; then
* the most any chip has is assumed, and a group or channel the chip doesn't
* have simply fails to start, which drops back to GPIO interrupts. */
#if defined(SOC_MCPWM_CAPTURE_CHANNELS_PER_TIMER)
constexpr uint8_t CHANNELS_PER_GROUP = SOC_MCPWM_CAPTURE_CHANNELS_PER_TIMER;
#else
constexpr uint8_t CHANNELS_PER_GROUP = 3;
#endif
#if defined(SOC_MCPWM_GROUPS)
constexpr uint8_t CAPTURE_GROUPS = SOC_MCPWM_GROUPS;
#else
constexpr uint8_t CAPTURE_GROUPS = 2;
#endif
constexpr uint8_t CAPTURE_CAPACITY = CAPTURE_GROUPS * CHANNELS_PER_GROUP;
#endif

void IRAM_ATTR OnPinChange(void *arg) {
  Input *in = static_cast<Input *>(arg);
  const uint32_t now = uint32_t(esp_timer_get_time());
#if defined(GPIO_IN1_REG)
  const bool level = in->pin < 32 ? (REG_READ(GPIO_IN_REG) >> in->pin) & 1
                                  : (REG_READ(GPIO_IN1_REG) >> (in->pin - 32)) & 1;
#else
  const bool level = (REG_READ(GPIO_IN_REG) >> in->pin) & 1;
#endif
  OnEdge(in, level, now);
}

}  // namespace

bool PwmRx::Begin(const uint8_t *pins, uint8_t num_pins) {
  if (num_pins == 0 || num_pins > MAX_INPUTS) return false;
  num_inputs_ = num_pins;
  for (uint8_t i = 0; i < num_inputs_; i++) inputs_[i].pin = pins[i];
#if GTI_PWM_HW_CAPTURE
  if (BeginCapture()) {
    method_ = "MCPWM capture";
    return true;
  }
  log_w("MCPWM capture failed to start, using GPIO interrupts");
#endif
  BeginInterrupts();
  method_ = "GPIO interrupt";
  return true;
}

#if GTI_PWM_HW_CAPTURE && GTI_PWM_CAPTURE_IDF4
/* ESP-IDF 4.x: the older MCPWM driver. Each unit's capture timer counts the
* APB clock (80 MHz) and starts with its first channel. Starts a channel for
* every input, or none: on any failure the channels already started are
* stopped again, so the interrupt fallback gets clean pins. */
bool PwmRx::BeginCapture() {
  if (num_inputs_ > CAPTURE_CAPACITY) return false;
  const uint32_t ticks_per_us = getApbFrequency() / 1000000;
  bool channel_enabled[MAX_INPUTS] = {};
  bool ok = ticks_per_us >= 1;

  for (uint8_t i = 0; ok && i < num_inputs_; i++) {
    const mcpwm_unit_t unit = mcpwm_unit_t(i / CHANNELS_PER_GROUP);
    const uint8_t ch = i % CHANNELS_PER_GROUP;
    ok = mcpwm_gpio_init(unit, mcpwm_io_signals_t(MCPWM_CAP_0 + ch),
                         inputs_[i].pin) == ESP_OK;
    if (!ok) break;
    gpio_pulldown_en(gpio_num_t(inputs_[i].pin));
    inputs_[i].ticks_per_us = ticks_per_us;
    mcpwm_capture_config_t cc = {};
    cc.cap_edge = MCPWM_BOTH_EDGE;
    cc.cap_prescale = 1;
    cc.capture_cb = OnCapture;
    cc.user_data = &inputs_[i];
    ok = mcpwm_capture_enable_channel(
             unit, mcpwm_capture_channel_id_t(MCPWM_SELECT_CAP0 + ch),
             &cc) == ESP_OK;
    channel_enabled[i] = ok;
  }
  if (ok) return true;

  for (uint8_t i = 0; i < num_inputs_; i++) {
    if (!channel_enabled[i]) continue;
    mcpwm_capture_disable_channel(
        mcpwm_unit_t(i / CHANNELS_PER_GROUP),
        mcpwm_capture_channel_id_t(MCPWM_SELECT_CAP0 + i % CHANNELS_PER_GROUP));
  }
  return false;
}
#elif GTI_PWM_HW_CAPTURE
/* ESP-IDF 5: the capture driver. Starts a capture channel for every input,
* or none: on any failure the parts already made are taken down again, so
* the interrupt fallback gets clean pins. */
bool PwmRx::BeginCapture() {
  if (num_inputs_ > CAPTURE_CAPACITY) return false;
  mcpwm_cap_timer_handle_t timers[CAPTURE_GROUPS] = {};
  bool timer_enabled[CAPTURE_GROUPS] = {};
  mcpwm_cap_channel_handle_t channels[MAX_INPUTS] = {};
  bool channel_enabled[MAX_INPUTS] = {};
  bool ok = true;

  for (uint8_t i = 0; ok && i < num_inputs_; i++) {
    const uint8_t group = i / CHANNELS_PER_GROUP;
    if (timers[group] == nullptr) {
      mcpwm_capture_timer_config_t tc = {};
      tc.group_id = group;
      tc.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
      tc.resolution_hz = 0;  /* the default (80 MHz on the S3) */
      uint32_t hz = 0;
      ok = mcpwm_new_capture_timer(&tc, &timers[group]) == ESP_OK &&
           mcpwm_capture_timer_get_resolution(timers[group], &hz) == ESP_OK &&
           hz >= 1000000;
      if (!ok) break;
      for (uint8_t j = group * CHANNELS_PER_GROUP;
           j < num_inputs_ && j < (group + 1) * CHANNELS_PER_GROUP; j++) {
        inputs_[j].ticks_per_us = hz / 1000000;
      }
    }
    mcpwm_capture_channel_config_t cc = {};
    cc.gpio_num = inputs_[i].pin;
    cc.prescale = 1;
    cc.flags.pos_edge = 1;
    cc.flags.neg_edge = 1;
    ok = mcpwm_new_capture_channel(timers[group], &cc, &channels[i]) == ESP_OK;
    if (!ok) break;
    /* the capture driver in IDF 5.5 has no pull-up/pull-down flags */
    gpio_pulldown_en(gpio_num_t(inputs_[i].pin));
    mcpwm_capture_event_callbacks_t cbs = {};
    cbs.on_cap = OnCapture;
    ok = mcpwm_capture_channel_register_event_callbacks(channels[i], &cbs,
                                                        &inputs_[i]) == ESP_OK &&
         mcpwm_capture_channel_enable(channels[i]) == ESP_OK;
    channel_enabled[i] = ok;
  }
  for (uint8_t g = 0; ok && g < CAPTURE_GROUPS; g++) {
    if (timers[g] == nullptr) continue;
    ok = mcpwm_capture_timer_enable(timers[g]) == ESP_OK;
    timer_enabled[g] = ok;
    ok = ok && mcpwm_capture_timer_start(timers[g]) == ESP_OK;
  }
  if (ok) return true;

  for (uint8_t g = 0; g < CAPTURE_GROUPS; g++) {
    if (timer_enabled[g]) {
      mcpwm_capture_timer_stop(timers[g]);
      mcpwm_capture_timer_disable(timers[g]);
    }
  }
  for (uint8_t i = 0; i < num_inputs_; i++) {
    if (channels[i] == nullptr) continue;
    if (channel_enabled[i]) mcpwm_capture_channel_disable(channels[i]);
    mcpwm_del_capture_channel(channels[i]);
  }
  for (uint8_t g = 0; g < CAPTURE_GROUPS; g++) {
    if (timers[g] != nullptr) mcpwm_del_capture_timer(timers[g]);
  }
  return false;
}
#else
bool PwmRx::BeginCapture() {
  return false;
}
#endif

void PwmRx::BeginInterrupts() {
  for (uint8_t i = 0; i < num_inputs_; i++) {
    inputs_[i].ticks_per_us = 1;  /* esp_timer counts microseconds */
    pinMode(inputs_[i].pin, INPUT_PULLDOWN);
    attachInterruptArg(inputs_[i].pin, OnPinChange, &inputs_[i], CHANGE);
  }
}

bool PwmRx::Read(uint8_t input) {
  if (input >= num_inputs_) return false;
  const uint32_t count = inputs_[input].count;
  if (count == inputs_[input].last_read_count) return false;
  inputs_[input].last_read_count = count;
  return true;
}

PwmData PwmRx::data(uint8_t input) const {
  PwmData d = {0, 0};
  if (input >= num_inputs_) return d;
  d.count = inputs_[input].count;
  d.us = inputs_[input].us;
  return d;
}

}  // namespace gti
