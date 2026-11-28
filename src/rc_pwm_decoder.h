/*
* Gaz Tech Industries
* RC PWM receiver decoder for ESP32
*
* Measures servo pulses (the high time, about 1000 to 2000 us at 50 Hz)
* from a PWM receiver on up to MAX_INPUTS pins.
*
* On chips with an MCPWM unit (ESP32, ESP32-S3, ESP32-C6, ...) the edges are
* timestamped by the MCPWM capture hardware, so a late interrupt (Wi-Fi,
* LED updates, flash writes) can't stretch or shrink a reading: the time is
* latched when the edge happens and the interrupt only reads it later.
* Chips without one (ESP32-C3, ESP32-S2) fall back to a GPIO interrupt that
* timestamps the edge itself, which jitters more.
*
* Pulses outside VALID_MIN_US..VALID_MAX_US are thrown away as glitches.
*/

#ifndef GAZ_TECH_INDUSTRIES_RC_PWM_SRC_RC_PWM_DECODER_H_
#define GAZ_TECH_INDUSTRIES_RC_PWM_SRC_RC_PWM_DECODER_H_

#if !defined(ESP32)
#error "Gaz Tech Industries RC PWM needs an ESP32"
#endif

#include <Arduino.h>

namespace gti {

struct PwmData {
  /* The latest good pulse in microseconds (0 until the first one) */
  uint16_t us;
  /* Good pulses since Begin(); a change means a new one came in */
  uint32_t count;
};

class PwmRx {
 public:
  static constexpr uint8_t MAX_INPUTS = 8;
  static constexpr uint16_t VALID_MIN_US = 800;
  static constexpr uint16_t VALID_MAX_US = 2200;

  /* Starts measuring on the given GPIOs (input 0 is pins[0], and so on).
  * Inputs get a pull-down, so an unplugged lead reads as no signal.
  * Returns false if num_pins is 0 or more than MAX_INPUTS. Call it once. */
  bool Begin(const uint8_t *pins, uint8_t num_pins);
  /* Returns true if a new pulse came in on this input since the last
  * call. The pulse is then in data(input). */
  bool Read(uint8_t input);
  /* The latest pulse on this input and the running count. Use this instead
  * of Read() to keep track of new pulses yourself. */
  PwmData data(uint8_t input) const;
  inline uint8_t num_inputs() const {return num_inputs_;}
  /* How the pulses are measured: "MCPWM capture", "GPIO interrupt" or
  * "not started", for a boot log or status page */
  inline const char *method() const {return method_;}

  /* One input's measuring state. Public only so the interrupt handlers can
  * reach it; don't use it directly. */
  struct Input {
    uint8_t pin = 0;
    uint32_t ticks_per_us = 1;
    volatile uint32_t rise_ticks = 0;
    /* a rising edge has been seen and its falling edge hasn't */
    volatile bool high = false;
    volatile uint16_t us = 0;
    volatile uint32_t count = 0;
    uint32_t last_read_count = 0;
  };

 private:
  Input inputs_[MAX_INPUTS];
  uint8_t num_inputs_ = 0;
  const char *method_ = "not started";

  bool BeginCapture();
  void BeginInterrupts();
};

}  // namespace gti

#endif  // GAZ_TECH_INDUSTRIES_RC_PWM_SRC_RC_PWM_DECODER_H_
