/*
* Gaz Tech Industries
* RC PWM receiver decoder - example
*
* Wiring (ESP32):
*   Receiver CH1 signal -> 1k resistor -> PWM_PINS[0]
*   Receiver CH2 signal -> 1k resistor -> PWM_PINS[1]
*   Receiver CH3 signal -> 1k resistor -> PWM_PINS[2]
*   Receiver ground     -> ESP32 GND
* ESP32 pins are 3.3 V only. Most receivers' signal pins are 3.3 V, but
* check yours; if it is above 3.3 V, use a divider or level shifter.
*/

#include "rc_pwm_decoder.h"

/* Any free GPIOs */
const uint8_t PWM_PINS[] = {5, 6, 7};
constexpr uint8_t NUM_PINS = sizeof(PWM_PINS);
gti::PwmRx pwm_rx;
uint32_t last_pulse_ms[NUM_PINS] = {};
uint32_t last_print_ms = 0;

void setup() {
  /* Serial to display data */
  Serial.begin(115200);
  pwm_rx.Begin(PWM_PINS, NUM_PINS);
  Serial.printf("PWM inputs measured by %s\n", pwm_rx.method());
}

void loop() {
  for (uint8_t i = 0; i < NUM_PINS; i++) {
    if (pwm_rx.Read(i)) last_pulse_ms[i] = millis();
  }
  /* 10 Hz is plenty to watch */
  if (millis() - last_print_ms >= 100) {
    last_print_ms = millis();
    for (uint8_t i = 0; i < NUM_PINS; i++) {
      if (millis() - last_pulse_ms[i] > 100) {
        Serial.print("----");
      } else {
        Serial.print(pwm_rx.data(i).us);
      }
      Serial.print("\t");
    }
    Serial.println();
  }
}
