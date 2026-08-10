#include "task_actuator.h"
#include "config.h"
#include "types.h"
#include "globals.h"
#include <esp_task_wdt.h>

// Sole owner of GPIO4 (buzzer), GPIO5/25/33 (RGB LED channels), GPIO18
// (motor) — per spec §6.3/§8. No other task ever writes these pins.
//
// HARDWARE CHANGE: classic 3-pin common-cathode RGB LED, not the
// original single-wire WS2812 addressable part — driven with plain
// digitalWrite per channel, no FastLED dependency needed. Each color
// channel is an independent LED die sharing one ground pin: driving two
// channels HIGH simultaneously produces a mixed color (e.g. red+blue =
// magenta) — this is a hardware property, available if needed, but the
// severity states below deliberately use pure single-channel colors
// only (no blending in the current design).

void initActuators() {
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
    pinMode(PIN_VIBRATION, OUTPUT);
    digitalWrite(PIN_VIBRATION, LOW);

    pinMode(PIN_LED_R, OUTPUT);
    pinMode(PIN_LED_G, OUTPUT);
    pinMode(PIN_LED_B, OUTPUT);
    digitalWrite(PIN_LED_R, LOW);
    digitalWrite(PIN_LED_G, LOW);
    digitalWrite(PIN_LED_B, LOW);
}

static void setLED(bool r, bool g, bool b) {
    digitalWrite(PIN_LED_R, r ? HIGH : LOW);
    digitalWrite(PIN_LED_G, g ? HIGH : LOW);
    digitalWrite(PIN_LED_B, b ? HIGH : LOW);
}

static void activateCritical() {
    setLED(true, false, false); // solid red
    digitalWrite(PIN_BUZZER, HIGH);
    digitalWrite(PIN_VIBRATION, HIGH);
}

static void activateWarning() {
    for (int i = 0; i < 5; i++) {
        setLED(true, false, false);
        digitalWrite(PIN_BUZZER, HIGH);
        vTaskDelay(pdMS_TO_TICKS(300));
        setLED(false, false, false);
        digitalWrite(PIN_BUZZER, LOW);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    digitalWrite(PIN_VIBRATION, HIGH);
    vTaskDelay(pdMS_TO_TICKS(500));
    digitalWrite(PIN_VIBRATION, LOW);
}

void actuatorTaskFn(void* param) {
    esp_task_wdt_add(NULL); // self-subscribe — see resqnet_firmware.ino setup() for why
    AlertEvent evt;
    while (true) {
        esp_task_wdt_reset(); // subscribed to TWDT — see resqnet_firmware.ino setup()

        if (xQueueReceive(alertQueue_Actuator, &evt, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (strcmp(evt.severity, "critical") == 0) {
                activateCritical();
            } else if (strcmp(evt.severity, "warning") == 0) {
                activateWarning();
            }
            // "info" severity: no buzzer, no vibration, LED behavior
            // deliberately left at implementer's discretion per spec §3.3
            // — currently no visual change for info-level events.
        } else if (!g_alertActive) {
            // No alert in flight — idle state per Architecture Record §8.
            if (g_commsTransmitting) {
                setLED(false, false, true); // solid blue: sending to Firebase
            } else {
                setLED(false, true, false); // solid green: normal
            }
            digitalWrite(PIN_BUZZER, LOW);
            digitalWrite(PIN_VIBRATION, LOW);
        }
    }
}