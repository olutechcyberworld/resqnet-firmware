#include "task_sos.h"
#include "config.h"
#include "types.h"
#include "globals.h"
#include "firebase_ops.h"

// Per spec §6.3/§15.4 — interrupt-driven, near-idle. Highest priority
// task in the system; must preempt everything without exception.
//
// DIAGNOSTIC LOGGING ADDED THIS SESSION — real gap, not a code fix:
// previously the ONLY Serial output anywhere in this task fired after a
// full CONFIRMED hold. A press that started but released early (or a
// press that never registered at all — dead button, bad wiring, ISR
// never firing) produced ZERO log output, indistinguishable from each
// other and from "nothing happened." This made it impossible to tell,
// from serial output alone, whether: the ISR fired at all, the task
// woke, debounce passed, the hold timer started, or the button was
// simply released too early. Every stage now logs, so a real bench test
// will show exactly where in the pipeline a press stopped mattering.

void IRAM_ATTR sosISR() {
    // ISR stays minimal by design — no Serial calls here. Serial I/O
    // from an ISR context is unsafe on ESP32 and can crash the device;
    // all visibility happens in the task after it wakes, below.
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(sosTaskHandle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void sosTaskFn(void* param) {
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // sleep until ISR fires

        Serial.println("[SOS] Interrupt received — button press detected, debouncing...");

        vTaskDelay(pdMS_TO_TICKS(50)); // debounce — TODO: measure real bounce
                                        // characteristics on the actual button,
                                        // per spec §20 deferred values

        xSemaphoreTake(configMutex, portMAX_DELAY);
        int holdMs = g_config.sosHoldDuration * 1000;
        xSemaphoreGive(configMutex);

        Serial.printf("[SOS] Confirming hold — requires %dms sustained press...\n", holdMs);

        unsigned long pressStart = millis();
        bool held = true;
        while (millis() - pressStart < (unsigned long)holdMs) {
            if (digitalRead(PIN_SOS) == HIGH) { // released early — active LOW button
                held = false;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (!held) {
            unsigned long heldFor = millis() - pressStart;
            Serial.printf("[SOS] Released early after %lums — not a confirmed press, ignoring.\n", heldFor);
            continue; // false press, go back to sleep
        }

        Serial.println("[SOS] Confirmed hold — firing Manual SOS alert.");

        AlertEvent evt;
        strlcpy(evt.type, "Manual SOS", sizeof(evt.type));
        strlcpy(evt.severity, "critical", sizeof(evt.severity));
        evt.timestamp = getUnixTimeMs(); // real time once synced; near-zero epoch if not yet synced
        evt.reading = g_lastSensorReading; // last cached reading from Sense task

        xSemaphoreTake(gpsMutex, portMAX_DELAY);
        evt.latitude = g_gpsFix.latitude;
        evt.longitude = g_gpsFix.longitude;
        evt.gpsValid = g_gpsFix.valid;
        xSemaphoreGive(gpsMutex);

        g_alertActive = true;

        xQueueSend(alertQueue_Actuator, &evt, pdMS_TO_TICKS(100));
        xQueueSend(alertQueue_Comms, &evt, pdMS_TO_TICKS(100));
    }
}