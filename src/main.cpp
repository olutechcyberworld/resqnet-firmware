/*
 * ResQNet Firmware — Phase C, Phase 7 scaffold
 * -------------------------------------------------------------------------
 * FreeRTOS task architecture per Phase C Implementation Spec + Architecture
 * Record, with two deliberate, documented deviations earned during
 * today's hardware bring-up:
 *
 *   1. GPS task is stubbed (always no-fix). The NEO-6M showed zero UART
 *      toggle activity in isolation testing — a different, more
 *      fundamental symptom than "no satellite fix," which is what the
 *      vendor's "test outdoors" advice addresses. ESP32 side (GPIO16/17,
 *      UART2) was independently proven fully healthy via hardware
 *      loopback test. See task_gps.cpp for the full record. System
 *      already degrades gracefully per spec — this just keeps that path
 *      active until the module is confirmed via standalone USB-TTL test.
 *
 *   2. Comms task uses raw AT commands instead of Firebase-ESP-Client +
 *      TinyGsm. That combination was tested exhaustively — correct
 *      credentials verified byte-for-byte, correct setGSMClient() call
 *      order tried both ways, system clock synced from the network to
 *      rule out JWT timing — and failed identically every time with a
 *      generic, unhelpful error. A separate real bug (SIM800L's onboard
 *      DNS resolver failing on hostnames beyond ~15-50 chars, confirmed
 *      via direct AT+CDNSGIP testing) was also found and fixed with a
 *      short-hostname database instance, but raw AT had already proven
 *      completely reliable by then. See firebase_ops.h for details.
 *
 * Do NOT use a superloop pattern (per spec §1.1) — SIM800L AT exchanges
 * block for seconds; sharing that context with alert actuation would
 * defeat the device's core safety purpose. loop() is intentionally
 * near-empty.
 * -------------------------------------------------------------------------
 */

#include <Arduino.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "types.h"
#include "globals.h"
#include "nvs_config.h"
#include "firebase_ops.h"
#include "task_sense.h"
#include "task_decision.h"
#include "task_actuator.h"
#include "task_gps.h"
#include "task_comms.h"
#include "task_sos.h"

// ---------------------------------------------------------------------
// Global handle definitions (declared extern in globals.h)
// ---------------------------------------------------------------------
QueueHandle_t sensorQueue;
QueueHandle_t alertQueue_Actuator;
QueueHandle_t alertQueue_Comms;

SemaphoreHandle_t gpsMutex;
SemaphoreHandle_t configMutex;

volatile bool g_alertActive = false;
volatile bool g_commsTransmitting = false;
volatile bool g_mq2Valid = false;

GpsFix g_gpsFix = {0.0, 0.0, false, 0};
Config g_config;
SensorReading g_lastSensorReading = {0};

String g_deviceId;

TaskHandle_t sosTaskHandle;
static TaskHandle_t actuatorTaskHandle;
static TaskHandle_t decisionTaskHandle;
static TaskHandle_t senseTaskHandle;
static TaskHandle_t gpsTaskHandle;
static TaskHandle_t commsTaskHandle;

#define WDT_TIMEOUT_S 10 // TODO: measure real peak Sense+Decision cycle time
                          // and set this properly, per spec §20 deferred values

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== ResQNet Firmware Boot ===");

    // 1. GPIO init (actuators, SOS button, SIM RST idle state)
    initActuators();
    pinMode(PIN_SOS, INPUT_PULLUP);

    // 2. MAC address -> device ID (Wi-Fi used only to read the MAC,
    //    never for actual connectivity — GPRS is the sole transport)
    g_deviceId = getDeviceId();
    Serial.println("Device ID: " + g_deviceId);

    // 3. Sensor init (I2C bus, sole owner = Sense task from here on)
    initSensors();

    // 4. NVS config load (falls back to defaults; Comms task fetches
    //    from Firebase on first connect if NVS was empty)
    g_config = loadConfigFromNVS();

    // 5. Queues
    sensorQueue = xQueueCreate(1, sizeof(SensorReading));
    alertQueue_Actuator = xQueueCreate(4, sizeof(AlertEvent));
    alertQueue_Comms = xQueueCreate(4, sizeof(AlertEvent));

    // 6. Mutexes
    gpsMutex = xSemaphoreCreateMutex();
    configMutex = xSemaphoreCreateMutex();

    // 7. SOS interrupt (ISR only notifies the task, per spec §6, no logic in the ISR)
    // attachInterrupt(digitalPinToInterrupt(PIN_SOS), sosISR, FALLING);

    // 8. Watchdog init — MUST happen before any task is created, not
    //    after. Several tasks (Actuator=4, Decision=3, Sense=3) have
    //    higher priority than setup() itself (default priority 1), so
    //    the instant xTaskCreatePinnedToCore() creates one, FreeRTOS
    //    preempts and runs it immediately — including its first
    //    esp_task_wdt_reset() call. If that happens before this task's
    //    watchdog subscription exists, it fails with "task not found".
    //    Confirmed exactly this way on a real integration run: the error
    //    appeared before "Setup complete" ever printed. Each task now
    //    self-subscribes via esp_task_wdt_add(NULL) as its own first
    //    line (see task_sense.cpp etc.), which only works correctly if
    //    the TWDT itself is already initialized by the time any task
    //    could possibly start running — hence doing this here, first.
    //
    // ESP-IDF 5.x / Arduino-ESP32 3.x also changed the init API itself
    // (config struct instead of (timeout, panic)) and auto-initializes
    // the TWDT before setup() runs at all — both confirmed against
    // Espressif's esp_task_wdt.h and real community reports.
    esp_task_wdt_deinit();
    esp_task_wdt_config_t wdtConfig = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_task_wdt_init(&wdtConfig);

    // 9. Create tasks — priorities and core assignment per spec §6.1.
    //    SOS/Actuator/Decision/Sense on Core 1 (safety-critical, isolated
    //    from Comms' blocking behavior). GPS/Comms on Core 0.
    //    Actuator, Decision, Sense, GPS each self-subscribe to the
    //    watchdog as the first line of their own task function. SOS and
    //    Comms deliberately do not — SOS blocks indefinitely on its
    //    notification wait (correct, intended behavior, not a hang,
    //    same reasoning the spec already applies to Comms' legitimate
    //    multi-second modem blocking).
    xTaskCreatePinnedToCore(sosTaskFn,      "SOS",      2048, NULL, 5, &sosTaskHandle,      1);
    xTaskCreatePinnedToCore(actuatorTaskFn, "Actuator", 2048, NULL, 4, &actuatorTaskHandle, 1);
    xTaskCreatePinnedToCore(decisionTaskFn, "Decision", 4096, NULL, 3, &decisionTaskHandle, 1);
    xTaskCreatePinnedToCore(senseTaskFn,    "Sense",    4096, NULL, 3, &senseTaskHandle,    1);
    xTaskCreatePinnedToCore(gpsTaskFn,      "GPS",      3072, NULL, 2, &gpsTaskHandle,      0);
    xTaskCreatePinnedToCore(commsTaskFn,    "Comms",    8192, NULL, 1, &commsTaskHandle,    0);

    attachInterrupt(digitalPinToInterrupt(PIN_SOS), sosISR, FALLING);   // ← moved here, sosTaskHandle now guaranteed valid

    Serial.println("=== Setup complete, scheduler taking over ===\n");
}

void loop() {
    // Intentionally near-empty per spec §1.1/§14.3 — all real work
    // happens in tasks. This delay just yields to the scheduler; no
    // watchdog feed needed here since loop()/setup() aren't subscribed.
    vTaskDelay(pdMS_TO_TICKS(1000));
}
