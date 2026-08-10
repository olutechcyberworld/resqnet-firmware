#include "task_comms.h"
#include "config.h"
#include "types.h"
#include "globals.h"
#include "firebase_ops.h"
#include "nvs_config.h"

// Comms task — owns SIM800L UART exclusively. Lowest priority (most
// readily preempted, since it's the only task with legitimate
// multi-second blocking, per spec §6.2/Architecture Record §3).
//
// Built entirely on raw AT commands (firebase_ops.cpp), not
// Firebase-ESP-Client. See firebase_ops.h header comment for the full
// reasoning — that library's GSM integration was tested exhaustively
// (correct credentials, correct call order, synced clock) and failed
// identically every time on this hardware.

static HardwareSerial sim800(1);
static bool pendingReset = false;

static void handleResetConfig(const String& deviceId) {
    bool resetFlag = false;
    if (!checkResetConfig(deviceId, resetFlag)) return; // network hiccup, try again next cycle
    if (!resetFlag) return;

    Serial.println("[Comms] resetConfig=true detected.");
    clearResetConfig(deviceId); // acknowledge immediately, prevents repeat triggers

    if (g_alertActive) {
        Serial.println("[Comms] Alert active — deferring reset (pendingReset=true).");
        pendingReset = true;
        return;
    }

    Serial.println("[Comms] No active alert — applying reset now.");
    eraseNVS();
    Config fresh;
    if (fetchConfigFromFirebase(deviceId, fresh)) {
        saveConfigToNVS(fresh);
        xSemaphoreTake(configMutex, portMAX_DELAY);
        g_config = fresh;
        xSemaphoreGive(configMutex);
        Serial.println("[Comms] Config refreshed from Firebase.");
    } else {
        Serial.println("[Comms] Fetch failed after reset — keeping prior in-memory config.");
    }
    pendingReset = false;
}

static void handleAlert(const AlertEvent& evt) {
    g_commsTransmitting = true;
    Serial.printf("[Comms] Handling alert: %s\n", evt.type);

    // High-priority work first: SMS to all non-empty contacts, then the
    // Firebase alert write — per spec §9/§15.2, both fire from the same
    // trigger, SMS does not block on the Firebase write succeeding.
    xSemaphoreTake(configMutex, portMAX_DELAY);
    Config cfg = g_config;
    xSemaphoreGive(configMutex);

    String locationLine = evt.gpsValid
        ? "Location: https://maps.google.com/?q=" + String(evt.latitude, 6) + "," + String(evt.longitude, 6)
        : "Location: GPS: No fix";

    String smsBody = "ALERT: " + String(evt.type) + "\n" +
                      "HR:" + String(evt.reading.heartRate) + "bpm | SpO2:" + String(evt.reading.spo2) +
                      "% | Temp:" + String(evt.reading.temperature, 1) + "C | Gas:" + String(evt.reading.gasLevel) + "\n" +
                      locationLine;

    if (strlen(cfg.contact1) > 0) sendSms(cfg.contact1, smsBody);
    if (strlen(cfg.contact2) > 0) sendSms(cfg.contact2, smsBody);
    if (strlen(cfg.contact3) > 0) sendSms(cfg.contact3, smsBody);

    pushAlert(evt, g_deviceId);

    g_commsTransmitting = false;
}

void commsTaskFn(void* param) {
    firebaseOpsInit(&sim800);
    sim800.begin(9600, SERIAL_8N1, PIN_SIM_RX, PIN_SIM_TX);
    pinMode(PIN_SIM_RST, OUTPUT);
    digitalWrite(PIN_SIM_RST, HIGH);

    Serial.println("[Comms] Waiting for SIM800L power-on boot...");
    vTaskDelay(pdMS_TO_TICKS(3000));

    // Time sync — before any Firebase writes, so live/lastUpdated and
    // alert timestamps are meaningful from the first write onward. Only
    // needs network registration (not an open GPRS bearer), and retries
    // a few times since the network may not have sent NITZ time
    // immediately after registration.
    bool timeOk = false;
    for (int attempt = 1; attempt <= 3 && !timeOk; attempt++) {
        timeOk = syncTimeFromNetwork();
        if (!timeOk) {
            Serial.printf("[Comms] Time sync attempt %d/3 failed, retrying...\n", attempt);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    if (!timeOk) {
        Serial.println("[Comms] Time sync did not succeed after 3 attempts.");
        Serial.println("[Comms] Continuing anyway — timestamps will be near-zero");
        Serial.println("[Comms] until a later cycle successfully syncs. Not fatal,");
        Serial.println("[Comms] but Alert History dates will look wrong until then.");
    }

    // Initial device-online announcement + first config fetch if NVS was empty.
    g_commsTransmitting = true;
    bool onlineOk = setDeviceOnline(g_deviceId, true);
    Serial.println(onlineOk ? "[Comms] Device marked online." : "[Comms] Failed to mark online — will retry on next cycle.");

    xSemaphoreTake(configMutex, portMAX_DELAY);
    bool needsFetch = (g_config.heartRateHigh == DEFAULT_HR_HIGH &&
                        strlen(g_config.contact1) == 0); // crude "still defaults" check
    xSemaphoreGive(configMutex);
    if (needsFetch) {
        Config fetched;
        if (fetchConfigFromFirebase(g_deviceId, fetched)) {
            saveConfigToNVS(fetched);
            xSemaphoreTake(configMutex, portMAX_DELAY);
            g_config = fetched;
            xSemaphoreGive(configMutex);
            Serial.println("[Comms] Initial config fetched from Firebase.");
        }
    }
    g_commsTransmitting = false;

    unsigned long lastLivePushMs = 0;

    while (true) {
        // High-priority queue: alerts, drained completely before any
        // routine work, per spec §9.
        AlertEvent evt;
        while (xQueueReceive(alertQueue_Comms, &evt, 0) == pdTRUE) {
            handleAlert(evt);
        }

        // Low-priority routine cycle: live push + resetConfig check,
        // folded into the same session per spec §9/§16.
        if (millis() - lastLivePushMs >= LIVE_PUSH_INTERVAL_MS) {
            lastLivePushMs = millis();

            g_commsTransmitting = true;

            SensorReading snapshot = g_lastSensorReading;
            GpsFix gpsSnapshot;
            xSemaphoreTake(gpsMutex, portMAX_DELAY);
            gpsSnapshot = g_gpsFix;
            xSemaphoreGive(gpsMutex);

            pushLiveData(snapshot, gpsSnapshot, g_deviceId);
            setDeviceOnline(g_deviceId, true); // refresh lastSeen — see firebase_ops.cpp note
                                                 // on the missing onDisconnect() equivalent
            handleResetConfig(g_deviceId);

            g_commsTransmitting = false;
        }

        // Re-check pendingReset once alert clears, per spec §4.4.
        if (pendingReset && !g_alertActive) {
            Serial.println("[Comms] Alert cleared — applying deferred reset.");
            g_commsTransmitting = true;
            eraseNVS();
            Config fresh;
            if (fetchConfigFromFirebase(g_deviceId, fresh)) {
                saveConfigToNVS(fresh);
                xSemaphoreTake(configMutex, portMAX_DELAY);
                g_config = fresh;
                xSemaphoreGive(configMutex);
            }
            pendingReset = false;
            g_commsTransmitting = false;
        }

        vTaskDelay(pdMS_TO_TICKS(200)); // yield — this task has no hard timing requirement
    }
}