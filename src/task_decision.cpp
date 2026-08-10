#include "task_decision.h"
#include "types.h"
#include "globals.h"
#include "firebase_ops.h"
#include <esp_task_wdt.h>

// Per spec §6.3/§15.1 — each sensor evaluated independently. A gas alert
// does not suppress a HR alert; multiple alerts can be in-flight at once.
//
// EDGE-TRIGGERED LATCHING — added this session, real bug fix:
//
// The original implementation called fireAlert() unconditionally every
// time a threshold read as breached, with no memory of whether that
// same condition had already been alerted on. Since Decision runs in
// lockstep with Sense (~1Hz, triggered directly off xQueueOverwrite),
// any condition that stays true for N seconds fired N separate alert
// events — confirmed on the bench: sitting still produced a fresh
// "Inactivity Detected" every ~1s indefinitely. Each event is a real
// SMS send attempt and a real Firebase alerts/{pushId} write, and the
// flood was fast enough to fill both alertQueue_Actuator (choked
// further by Actuator's ~3.5s blocking warning-flash sequence) and
// alertQueue_Comms, silently dropping events once full — including,
// worst case, a genuine critical alert arriving behind a nuisance one.
//
// Fix: one latch bool per alert condition. Fire only on the false->true
// transition; while the condition holds true, stay silent; clear the
// latch (re-arming for a future fire) only once the condition reads
// false again. "Fall Detected" doesn't need a separate latch here — its
// own state machine in Sense (FALL_NORMAL -> FREEFALL_DETECTED ->
// FALLEN) already returns "fall_detected" for exactly one tick per
// event by construction, so it was already effectively edge-triggered;
// everything else evaluated directly against a live sensor value here
// was not.
//
// NOT solved by this: a condition that is genuinely noisy near its own
// threshold (see SpO2 in the bench log — swinging ~19-100 within
// seconds) will still cross the edge repeatedly and re-fire each real
// crossing. That's a signal-quality/hysteresis question (Architecture
// Record §12 flags the analogous g_alertActive cooldown question) —
// deliberately not addressed here, don't conflate the two.

static bool hrBreachLatched = false;
static bool spo2BreachLatched = false;
static bool gasBreachLatched = false;
static bool tempHighLatched = false;
static bool tempLowLatched = false;
static bool inactivityLatched = false;

// CONFIRM-WINDOW GATING FOR HR/SpO2 — added this session, real design gap:
//
// The edge-latch above stops REPEAT firing once an alert has fired, but
// does nothing about whether the FIRST reading that triggered it was
// trustworthy. Bench logs show r.spo2 swinging wildly cycle-to-cycle
// during marginal finger contact (IRswing/sample-count varying from
// ~10 samples on a weak cycle to 34 on a clean one) — a single noisy
// dip was firing a full critical "Low SpO2" alert immediately, same as
// a real sustained desaturation would.
//
// Fix: require the breach to hold for VITALS_CONFIRM_CYCLES consecutive
// Sense cycles before it's treated as real and allowed to latch/fire.
// Any non-breaching cycle resets the streak to zero — no partial credit
// carried across a glitch. Same principle as the arm-on-motion fix in
// Sense (don't act on an unconfirmed transient), applied here to signal
// noise instead of boot-state ambiguity.
//
// Deliberately scoped to HR and SpO2 ONLY — both come from the same
// single artifact-prone MAX30102 optical channel. Gas (ADC) and
// Temperature (AHT20) show smooth, stable readings in the bench logs,
// no evidence of the same noise class. Inactivity and Fall Detected are
// already inherently sustained-state conditions by their own
// definitions (elapsed time / 10s stillness respectively) — already
// "confirmed" by construction, don't need a second confirm layer.
//
// KNOWN INTERACTION, not a bug: HR still drops to 0 intermittently
// between real readings (separate, still-open FIFO/contact issue).
// Since this requires CONSECUTIVE non-zero breaching cycles, HR
// alerting will likely go quiet until that dropout is resolved
// separately — this fix is correctly refusing to trust an unstable
// signal, not silently failing.
#define VITALS_CONFIRM_CYCLES 3  // first-pass estimate, ~3s at the 1Hz Sense
                                   // cadence — not yet tuned against real
                                   // desaturation/tachycardia event timing;
                                   // same deferred-value category as spec §20
static int hrBreachStreak = 0;
static int spo2BreachStreak = 0;

static void fireAlert(const char* type, const char* severity, const SensorReading& r) {
    AlertEvent evt;
    strlcpy(evt.type, type, sizeof(evt.type));
    strlcpy(evt.severity, severity, sizeof(evt.severity));
    evt.reading = r;
    evt.timestamp = getUnixTimeMs(); // real time once synced; near-zero epoch if not yet synced

    xSemaphoreTake(gpsMutex, portMAX_DELAY);
    evt.latitude = g_gpsFix.latitude;
    evt.longitude = g_gpsFix.longitude;
    evt.gpsValid = g_gpsFix.valid;
    xSemaphoreGive(gpsMutex);

    g_alertActive = true;

    // Fan-out to two independent queues — not a single shared queue,
    // since a FreeRTOS queue item is consumed by exactly one reader.
    xQueueSend(alertQueue_Actuator, &evt, pdMS_TO_TICKS(100));
    xQueueSend(alertQueue_Comms, &evt, pdMS_TO_TICKS(100));

    Serial.printf("[Decision] ALERT FIRED: %s (%s)\n", type, severity);
}

static void evaluateThresholds(const SensorReading& r) {
    xSemaphoreTake(configMutex, portMAX_DELAY);
    Config cfg = g_config;
    xSemaphoreGive(configMutex);

    bool anyBreach = false;

    // --- Abnormal Heart Rate (confirm-window gated, see header comment) ---
    bool hrBreachNow = (r.heartRate > 0 && (r.heartRate > cfg.heartRateHigh || r.heartRate < cfg.heartRateLow));
    if (hrBreachNow) {
        hrBreachStreak++;
        if (hrBreachStreak >= VITALS_CONFIRM_CYCLES && !hrBreachLatched) {
            fireAlert("Abnormal Heart Rate", "critical", r);
            hrBreachLatched = true;
        }
    } else {
        hrBreachStreak = 0;
        hrBreachLatched = false;
    }
    if (hrBreachLatched) anyBreach = true; // only counts once CONFIRMED, not on an unconfirmed streak-in-progress

    // --- Low SpO2 (confirm-window gated, see header comment) ---
    bool spo2BreachNow = (r.spo2 > 0 && r.spo2 < cfg.spo2Min);
    if (spo2BreachNow) {
        spo2BreachStreak++;
        if (spo2BreachStreak >= VITALS_CONFIRM_CYCLES && !spo2BreachLatched) {
            fireAlert("Low SpO2", "critical", r);
            spo2BreachLatched = true;
        }
    } else {
        spo2BreachStreak = 0;
        spo2BreachLatched = false;
    }
    if (spo2BreachLatched) anyBreach = true; // only counts once CONFIRMED, same reasoning as HR above

    // --- Gas Detected ---
    bool gasBreach = (r.mq2Valid && r.gasLevel > cfg.gasThreshold);
    if (gasBreach) {
        anyBreach = true;
        if (!gasBreachLatched) {
            fireAlert("Gas Detected", "critical", r);
            gasBreachLatched = true;
        }
    } else {
        gasBreachLatched = false;
    }

    // --- High Temperature ---
    bool tempHighBreach = (r.temperature > cfg.tempHigh);
    if (tempHighBreach) {
        anyBreach = true;
        if (!tempHighLatched) {
            fireAlert("High Temperature", "critical", r);
            tempHighLatched = true;
        }
    } else {
        tempHighLatched = false;
    }

    // --- Cold Exposure (non-critical per spec) ---
    bool tempLowBreach = (r.temperature < cfg.tempLow && r.temperature != 0); // 0 = sensor init failure, not real cold
    if (tempLowBreach) {
        anyBreach = true;
        if (!tempLowLatched) {
            fireAlert("Cold Exposure", "warning", r);
            tempLowLatched = true;
        }
    } else {
        tempLowLatched = false;
    }

    // --- Fall Detected ---
    // No latch needed — Sense's fall-state machine already returns
    // "fall_detected" for exactly one tick per real event (see header
    // comment). Kept as a direct check, unchanged from before.
    if (strcmp(r.motionState, "fall_detected") == 0) {
        fireAlert("Fall Detected", "critical", r);
        anyBreach = true;
    }

    // --- Inactivity Detected ---
    bool inactivityBreach = (strcmp(r.motionState, "immobile") == 0);
    if (inactivityBreach) {
        anyBreach = true;
        if (!inactivityLatched) {
            fireAlert("Inactivity Detected", "warning", r);
            inactivityLatched = true;
        }
    } else {
        inactivityLatched = false;
    }

    // g_alertActive tracks "is ANY condition currently breached" —
    // unaffected by the latches above, which only gate re-firing.
    // Cleared the moment a full clean cycle passes with nothing
    // breached. Per Architecture Record §12 this clearing behavior
    // itself is a separate open/deferred question (instantaneous vs
    // cooldown-gated) — implemented here as instantaneous per the
    // spec's stated default; revisit if sensor noise near threshold
    // boundaries causes flapping during bring-up.
    if (!anyBreach) {
        g_alertActive = false;
    }
}

void decisionTaskFn(void* param) {
    esp_task_wdt_add(NULL); // self-subscribe — see resqnet_firmware.ino setup() for why
    SensorReading r;
    while (true) {
        if (xQueueReceive(sensorQueue, &r, portMAX_DELAY) == pdTRUE) {
            esp_task_wdt_reset(); // subscribed to TWDT — see resqnet_firmware.ino setup()
            evaluateThresholds(r);
        }
    }
}