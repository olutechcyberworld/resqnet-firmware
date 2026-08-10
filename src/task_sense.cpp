#include "task_sense.h"
#include "config.h"
#include "types.h"
#include "globals.h"
#include <Wire.h>
#include <MAX30105.h>
#include <heartRate.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_AHTX0.h>
#include <limits.h>
#include <esp_task_wdt.h>

// MPU6050: RAW I2C DRIVER, NOT A LIBRARY — real root cause found via a
// standalone diagnostic sketch (WHO_AM_I register read directly):
//
//   WHO_AM_I returned 0x70, not the genuine MPU6050's 0x68.
//
// 0x70 is the signature of an MPU6500 (or MPU9250, which contains an
// MPU6500-compatible die) — a common pin/register-compatible substitute
// on cheap "GY-521"-labeled boards sold as MPU6050. This explains every
// earlier failure: TWO different libraries (Electronic Cats/i2cdevlib,
// then Adafruit) both failed identically, not because of a driver bug
// or a library maintenance gap, but because BOTH hard-code an internal
// check that the chip must report exactly 0x68 before reporting success
// — a check this real, physical chip will never pass, regardless of
// which library or how many retries. Switching libraries changed
// nothing because the problem was never the library.
//
// MPU6500 shares PWR_MGMT_1 / ACCEL_CONFIG / ACCEL_XOUT_H register
// addresses with MPU6050 — confirmed working via the same standalone
// sketch (real, plausible accelerometer values read back correctly:
// magnitude ~1g at rest). So: bypass library-level identity
// verification entirely, talk to the registers directly, exactly as
// that working sketch did. Same pattern as today's SIM800L work — when
// multiple independent libraries fail identically against hardware
// already proven to respond correctly at the raw protocol level, drop
// to the raw protocol rather than keep swapping libraries.

#define MPU_ADDR            0x68
#define MPU_REG_PWR_MGMT_1  0x6B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_WHO_AM_I    0x75
#define MPU_REG_ACCEL_XOUT_H 0x3B

static bool mpuWriteReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool mpuReadBytes(uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false; // repeated start, no stop
    uint8_t got = Wire.requestFrom(MPU_ADDR, len);
    if (got != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

static bool initMpuRaw() {
    if (!mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x00)) return false; // wake, clear sleep bit
    delay(100);
    mpuWriteReg(MPU_REG_ACCEL_CONFIG, 0x00); // force +-2g range explicitly —
                                               // don't rely on power-on default,
                                               // since 16384.0 LSB/g below assumes it

    uint8_t who = 0;
    mpuReadBytes(MPU_REG_WHO_AM_I, &who, 1);
    Serial.printf("[Sense] MPU WHO_AM_I: 0x%02X (0x68=genuine MPU6050, 0x70=MPU6500 — this board)\n", who);

    // Success = "chip woke and register writes succeeded", deliberately
    // NOT "WHO_AM_I matched a specific expected chip ID" — that check
    // is exactly what broke both prior libraries on this hardware.
    return true;
}

static bool readMpuAccelG(float& gx, float& gy, float& gz) {
    uint8_t buf[6];
    if (!mpuReadBytes(MPU_REG_ACCEL_XOUT_H, buf, 6)) return false;
    int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    gx = ax / 16384.0f;
    gy = ay / 16384.0f;
    gz = az / 16384.0f;
    return true;
}

// Sole owner of the I2C bus (per spec §6.1, §9.3) — no other task ever
// calls a Wire.* function.

static MAX30105 particleSensor;
static Adafruit_AHTX0 aht;

// INDIVIDUAL per-sensor status flags — NOT a single combined "all ok"
// flag. Real bug found and fixed here: the previous version used one
// shared sensorsOk = maxOk && mpuOk && ahtOk boolean to gate every
// sensor's per-cycle reading. That meant ONE sensor failing silently
// blacked out temperature/humidity/HR/SpO2 too, even though MAX30102
// and AHT20 were both confirmed working (present in the I2C scan, no
// "not found" logged) — directly contradicting this code's own stated
// design goal of graceful, partial degradation.
static bool maxSensorOk = false;
static bool mpuSensorOk = false;
static bool ahtSensorOk = false;

static unsigned long bootTimeMs = 0;

// MQ-2 STABILITY-BASED VALIDITY GATING — added this session, replaces the
// old fixed-timer-only gate (mq2Valid = elapsed time > MQ2_WARMUP_MS).
//
// ROOT CAUSE this fixes: bench logs show the real warm-up decay curve
// varies significantly boot-to-boot (one run peaked at 535, another at
// 1127 — over 2x difference) and takes 10-15+ minutes to genuinely
// settle to the real clean-air baseline (~60-67, confirmed reproducible
// across separate boots). A fixed 20s timer has no way to know whether
// a given boot's curve has actually flattened by then — it was flipping
// mq2Valid=true while the sensor was still deep in its decay, which
// produced two confirmed false "Gas Detected" critical alerts on real
// hardware (551 and 803 ADC, both pure warm-up artifact, no gas
// present).
//
// Fix: track a rolling window of the last MQ2_STABILITY_WINDOW_SIZE raw
// readings. Only declare valid once they all sit within
// MQ2_STABILITY_BAND of each other — i.e. the signal has actually
// stopped moving, not just "some time has passed." A hard ceiling
// (MQ2_MAX_WARMUP_MS) force-arms it regardless, but that ceiling is set
// well past the worst real settle time observed on the bench (20 min
// vs ~15 min worst-case observed) — it exists only to catch a
// genuinely faulty/never-settling sensor, not to cut normal warm-up
// short. Trade-off, stated plainly: this means real gas detection can
// legitimately stay disabled for the full physical warm-up duration on
// some boots — accepted deliberately, since the alternative (arming
// early and lying about validity) is what produced the false alerts.
static long mq2History[MQ2_STABILITY_WINDOW_SIZE];
static int mq2HistoryIdx = 0;
static int mq2HistoryCount = 0;
static bool mq2Stabilized = false;

// Fall-detection state machine, per spec §9.3.
enum FallState { FALL_NORMAL, FALL_FREEFALL_DETECTED, FALL_FALLEN };
static FallState fallState = FALL_NORMAL;
static unsigned long freefallStartMs = 0;

// Inactivity tracking
static unsigned long lastMotionMs = 0;

// ARM-ON-MOTION-OR-TIMEOUT — added this session, real design fix:
//
// Previously, the inactivity clock (lastMotionMs) started at boot and
// ran unconditionally. That meant a freshly-powered device sitting on
// a shelf, never worn, looked identical to a worn device gone still —
// both would eventually read motionState="immobile" and fire a false
// "Inactivity Detected" alert purely from elapsed boot time, not from
// any evidence the device was ever actually on a person.
//
// Fix: inactivity classification is gated behind an "armed" flag.
// Armed either by (a) the first real motion event — covers power-on
// then immediately worn, and the normal "sits unworn indefinitely"
// case simply never arms, no false alert, however long that lasts —
// or (b) a bounded grace timeout with zero motion observed, which
// exists ONLY to cover the edge case of a reboot while already worn
// on someone who happens to be genuinely still at that exact moment
// (watchdog reset, battery blip, mid-emergency) — without (b), that
// person's device would never arm and inactivity monitoring would be
// silently disabled for them indefinitely.
//
// INACTIVITY_ARM_TIMEOUT_MS (config.h) is a first-pass reasoned
// default (5 min), same category as the spec's other deferred timing
// values (§20) — not yet measured against real boot/config-fetch/
// pairing timing on this hardware. Revisit if it ever force-arms
// during normal setup.
static bool inactivityMonitorArmed = false;

// MAX30102 BPM tracking, per SparkFun's standard checkForBeat() pattern.
static byte rateArray[MAX30102_RATE_ARRAY_SIZE];
static byte rateArrayIdx = 0;
static bool rateArrayFilled = false;
static int currentBpmAvg = 0;
static unsigned long lastBeatMs = 0;

// NOTE: estimateSpo2Approx() as a standalone function is REMOVED as of
// this session's fix. Its logic (red/IR AC/DC accumulation, empirical
// ratio->SpO2 approximation) now lives inline in senseTaskFn(), fed by
// the SAME FIFO-drain pass that feeds checkForBeat() — see the header
// comment on the MAX30102 block inside senseTaskFn() for why the two
// were merged.

void initSensors() {
    Wire.begin(PIN_SDA, PIN_SCL);
    // Lowered from the default 400kHz to 100kHz — multiple real-world
    // reports specifically cite 400kHz as a trigger for this same class
    // of ESP_ERR_INVALID_STATE error on the new I2C driver. None of our
    // sensor sampling needs 400kHz throughput, so this is a low-cost
    // supplementary robustness measure alongside the MPU6050 library
    // switch above. (MAX30105.begin() below is also told to use
    // I2C_SPEED_STANDARD rather than FAST, to stop it silently
    // re-raising the bus speed on its own during its own init.)
    Wire.setClock(100000);
    bootTimeMs = millis();

    // I2C bus scan — proves what's actually visible at the hardware/bus
    // level, independent of any individual library's begin()/testConnection()
    // logic. Run this first: if an expected address is missing here, the
    // fault is in wiring/power/the bus itself, before any library gets a
    // chance to report a possibly-misleading error. Per spec §9.1 pattern.
    Serial.println("[Sense] I2C bus scan:");
    int foundCount = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("[Sense]   Found device at 0x%02X\n", addr);
            foundCount++;
        }
    }
    if (foundCount == 0) {
        Serial.println("[Sense]   No I2C devices found at all. This points at");
        Serial.println("[Sense]   the bus itself (SDA/SCL wiring, pull-ups, or");
        Serial.println("[Sense]   power to all three sensors) rather than any");
        Serial.println("[Sense]   single sensor — a genuinely isolated single-");
        Serial.println("[Sense]   device fault would still show the other two.");
    } else {
        Serial.printf("[Sense]   %d device(s) found. Expected: 0x38 (AHT20),\n", foundCount);
        Serial.println("[Sense]   0x57 (MAX30102), 0x68 (MPU6050). Compare against");
        Serial.println("[Sense]   what's printed above — a missing address here");
        Serial.println("[Sense]   means that specific device isn't responding at");
        Serial.println("[Sense]   the bus level, before any library is involved.");
    }

    maxSensorOk = particleSensor.begin(Wire, I2C_SPEED_STANDARD);
    if (maxSensorOk) {
        particleSensor.setup(); // defaults BOTH Red and IR channels to powerLevel 0x1F

        // ROOT CAUSE (this session): the line that used to sit here —
        // particleSensor.setPulseAmplitudeRed(0x0A) — drove the Red LED
        // at roughly a third of IR's brightness (IR stayed at setup()'s
        // 0x1F default, Red was forced down to 0x0A). SpO2 is computed
        // entirely from a Red/IR AC-ratio (see estimateSpo2 block in
        // senseTaskFn) — an artificially dim Red channel biases that
        // ratio directly. This is NOT the same problem the confirm-window
        // fix (VITALS_CONFIRM_CYCLES, task_decision.cpp) addresses: that
        // guards against a single noisy/transient reading; this was a
        // sustained multi-second BIAS. Bench-confirmed: SpO2 sat below
        // the 90% threshold for 3+ straight seconds repeatedly while HR
        // read a stable, physiologically normal 50-61 BPM at the same
        // time — real desaturation doesn't look like that; mismatched
        // LED drive does.
        //
        // Fix: drive Red at the SAME amplitude as IR, so any red/IR
        // ratio difference reflects actual tissue absorption, not an
        // artifact of unequal LED power. Both set explicitly rather than
        // relying on setup()'s default for one and an override for the
        // other — makes the symmetry a stated invariant, not incidental.
        particleSensor.setPulseAmplitudeRed(0x1F);
        particleSensor.setPulseAmplitudeIR(0x1F);
        particleSensor.setPulseAmplitudeGreen(0); // MAX30102 has no 3rd (green) LED —
                                                    // this is a library API no-op on this
                                                    // hardware, kept explicit for clarity
    } else {
        Serial.println("[Sense] MAX30102 not found — check wiring.");
    }

    mpuSensorOk = initMpuRaw(); // raw I2C driver — see header comment for why

    ahtSensorOk = aht.begin();
    if (!ahtSensorOk) Serial.println("[Sense] AHT20 not found — check wiring.");

    if (!maxSensorOk || !mpuSensorOk || !ahtSensorOk) {
        Serial.println("[Sense] WARNING: one or more sensors failed init.");
        Serial.println("[Sense] Continuing with degraded readings on the failed");
        Serial.println("[Sense] sensor(s) ONLY — each sensor is now gated on its");
        Serial.println("[Sense] own status, not a combined all-or-nothing flag,");
        Serial.println("[Sense] so a working sensor never gets blacked out by an");
        Serial.println("[Sense] unrelated one failing.");
    }

    lastMotionMs = millis();
}

static const char* evaluateFallState(float totalAccel) {
    switch (fallState) {
        case FALL_NORMAL:
            if (totalAccel > 2.5f) {
                freefallStartMs = millis();
                fallState = FALL_FREEFALL_DETECTED;
            }
            return "normal";

        case FALL_FREEFALL_DETECTED:
            if (totalAccel > 0.5f) {
                fallState = FALL_NORMAL; // false positive, device moved again
                return "normal";
            }
            if (totalAccel < 0.1f && (millis() - freefallStartMs) > 10000) {
                fallState = FALL_FALLEN;
                return "fall_detected";
            }
            return "normal";

        case FALL_FALLEN:
            if (totalAccel > 0.05f) { // any real motion after the alert clears it
                fallState = FALL_NORMAL;
            }
            return "normal"; // one-shot: alert already fired via Decision task
    }
    return "normal";
}

void senseTaskFn(void* param) {
    esp_task_wdt_add(NULL); // self-subscribe — see resqnet_firmware.ino setup() for why
                             // this must happen here, not externally from setup()
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {
        esp_task_wdt_reset(); // subscribed to TWDT — see resqnet_firmware.ino setup()

        SensorReading r;
        r.timestamp = millis();

        // --- MAX30102: HR / SpO2 — FIFO burst-drain, not single-sample-per-tick ---
        //
        // ROOT CAUSE (this session): particleSensor.setup() uses SparkFun's
        // defaults — sampleAverage=4, sampleRate=400 — giving 100 effective
        // samples/sec into a 32-deep FIFO. That FIFO wraps every ~320ms.
        // The old code called getIR() exactly once per 1000ms Sense cycle,
        // so ~2/3 of every second's waveform was overwritten before ever
        // being read, and checkForBeat()'s derivative-tracking state machine
        // never saw a continuous signal — just one disconnected point per
        // second. SpO2 "worked" only because the old estimateSpo2Approx()
        // did its own tight local burst (50 samples @ 2ms) inside the same
        // tick, which accidentally sidestepped the starvation HR suffered.
        //
        // FIX: drain the FIFO in a burst for most of the 1000ms Sense
        // budget, polling well inside the ~320ms overflow window. Both HR
        // beat detection and SpO2's red/IR AC/DC accumulation now read off
        // the SAME samples in the SAME pass — no more two independent,
        // budget-competing sampling strategies for one sensor.
        //
        // Budget note: 700ms drain leaves ~300ms for MPU6050/AHT20/MQ2 reads
        // below plus scheduling jitter. This number is a first-pass estimate,
        // same category as the spec's other deferred timing values (§20) —
        // profile with micros() once Phase 11 integration testing starts,
        // and tighten if MPU6050/AHT20 reads are getting starved instead.

        long irAccumSum = 0, redAccumSum = 0;
        long irAccumMin = LONG_MAX, irAccumMax = 0;
        long redAccumMin = LONG_MAX, redAccumMax = 0;
        int fifoSampleCount = 0;

        if (maxSensorOk) {
            unsigned long drainStart = millis();
            while (millis() - drainStart < MAX30102_DRAIN_BUDGET_MS) {
                particleSensor.check(); // pull any new FIFO entries into the library's internal buffer

                while (particleSensor.available()) {
                    long irValue = particleSensor.getFIFOIR();
                    long redValue = particleSensor.getFIFORed();

                    if (irValue > MAX30102_FINGER_THRESHOLD) {
                        if (checkForBeat(irValue)) {
                            unsigned long now = millis();
                            long delta = now - lastBeatMs;
                            lastBeatMs = now;

                            float bpm = 60.0f / (delta / 1000.0f);
                            if (bpm > 20 && bpm < 255) { // reject physiologically implausible spikes
                                rateArray[rateArrayIdx++] = (byte)bpm;
                                rateArrayIdx %= MAX30102_RATE_ARRAY_SIZE;
                                rateArrayFilled = rateArrayFilled || rateArrayIdx == 0;

                                int count = rateArrayFilled ? MAX30102_RATE_ARRAY_SIZE : rateArrayIdx;
                                int sum = 0;
                                for (int i = 0; i < count; i++) sum += rateArray[i];
                                currentBpmAvg = count > 0 ? sum / count : 0;
                            }
                        }

                        // Same samples feed SpO2's AC/DC accumulation — no second pass
                        irAccumSum += irValue;
                        redAccumSum += redValue;
                        irAccumMin = min(irAccumMin, irValue);
                        irAccumMax = max(irAccumMax, irValue);
                        redAccumMin = min(redAccumMin, redValue);
                        redAccumMax = max(redAccumMax, redValue);
                        fifoSampleCount++;
                    }

                    particleSensor.nextSample();
                }

                // Poll interval well under the ~320ms FIFO overflow window
                // (32 samples / 100Hz effective rate) — 40ms gives a
                // comfortable margin without busy-waiting the CPU.
                vTaskDelay(pdMS_TO_TICKS(40));
            }
        }

        bool fingerPresent = fifoSampleCount > 0;

        if (!fingerPresent) {
            // Reset averaging on finger removal — a stale average from the
            // last person/contact should not linger and read as current.
            rateArrayIdx = 0;
            rateArrayFilled = false;
            currentBpmAvg = 0;
        }
        r.heartRate = fingerPresent ? currentBpmAvg : 0;

        // SpO2 — IMPORTANT LIMITATION, documented rather than papered over:
        // this is a rough red/IR ratio-based approximation, NOT Maxim's
        // official validated algorithm (which requires their separate
        // algorithm.cpp/.h reference files, distributed with SparkFun's
        // Example5_SpO2, not part of the base MAX3010x library API used
        // here). Treat these numbers as indicative only — do not present
        // as clinically accurate in the project report or demo without
        // this caveat. TODO before any real accuracy claims: integrate
        // Maxim's reference algorithm.
        if (fingerPresent) {
            float irAc = (float)(irAccumMax - irAccumMin);
            float redAc = (float)(redAccumMax - redAccumMin);
            float irDc = (float)irAccumSum / fifoSampleCount;
            float redDc = (float)redAccumSum / fifoSampleCount;

            if (irAc > 0 && irDc > 0 && redDc > 0) {
                float ratio = (redAc / redDc) / (irAc / irDc);
                // Empirical linear approximation commonly used in maker-community
                // MAX30102 projects (NOT Maxim's validated lookup-table algorithm).
                float spo2 = 110.0f - 25.0f * ratio;
                if (spo2 > 100) spo2 = 100;
                if (spo2 < 0) spo2 = 0;
                r.spo2 = (int)spo2;
            } else {
                r.spo2 = 0; // insufficient AC signal this cycle
            }
        } else {
            r.spo2 = 0;
        }

        // --- MPU6050 (raw I2C): accel + fall detection ---
        // Values already come back in g's directly from readMpuAccelG()
        // (16384 LSB/g at the +-2g range explicitly forced in
        // initMpuRaw()) — no unit conversion needed here, unlike the
        // Adafruit library's m/s^2 output this replaced.
        if (mpuSensorOk) {
            if (!readMpuAccelG(r.accelX, r.accelY, r.accelZ)) {
                r.accelX = r.accelY = 0;
                r.accelZ = 1.0f; // read failed this cycle — report "resting" rather than garbage
            }
        } else {
            r.accelX = r.accelY = 0;
            r.accelZ = 1.0f;
        }
        float totalAccel = sqrtf(r.accelX * r.accelX + r.accelY * r.accelY + r.accelZ * r.accelZ);
        const char* motion = evaluateFallState(totalAccel);

        // Inactivity: separate from fall state machine, per spec §6.3 priority 7.
        // Arm-on-motion-or-timeout gate — see header comment above
        // inactivityMonitorArmed for the full reasoning.
        if (totalAccel > 1.05f || totalAccel < 0.95f) { // meaningful deviation from resting 1g
            lastMotionMs = millis();
            if (!inactivityMonitorArmed) {
                inactivityMonitorArmed = true;
                Serial.println("[Sense] Inactivity monitoring armed on first motion.");
            }
        }
        if (!inactivityMonitorArmed && (millis() - bootTimeMs > INACTIVITY_ARM_TIMEOUT_MS)) {
            inactivityMonitorArmed = true;
            // lastMotionMs deliberately left at its boot-time value here,
            // not reset to "now" — the device genuinely has seen zero
            // motion for the full grace window, so if inactivityTimeout
            // has also already elapsed, it should read "immobile"
            // immediately on this cycle, not restart the clock and delay
            // real detection further.
            Serial.println("[Sense] Inactivity monitoring force-armed after timeout, no motion observed.");
        }

        xSemaphoreTake(configMutex, portMAX_DELAY);
        unsigned long inactivityTimeoutMs = (unsigned long)g_config.inactivityTimeout * 1000;
        xSemaphoreGive(configMutex);
        if (strcmp(motion, "fall_detected") == 0) {
            strlcpy(r.motionState, "fall_detected", sizeof(r.motionState));
        } else if (inactivityMonitorArmed && (millis() - lastMotionMs > inactivityTimeoutMs)) {
            strlcpy(r.motionState, "immobile", sizeof(r.motionState));
        } else {
            strlcpy(r.motionState, "normal", sizeof(r.motionState));
        }

        // --- AHT20: temp/humidity ---
        if (ahtSensorOk) {
            sensors_event_t humidity, temp;
            aht.getEvent(&humidity, &temp);
            r.temperature = temp.temperature;
            r.humidity = humidity.relative_humidity;
        } else {
            r.temperature = 0;
            r.humidity = 0;
        }

        // --- MQ-2: gas, with stability-based validity gate (see header comment) ---
        r.gasLevel = analogRead(PIN_MQ2);

        if (!mq2Stabilized) {
            mq2History[mq2HistoryIdx] = r.gasLevel;
            mq2HistoryIdx = (mq2HistoryIdx + 1) % MQ2_STABILITY_WINDOW_SIZE;
            if (mq2HistoryCount < MQ2_STABILITY_WINDOW_SIZE) mq2HistoryCount++;

            bool pastFloor = (millis() - bootTimeMs) > MQ2_WARMUP_MS; // don't even check
                                                                        // stability before this —
                                                                        // avoids a coincidental
                                                                        // early plateau during the
                                                                        // heater's initial ramp
                                                                        // being mistaken for settled
            bool windowFull = (mq2HistoryCount == MQ2_STABILITY_WINDOW_SIZE);

            if (pastFloor && windowFull) {
                long mn = LONG_MAX, mx = LONG_MIN;
                for (int i = 0; i < MQ2_STABILITY_WINDOW_SIZE; i++) {
                    mn = min(mn, mq2History[i]);
                    mx = max(mx, mq2History[i]);
                }
                if ((mx - mn) <= MQ2_STABILITY_BAND) {
                    mq2Stabilized = true;
                    Serial.println("[Sense] MQ-2 stabilized — gas readings now valid.");
                }
            }

            if (!mq2Stabilized && (millis() - bootTimeMs) > MQ2_MAX_WARMUP_MS) {
                mq2Stabilized = true;
                Serial.println("[Sense] MQ-2 force-valid after max warmup ceiling — signal never");
                Serial.println("[Sense] fully stabilized in time. Treating as valid regardless;");
                Serial.println("[Sense] this should be rare — investigate the sensor/wiring if it");
                Serial.println("[Sense] happens consistently, see task_sense.cpp header note.");
            }
        }
        r.mq2Valid = mq2Stabilized;
        g_mq2Valid = r.mq2Valid;

        // Publish to Decision task (depth-1 queue — overwrite stale reading
        // if Decision hasn't drained the previous one yet; latest reading
        // always wins, per spec's "sole owner, 1s cycle reliability" intent)
        xQueueOverwrite(sensorQueue, &r);
        g_lastSensorReading = r; // cached snapshot for SOS task's alert-time reading

        // Debug visibility during bring-up — this was previously nowhere
        // in the running system, which is why temperature (and every
        // other live reading) never appeared in earlier serial logs. Not
        // spammy at 1 line/second; remove or gate behind a DEBUG flag
        // once bring-up is done if it gets noisy alongside Comms output.
        //
        // ADDED THIS SESSION: IRswing + samples. SpO2 fix (FIFO burst-drain)
        // confirmed working from the last log — SpO2 computes every cycle
        // now. HR stayed at 0 across the whole run, which means
        // checkForBeat() never registers a beat even though samples are
        // flowing. irAccumMax - irAccumMin is the exact number that
        // discriminates between "signal too weak/strong for checkForBeat()'s
        // internal amplitude gate" vs. "something else is wrong" — we were
        // already computing it for the SpO2 math and just not logging it.
        long irSwing = fingerPresent ? (irAccumMax - irAccumMin) : 0;
        Serial.printf("[Sense] HR:%d SpO2:%d Temp:%.1fC Hum:%.1f%% Gas:%d(valid:%d) Motion:%s | IRswing:%ld samples:%d\n",
                      r.heartRate, r.spo2, r.temperature, r.humidity,
                      r.gasLevel, r.mq2Valid, r.motionState, irSwing, fifoSampleCount);

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SENSE_INTERVAL_MS));
    }
}