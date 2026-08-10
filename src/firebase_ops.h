#pragma once
#include <Arduino.h>
#include "types.h"

// firebase_ops.h — raw AT-command Firebase REST engine.
//
// DELIBERATE DEVIATION FROM SPEC: the original Phase C spec (§13) called
// for the Firebase-ESP-Client library over a TinyGsm GSM client. That
// approach was fully attempted — correct database_url format, correct
// setGSMClient() call order (both before and after Firebase.begin()),
// config values verified byte-for-byte correct via debug print, system
// clock synced from the SIM800L network to rule out JWT timestamp
// issues — and it failed identically every time with a generic
// "missing required credentials" error that traced back to the
// library's GSM integration itself, not anything under our control.
// A separate root cause (DNS resolution failing on the long default
// Firebase hostname on THIS module) was also found and fixed with a
// short-hostname database instance, but by then raw AT commands had
// already proven completely reliable across dozens of test cycles, so
// that's what this module is built on. See project notes for the full
// debugging record.
//
// Only this module owns Serial1 (the SIM800L UART). No other file
// calls sim800.* directly — task_comms.cpp calls these functions.

// Call once at startup (from Comms task) to attach the UART.
void firebaseOpsInit(HardwareSerial* sim800Serial);

// Low-level AT helpers — exposed for Comms task's SMS/reset/hard-reset needs.
String sendAT(const String& cmd, unsigned long timeoutMs = 8000, bool showCmd = true);
String sendCipstart(const String& cmd, unsigned long totalTimeoutMs = 20000);
void sim800HardReset();

// Bearer management
bool bringUpGprsFresh();      // CIPSHUT + CSTT + CIICR + CIFSR, returns true if IP obtained
void tearDownGprs();          // CIPCLOSE + CIPSHUT

// System time — synced from the SIM800L's network-provided time
// (AT+CCLK?, NITZ), not GPRS-dependent (only needs network registration).
// Real service-account/JWT auth elsewhere would depend on this being
// correct; for this raw-AT/database-secret approach it matters for
// timestamp accuracy in Firebase writes (live/lastUpdated, alerts
// timestamps), not for auth. Call once from Comms task startup.
bool syncTimeFromNetwork();
unsigned long long getUnixTimeMs(); // falls back to a near-zero epoch if never synced — see .cpp note
String unixTimeMsString(); // safe 64-bit-to-decimal-string formatting, use this for JSON bodies

// Firebase REST calls — each brings up its own fresh bearer+connection.
// Returns true on HTTP 200. responseOut receives the raw response for
// the caller to parse (kept simple deliberately — no JSON library
// dependency, callers do lightweight string search/parse as needed).
bool firebasePut(const String& path, const String& jsonBody, String& responseOut);
bool firebaseGet(const String& path, String& responseOut);

// Convenience wrappers used by the Comms task for the locked schema
// (see ResQNet_Phase_A_B_Technical_Record.md §2.2 / Phase C spec §3.2)
bool pushLiveData(const SensorReading& r, const GpsFix& gps, const String& deviceId);
bool pushAlert(const AlertEvent& evt, const String& deviceId);
bool setDeviceOnline(const String& deviceId, bool online);
bool checkResetConfig(const String& deviceId, bool& outFlag);
bool clearResetConfig(const String& deviceId);
bool fetchConfigFromFirebase(const String& deviceId, Config& outConfig);

// SMS — separate from the HTTPS/GPRS path, plain AT+CMGF/CMGS.
bool sendSms(const String& contact, const String& body);

String getDeviceId();  // MAC-address-derived, per spec §5