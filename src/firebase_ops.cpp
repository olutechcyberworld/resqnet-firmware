#include "firebase_ops.h"
#include "config.h"
#include "secrets.h"
#include <WiFi.h>
#include <time.h>
#include <sys/time.h>

static HardwareSerial* sim800 = nullptr;

void firebaseOpsInit(HardwareSerial* sim800Serial) {
    sim800 = sim800Serial;
}

// ---------------------------------------------------------------------
// Low-level AT helpers
// ---------------------------------------------------------------------
String sendAT(const String& cmd, unsigned long timeoutMs, bool showCmd) {
    while (sim800->available()) sim800->read();
    if (showCmd) Serial.println("  >> " + cmd);
    sim800->println(cmd);

    String response = "";
    unsigned long start = millis();
    while (millis() - start < timeoutMs) {
        while (sim800->available()) {
            response += (char)sim800->read();
        }
        if (response.indexOf("OK\r\n") != -1 || response.indexOf("ERROR") != -1) {
            delay(100);
            while (sim800->available()) response += (char)sim800->read();
            break;
        }
    }
    Serial.println("  << " + response);
    return response;
}

// CIPSTART's real result arrives asynchronously after the immediate
// command-accepted OK. Confirmed necessary during today's bring-up —
// earlier tests without this distinction produced false negatives.
String sendCipstart(const String& cmd, unsigned long totalTimeoutMs) {
    while (sim800->available()) sim800->read();
    Serial.println("  >> " + cmd);
    sim800->println(cmd);

    String response = "";
    unsigned long start = millis();
    bool sawImmediateOk = false;

    while (millis() - start < totalTimeoutMs) {
        while (sim800->available()) {
            response += (char)sim800->read();
        }
        if (!sawImmediateOk && response.indexOf("OK") != -1 && response.indexOf("CONNECT") == -1) {
            sawImmediateOk = true;
        }
        if (response.indexOf("CONNECT OK") != -1 ||
            response.indexOf("CONNECT FAIL") != -1 ||
            response.indexOf("STATE: TCP CLOSED") != -1 ||
            (response.indexOf("ERROR") != -1 && !sawImmediateOk)) {
            delay(200);
            while (sim800->available()) response += (char)sim800->read();
            break;
        }
    }
    Serial.println("  << " + response);
    return response;
}

void sim800HardReset() {
    Serial.println("[Comms] Hard reset via GPIO23");
    digitalWrite(PIN_SIM_RST, HIGH);
    delay(100);
    digitalWrite(PIN_SIM_RST, LOW);
    delay(SIM_RST_PULSE_MS);
    digitalWrite(PIN_SIM_RST, HIGH);
    delay(3000);
}

// ---------------------------------------------------------------------
// Bearer management
// ---------------------------------------------------------------------
bool bringUpGprsFresh() {
    sendAT("AT+CIPSHUT", 10000, false);
    String cstt = sendAT("AT+CSTT=\"" + String(GSM_APN) + "\",\"\",\"\"", 5000, false);
    String ciicr = sendAT("AT+CIICR", 20000, false);
    if (cstt.indexOf("OK") == -1 || ciicr.indexOf("OK") == -1) {
        Serial.println("[Comms] FAIL — could not bring up GPRS bearer.");
        return false;
    }
    String ip = sendAT("AT+CIFSR", 5000, false);
    return ip.indexOf('.') != -1; // crude but effective: got something IP-shaped back
}

// tearDownGprs() is the SINGLE place that issues AT+CIPCLOSE. Previously
// httpsRequest() (below) also called AT+CIPCLOSE directly, immediately
// before calling this function — meaning CIPCLOSE was issued TWICE per
// transaction. The first call correctly closed the still-open socket
// (logged as "CLOSE OK"); the second had nothing left to close and the
// SIM800L correctly reported "ERROR" — harmless (AT+CIPSHUT afterward
// force-tears-down the context regardless of prior CIPCLOSE result),
// but it cluttered every single transaction's log with a guaranteed,
// meaningless ERROR that made genuine failures harder to spot at a
// glance. A second variant of the same bug showed up on GET requests
// using "Connection: close" (see httpsRequest): the SERVER closes the
// socket right after responding, before firmware's own CIPCLOSE ever
// runs, so BOTH close attempts hit an already-dead connection and BOTH
// report ERROR. Fixed by removing the redundant call at the httpsRequest
// call site — tearDownGprs() alone (close, then shut) is sufficient and
// is now the only place CIPCLOSE is issued.
void tearDownGprs() {
    sendAT("AT+CIPCLOSE", 5000, false);
    sendAT("AT+CIPSHUT", 10000, false);
}

// ---------------------------------------------------------------------
// System time sync — AT+CCLK?, raw parsing (no TinyGsm in this project).
// Response format: +CCLK: "YY/MM/DD,HH:MM:SS+TZ" where TZ is signed
// quarter-hours (e.g. +04 = UTC+1). Only needs network registration,
// not an open GPRS bearer — safe to call before bringUpGprsFresh().
// ---------------------------------------------------------------------
static bool timeSynced = false;

bool syncTimeFromNetwork() {
    String resp = sendAT("AT+CCLK?", 5000, false);
    int quoteStart = resp.indexOf('"');
    int quoteEnd = resp.indexOf('"', quoteStart + 1);
    if (quoteStart == -1 || quoteEnd == -1) {
        Serial.println("[Time] FAIL — no +CCLK response. Network may not have");
        Serial.println("[Time] sent NITZ time yet. Timestamps will use millis()");
        Serial.println("[Time] (boot-relative, not real time) until this succeeds.");
        return false;
    }

    String tsStr = resp.substring(quoteStart + 1, quoteEnd);
    int year, month, day, hour, minute, second, tzQuarters;
    int parsed = sscanf(tsStr.c_str(), "%d/%d/%d,%d:%d:%d%d",
                         &year, &month, &day, &hour, &minute, &second, &tzQuarters);
    if (parsed != 7) {
        Serial.println("[Time] FAIL — could not parse +CCLK response: " + tsStr);
        return false;
    }

    struct tm t = {};
    t.tm_year = (year < 100 ? year + 2000 : year) - 1900;
    t.tm_mon = month - 1;
    t.tm_mday = day;
    t.tm_hour = hour;
    t.tm_min = minute;
    t.tm_sec = second;
    t.tm_isdst = 0;
    time_t epoch = mktime(&t);
    epoch -= (long)tzQuarters * 15 * 60; // quarter-hours -> seconds, normalize to UTC

    struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
    settimeofday(&tv, nullptr);

    if (epoch < 1700000000) { // sanity check — should be well past Nov 2023
        Serial.println("[Time] WARNING — synced time looks implausible, not trusting it.");
        return false;
    }

    timeSynced = true;
    time_t now = time(nullptr);
    Serial.print("[Time] Synced from network: ");
    Serial.print(ctime(&now));
    return true;
}

unsigned long long getUnixTimeMs() {
    // Falls back to whatever the ESP32's internal clock currently holds
    // if never synced (near-epoch-0 immediately after boot) — callers
    // should be aware this can produce small/wrong-looking timestamps
    // until syncTimeFromNetwork() succeeds at least once. Not fatal to
    // any Firebase write (field still gets a valid integer), just not
    // meaningful for Alert History display until synced.
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return (unsigned long long)tv.tv_sec * 1000ULL + (tv.tv_usec / 1000);
}

// Explicit formatting rather than relying on String(unsigned long long) —
// that overload isn't guaranteed present across all ESP32 Arduino core
// versions, and a silent 32-bit truncation here would produce a wrong
// (wrapped) timestamp rather than a build error, which is a worse
// failure mode than being explicit about the conversion.
String unixTimeMsString() {
    char buf[24];
    snprintf(buf, sizeof(buf), "%llu", getUnixTimeMs());
    return String(buf);
}


// ---------------------------------------------------------------------
// Raw HTTPS PUT/GET against the Firebase REST API.
// Pattern proven reliable across a full day of hardware testing today.
// ---------------------------------------------------------------------
static bool httpsRequest(const char* method, const String& path, const String& body, String& fullResponse) {
    if (!bringUpGprsFresh()) return false;

    sendAT("AT+CIPSSL=1", 3000, false);
    String connectResp = sendCipstart(
        "AT+CIPSTART=\"TCP\",\"" + String(FIREBASE_DATABASE_URL) + "\",\"443\"",
        CIPSTART_TIMEOUT_MS
    );
    if (connectResp.indexOf("CONNECT OK") == -1) {
        Serial.println("[Comms] FAIL — TLS connect failed.");
        tearDownGprs();
        return false;
    }

    String url = path + ".json?auth=" + String(FIREBASE_DATABASE_SECRET);
    String request = String(method) + " " + url + " HTTP/1.1\r\n" +
                      "Host: " + String(FIREBASE_DATABASE_URL) + "\r\n" +
                      "Content-Type: application/json\r\n";
    if (body.length() > 0) {
        request += "Content-Length: " + String(body.length()) + "\r\n\r\n" + body;
    } else {
        request += "Connection: close\r\n\r\n";
    }

    sendAT("AT+CIPSEND", 5000, false);
    delay(100);
    sim800->print(request);
    delay(100);
    sim800->write(0x1A); // Ctrl+Z terminates CIPSEND data mode

    fullResponse = "";
    unsigned long start = millis();
    while (millis() - start < HTTPS_RESPONSE_TIMEOUT_MS) {
        while (sim800->available()) {
            fullResponse += (char)sim800->read();
        }
        if (fullResponse.indexOf("CLOSED") != -1 && fullResponse.indexOf("HTTP/1.") != -1) {
            break;
        }
    }

    // FIXED THIS SESSION: this used to call sendAT("AT+CIPCLOSE", ...)
    // directly here, THEN call tearDownGprs() — which itself also calls
    // AT+CIPCLOSE. That's two close attempts per transaction, guaranteed
    // to produce at least one "ERROR" every single time (nothing left to
    // close on the second attempt), sometimes two (if the server already
    // closed the socket via "Connection: close", as GET requests do
    // below). Harmless in practice — AT+CIPSHUT force-tears-down the
    // context regardless — but it buried real failures in guaranteed
    // noise on every transaction. tearDownGprs() alone already does
    // close-then-shut; no need to close twice.
    tearDownGprs();

    bool ok = fullResponse.indexOf("HTTP/1.1 200") != -1 || fullResponse.indexOf("HTTP/1.0 200") != -1;
    if (!ok) {
        Serial.println("[Comms] Firebase request did not return 200. Raw:");
        Serial.println(fullResponse);
    }
    return ok;
}

bool firebasePut(const String& path, const String& jsonBody, String& responseOut) {
    return httpsRequest("PUT", path, jsonBody, responseOut);
}

bool firebaseGet(const String& path, String& responseOut) {
    return httpsRequest("GET", path, "", responseOut);
}

// ---------------------------------------------------------------------
// Minimal JSON extraction — no library dependency, deliberately simple.
// Adequate for this locked, flat schema (see Phase C spec §3.2). Not a
// general-purpose parser; do not reuse for nested/ambiguous structures.
// ---------------------------------------------------------------------
static bool extractJsonNumber(const String& json, const String& key, double& out) {
    String needle = "\"" + key + "\":";
    int idx = json.indexOf(needle);
    if (idx == -1) return false;
    int start = idx + needle.length();
    int end = start;
    while (end < (int)json.length() &&
           (isDigit(json[end]) || json[end] == '-' || json[end] == '.')) {
        end++;
    }
    if (end == start) return false;
    out = json.substring(start, end).toDouble();
    return true;
}

static bool extractJsonString(const String& json, const String& key, String& out) {
    String needle = "\"" + key + "\":\"";
    int idx = json.indexOf(needle);
    if (idx == -1) return false;
    int start = idx + needle.length();
    int end = json.indexOf('"', start);
    if (end == -1) return false;
    out = json.substring(start, end);
    return true;
}

// ---------------------------------------------------------------------
// Schema-specific convenience wrappers (locked contract, Phase C §3.2)
// ---------------------------------------------------------------------
bool pushLiveData(const SensorReading& r, const GpsFix& gps, const String& deviceId) {
    String path = "/resqnet/" + deviceId + "/live";

    String json = "{";
    json += "\"heartRate\":" + String(r.heartRate) + ",";
    json += "\"spo2\":" + String(r.spo2) + ",";
    json += "\"temperature\":" + String(r.temperature, 2) + ",";
    json += "\"humidity\":" + String(r.humidity, 2) + ",";
    json += "\"gasLevel\":" + String(r.gasLevel) + ",";
    json += "\"motionState\":\"" + String(r.motionState) + "\",";
    json += "\"batteryVoltage\":null,"; // not yet measured — spec §3.7: explicit null, not 0/omitted
    json += "\"latitude\":" + String(gps.valid ? gps.latitude : 0.0, 6) + ",";
    json += "\"longitude\":" + String(gps.valid ? gps.longitude : 0.0, 6) + ",";
    json += "\"lastUpdated\":" + unixTimeMsString();
    json += "}";

    String resp;
    bool ok = firebasePut(path, json, resp);
    if (!ok) Serial.println("[Comms] pushLiveData failed.");
    return ok;
}

bool pushAlert(const AlertEvent& evt, const String& deviceId) {
    // Firebase push-ID semantics: RTDB normally generates the key
    // server-side via its push() mechanism, which isn't directly
    // available over raw REST PUT. Using a millis()-based key here is
    // a documented simplification — unique per boot session, but not
    // guaranteed globally unique across power cycles the way a real
    // push ID is. Acceptable for this prototype; flag in report as a
    // known deviation from spec §13.5's Firebase.RTDB.pushJSON()
    // behavior, which this raw-AT approach cannot replicate exactly.
    String pushId = "alert_" + String((unsigned long)millis());
    String path = "/resqnet/" + deviceId + "/alerts/" + pushId;

    String json = "{";
    json += "\"type\":\"" + String(evt.type) + "\",";
    json += "\"severity\":\"" + String(evt.severity) + "\",";
    char tsBuf[24];
    snprintf(tsBuf, sizeof(tsBuf), "%llu", evt.timestamp);
    json += "\"timestamp\":" + String(tsBuf) + ",";
    json += "\"heartRate\":" + String(evt.reading.heartRate) + ",";
    json += "\"spo2\":" + String(evt.reading.spo2) + ",";
    json += "\"temperature\":" + String(evt.reading.temperature, 2) + ",";
    json += "\"humidity\":" + String(evt.reading.humidity, 2) + ",";
    json += "\"gasLevel\":" + String(evt.reading.gasLevel) + ",";
    json += "\"motionState\":\"" + String(evt.reading.motionState) + "\",";
    json += "\"batteryVoltage\":null,";
    json += "\"latitude\":" + String(evt.gpsValid ? evt.latitude : 0.0, 6) + ",";
    json += "\"longitude\":" + String(evt.gpsValid ? evt.longitude : 0.0, 6);
    json += "}";

    String resp;
    bool ok = firebasePut(path, json, resp);
    if (!ok) Serial.println("[Comms] pushAlert failed.");
    return ok;
}

bool setDeviceOnline(const String& deviceId, bool online) {
    String path = "/resqnet/" + deviceId + "/device";
    String json = "{\"online\":" + String(online ? "true" : "false") +
                  ",\"lastSeen\":" + unixTimeMsString() + "}";
    // NOTE: raw REST has no onDisconnect() equivalent (spec §3.6) — that
    // mechanism is specific to Firebase's persistent SDK connections.
    // Over raw HTTPS/GPRS, "online" can only be set explicitly on each
    // successful comms cycle; there is no automatic server-side flip to
    // false on connection loss. Documented deviation: app's Offline
    // detection now depends entirely on lastSeen going stale, not a
    // guaranteed onDisconnect flip. Worth flagging in the report.
    String resp;
    return firebasePut(path, json, resp);
}

bool checkResetConfig(const String& deviceId, bool& outFlag) {
    String path = "/resqnet/" + deviceId + "/commands/resetConfig";
    String resp;
    if (!firebaseGet(path, resp)) return false;
    outFlag = resp.indexOf("true") != -1;
    return true;
}

bool clearResetConfig(const String& deviceId) {
    String path = "/resqnet/" + deviceId + "/commands/resetConfig";
    String resp;
    return firebasePut(path, "false", resp);
}

bool fetchConfigFromFirebase(const String& deviceId, Config& outConfig) {
    String path = "/resqnet/" + deviceId + "/config";
    String resp;
    if (!firebaseGet(path, resp)) return false;

    double num;
    outConfig.heartRateHigh = extractJsonNumber(resp, "heartRateHigh", num) ? (int)num : DEFAULT_HR_HIGH;
    outConfig.heartRateLow = extractJsonNumber(resp, "heartRateLow", num) ? (int)num : DEFAULT_HR_LOW;
    outConfig.spo2Min = extractJsonNumber(resp, "spo2Min", num) ? (int)num : DEFAULT_SPO2_MIN;
    outConfig.tempHigh = extractJsonNumber(resp, "tempHigh", num) ? (float)num : DEFAULT_TEMP_HIGH;
    outConfig.tempLow = extractJsonNumber(resp, "tempLow", num) ? (float)num : DEFAULT_TEMP_LOW;
    outConfig.gasThreshold = extractJsonNumber(resp, "gasLevel", num) ? (int)num : DEFAULT_GAS_THRESHOLD;
    outConfig.inactivityTimeout = extractJsonNumber(resp, "inactivityTimeout", num) ? (int)num : DEFAULT_INACTIVITY_S;
    outConfig.sosHoldDuration = extractJsonNumber(resp, "sosHoldDuration", num) ? (int)num : DEFAULT_SOS_HOLD_S;

    String s;
    strlcpy(outConfig.contact1, extractJsonString(resp, "contact1", s) ? s.c_str() : "", sizeof(outConfig.contact1));
    strlcpy(outConfig.contact2, extractJsonString(resp, "contact2", s) ? s.c_str() : "", sizeof(outConfig.contact2));
    strlcpy(outConfig.contact3, extractJsonString(resp, "contact3", s) ? s.c_str() : "", sizeof(outConfig.contact3));

    return true;
}

// ---------------------------------------------------------------------
// SMS — plain AT, unrelated to the HTTPS/GPRS path above.
// ---------------------------------------------------------------------
bool sendSms(const String& contact, const String& body) {
    if (contact.length() == 0) return true; // skip empty contacts, not a failure

    sendAT("AT+CMGF=1", 3000, false);
    while (sim800->available()) sim800->read();

    String cmd = "AT+CMGS=\"" + contact + "\"";
    Serial.println("  >> " + cmd);
    sim800->println(cmd);
    delay(500);

    sim800->print(body);
    sim800->write(0x1A); // Ctrl+Z

    String resp = "";
    unsigned long start = millis();
    while (millis() - start < 20000) {
        while (sim800->available()) resp += (char)sim800->read();
        if (resp.indexOf("+CMGS:") != -1 || resp.indexOf("ERROR") != -1) break;
    }
    Serial.println("  << " + resp);

    bool ok = resp.indexOf("+CMGS:") != -1;
    if (!ok) Serial.println("[Comms] SMS to " + contact + " failed.");
    return ok;
}

// ---------------------------------------------------------------------
// Device ID — MAC-derived, per spec §5. Wi-Fi is never used for actual
// connectivity (GPRS only), only to read the burned-in MAC address.
// ---------------------------------------------------------------------
String getDeviceId() {
    WiFi.mode(WIFI_STA);
    delay(100); // WiFi radio needs a brief moment after mode-set before
                // macAddress() reliably returns the real MAC — reading
                // immediately can return all-zeros (confirmed: this is
                // exactly what happened on first integration boot,
                // "Device ID: 000000000000", before this fix).

    uint8_t mac[6];
    WiFi.macAddress(mac);

    // Retry once more if still all-zero — belt and suspenders, since a
    // bad device ID silently breaks every Firebase path (writes go to
    // /resqnet/000000000000/... instead of the real device).
    bool allZero = true;
    for (int i = 0; i < 6; i++) if (mac[i] != 0) { allZero = false; break; }
    if (allZero) {
        Serial.println("[Boot] WARNING — MAC read as all-zeros, retrying after longer delay...");
        delay(300);
        WiFi.macAddress(mac);
    }

    char id[13];
    snprintf(id, sizeof(id), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return String(id);
}