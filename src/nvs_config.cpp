#include "nvs_config.h"
#include "config.h"
#include <Preferences.h>

static Preferences prefs;

Config defaultConfig() {
    Config cfg;
    cfg.heartRateHigh = DEFAULT_HR_HIGH;
    cfg.heartRateLow = DEFAULT_HR_LOW;
    cfg.spo2Min = DEFAULT_SPO2_MIN;
    cfg.tempHigh = DEFAULT_TEMP_HIGH;
    cfg.tempLow = DEFAULT_TEMP_LOW;
    cfg.gasThreshold = DEFAULT_GAS_THRESHOLD;
    cfg.inactivityTimeout = DEFAULT_INACTIVITY_S;
    cfg.sosHoldDuration = DEFAULT_SOS_HOLD_S;
    strlcpy(cfg.contact1, "", sizeof(cfg.contact1));
    strlcpy(cfg.contact2, "", sizeof(cfg.contact2));
    strlcpy(cfg.contact3, "", sizeof(cfg.contact3));
    return cfg;
}

Config loadConfigFromNVS() {
    prefs.begin("resqnet_cfg", true);
    bool valid = prefs.getBool("nvs_ok", false);
    if (!valid) {
        prefs.end();
        Serial.println("[NVS] empty/invalid — using defaults until Comms task fetches from Firebase.");
        return defaultConfig();
    }

    Config cfg;
    cfg.heartRateHigh     = prefs.getInt("hr_high",    DEFAULT_HR_HIGH);
    cfg.heartRateLow      = prefs.getInt("hr_low",     DEFAULT_HR_LOW);
    cfg.spo2Min           = prefs.getInt("spo2_min",   DEFAULT_SPO2_MIN);
    cfg.tempHigh          = prefs.getFloat("temp_high", DEFAULT_TEMP_HIGH);
    cfg.tempLow           = prefs.getFloat("temp_low",  DEFAULT_TEMP_LOW);
    cfg.gasThreshold      = prefs.getInt("gas_thresh", DEFAULT_GAS_THRESHOLD);
    cfg.inactivityTimeout = prefs.getInt("inact_to",   DEFAULT_INACTIVITY_S);
    cfg.sosHoldDuration   = prefs.getInt("sos_hold",   DEFAULT_SOS_HOLD_S);
    String c1 = prefs.getString("contact1", "");
    String c2 = prefs.getString("contact2", "");
    String c3 = prefs.getString("contact3", "");
    strlcpy(cfg.contact1, c1.c_str(), sizeof(cfg.contact1));
    strlcpy(cfg.contact2, c2.c_str(), sizeof(cfg.contact2));
    strlcpy(cfg.contact3, c3.c_str(), sizeof(cfg.contact3));
    prefs.end();

    Serial.println("[NVS] loaded cached config.");
    return cfg;
}

void saveConfigToNVS(const Config& cfg) {
    prefs.begin("resqnet_cfg", false);
    prefs.putInt("hr_high",    cfg.heartRateHigh);
    prefs.putInt("hr_low",     cfg.heartRateLow);
    prefs.putInt("spo2_min",   cfg.spo2Min);
    prefs.putFloat("temp_high", cfg.tempHigh);
    prefs.putFloat("temp_low",  cfg.tempLow);
    prefs.putInt("gas_thresh", cfg.gasThreshold);
    prefs.putInt("inact_to",   cfg.inactivityTimeout);
    prefs.putInt("sos_hold",   cfg.sosHoldDuration);
    prefs.putString("contact1", cfg.contact1);
    prefs.putString("contact2", cfg.contact2);
    prefs.putString("contact3", cfg.contact3);
    prefs.putBool("nvs_ok", true);
    prefs.end();
    Serial.println("[NVS] config saved.");
}

void eraseNVS() {
    prefs.begin("resqnet_cfg", false);
    prefs.clear();
    prefs.end();
    Serial.println("[NVS] erased.");
}
