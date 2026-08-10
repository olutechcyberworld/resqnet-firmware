#pragma once
// types.h — shared structs, per Phase C spec §7.4

struct SensorReading {
    int heartRate;              // BPM
    int spo2;                   // %
    float temperature;          // C
    float humidity;             // %
    int gasLevel;                // raw ADC (0-4095)
    float accelX, accelY, accelZ; // g
    bool mq2Valid;               // warmup gate
    char motionState[16];        // "normal" | "fall_detected" | "immobile"
    unsigned long timestamp;     // millis()
};

struct GpsFix {
    double latitude;
    double longitude;
    bool valid;
    unsigned long lastFixTime;  // millis()
};

struct AlertEvent {
    char type[32];               // exact string from schema contract, §3.3
    char severity[10];           // "critical" | "warning" | "info"
    SensorReading reading;       // full sensor snapshot at trigger time
    double latitude;
    double longitude;
    bool gpsValid;
    unsigned long long timestamp; // Unix ms (real time once synced via syncTimeFromNetwork();
                                    // 32-bit unsigned long would overflow/wrap on real epoch-ms
                                    // values, which is why this is 64-bit, not millis()-sized)
};

struct Config {
    int heartRateHigh;
    int heartRateLow;
    int spo2Min;
    float tempHigh;
    float tempLow;
    int gasThreshold;
    int inactivityTimeout;  // seconds
    int sosHoldDuration;    // seconds
    char contact1[20];
    char contact2[20];
    char contact3[20];
};