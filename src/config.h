#pragma once
// config.h — pin assignments, timing, defaults
// Per Phase C spec §2.1/§11 and today's hardware-bringup findings.

// I2C — shared bus, sole owner = Sense task
#define PIN_SDA         21
#define PIN_SCL         22

// ADC — MQ-2 (input only, no pinMode needed but set for clarity)
#define PIN_MQ2         34

// UART2 — GPS (currently unused electrically; task is stubbed, see task_gps.cpp)
#define PIN_GPS_RX      16
#define PIN_GPS_TX      17

// UART1 — SIM800L
#define PIN_SIM_RX      26
#define PIN_SIM_TX      27
#define PIN_SIM_RST     23   // idle HIGH, pulse LOW to hard-reset

// Actuators
#define PIN_BUZZER      4
#define PIN_LED_R       5    // classic 3-pin common-cathode RGB — was single-wire WS2812 on GPIO5
#define PIN_LED_G       25   // new pin — GPIO25 is free, non-strapping, safe for general output
#define PIN_LED_B       33   // new pin — GPIO33 is free, non-strapping, safe for general output
#define PIN_VIBRATION   18

// SOS
#define PIN_SOS         19

// Timing
#define SENSE_INTERVAL_MS       1000
#define LIVE_PUSH_INTERVAL_MS   10000
#define MQ2_WARMUP_MS           20000
#define INACTIVITY_ARM_TIMEOUT_MS  (5UL * 60UL * 1000UL)  // force-arm inactivity monitoring
                                                            // after 5 min with zero motion, even
                                                            // if device is never "put on" — covers
                                                            // reboot-while-worn edge case. Not yet
                                                            // measured against real setup timing;
                                                            // see task_sense.cpp header comment.


#define MQ2_STABILITY_WINDOW_SIZE  5     // consecutive readings checked for stability
#define MQ2_STABILITY_BAND         8     // max allowed spread (ADC counts) within the window —
                                          // real settled baseline wobbled ~3-6 counts on bench
                                          // (see calibration session logs), 8 gives margin without
                                          // being so loose it accepts a still-moving signal
#define MQ2_MAX_WARMUP_MS  (20UL * 60UL * 1000UL)  // hard ceiling — force-valid if never
                                          // stabilizes by 20 min. Real worst-case settle observed
                                          // was ~15 min; this only exists to catch a genuinely
                                          // faulty sensor, not to shortcut normal warm-up
// Defaults — used if NVS and Firebase are both unavailable at boot
#define DEFAULT_HR_HIGH         130
#define DEFAULT_HR_LOW          45
#define DEFAULT_SPO2_MIN        90
#define DEFAULT_TEMP_HIGH       50.0f
#define DEFAULT_TEMP_LOW        5.0f
#define DEFAULT_GAS_THRESHOLD   700
#define DEFAULT_INACTIVITY_S    60
#define DEFAULT_SOS_HOLD_S      3

// GSM/carrier — hardcoded for prototype (not part of Firebase schema)
#define GSM_APN "internet"

// MAX30102 heart-rate detection tuning
#define MAX30102_FINGER_THRESHOLD  50000  // IR value above which we assume finger contact
#define MAX30102_RATE_ARRAY_SIZE   4       // number of IBI samples averaged for BPM
#define MAX30102_DRAIN_BUDGET_MS  700  // ms of the 1000ms Sense cycle spent
                                        // burst-draining the MAX30102 FIFO —
                                        // first-pass estimate, tune during
                                        // Phase 11 profiling (spec §20)

// LAST-KNOWN location — seeded once at boot so the device always reports
// a location, per project design: the GPS task treats this exactly like
// a real last-known-fix cache (see task_gps.cpp) — it is never reset to
// 0,0, and is only ever overwritten by a genuinely valid new GPS fix once
// live NMEA parsing is active. Set this to your actual test/demo location.
#define LAST_KNOWN_LATITUDE   6.5244   // TODO: set to actual device location
#define LAST_KNOWN_LONGITUDE  3.3792   // TODO: set to actual device location

// Comms task timing (deferred values per spec §20 — these are first-pass
// estimates from today's bring-up, NOT yet measured worst-case on the
// bench under load. Revisit once Phase 11 integration testing begins.)
#define AT_COMMAND_TIMEOUT_MS      8000
#define CIPSTART_TIMEOUT_MS        20000
#define HTTPS_RESPONSE_TIMEOUT_MS  15000
#define SIM_RST_PULSE_MS           300