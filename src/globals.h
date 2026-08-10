#pragma once
#include <Arduino.h>
#include "types.h"

// globals.h — shared IPC handles, per Phase C spec §7.
// Defined (allocated) in resqnet_firmware.ino; declared extern here so
// every task file can reference the same instances.

extern QueueHandle_t sensorQueue;          // Sense -> Decision, depth 1
extern QueueHandle_t alertQueue_Actuator;  // Decision/SOS -> Actuator, depth 4
extern QueueHandle_t alertQueue_Comms;     // Decision/SOS -> Comms, depth 4

extern SemaphoreHandle_t gpsMutex;         // protects g_gpsFix
extern SemaphoreHandle_t configMutex;      // protects g_config

extern volatile bool g_alertActive;         // Writer: Decision. Reader: Comms (pendingReset gate)
extern volatile bool g_commsTransmitting;   // Writer: Comms. Reader: Actuator (LED blue state)
extern volatile bool g_mq2Valid;            // Writer: Sense. Reader: Decision

extern GpsFix g_gpsFix;      // protected by gpsMutex
extern Config g_config;      // protected by configMutex
extern SensorReading g_lastSensorReading; // cached snapshot for SOS task, updated by Sense

extern String g_deviceId;    // derived once at boot from MAC address

extern TaskHandle_t sosTaskHandle; // needed by the ISR to notify the SOS task
