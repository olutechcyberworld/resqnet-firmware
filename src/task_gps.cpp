#include "task_gps.h"
#include "globals.h"
#include "config.h"
#include <esp_task_wdt.h>

// GPS task — implements last-known-location caching, per project design.
//
// DESIGN: g_gpsFix holds the device's last known location and is updated
// ONLY when a genuinely valid new GPS fix is available. It is never
// cleared back to 0,0 on a temporary signal loss — this is intentional
// and correct behavior for a safety device: reporting the last real
// location during a brief GPS dropout is more useful to a responder than
// reporting nothing. At boot, g_gpsFix is initialized once from
// LAST_KNOWN_LATITUDE/LONGITUDE (config.h) so the device always has a
// location to report from the first cycle onward, rather than starting
// at 0,0 until the first live fix arrives.
//
// CURRENT STATUS: live NMEA parsing from the NEO-6M is not yet wired in.
// The module's hardware status is unconfirmed — bring-up testing found
// zero UART toggle activity on its TX line (confirmed via bare
// digitalRead() polling, independent of any UART peripheral config, on
// two different GPIO pairs) despite 3.2V present at the module's own TX
// pin. This is a different, more fundamental symptom than "no fix yet"
// (a functioning module streams NMEA continuously regardless of fix
// status, even indoors) — the vendor's "test outdoors for signal"
// guidance addresses fix acquisition, not this symptom. ESP32 side
// (GPIO16/17, UART2 peripheral) was independently proven fully healthy
// via a hardware loopback test, so the fault is isolated to the module
// or its physical connection. Next step: standalone USB-TTL test of the
// module, bypassing the ESP32 entirely.
//
// Until that's resolved, g_gpsFix simply holds the boot-seeded
// LAST_KNOWN_LATITUDE/LONGITUDE indefinitely, since nothing produces a
// new valid fix to overwrite it with — which is exactly the intended
// fallback behavior, just permanently in that state for now rather than
// only during a temporary real-world signal gap.
//
// SWAP-IN PATH once hardware is confirmed: replace the body of the
// while(true) loop below with TinyGPS++ UART parsing (see commented
// skeleton). No other file needs to change — every other task already
// reads g_gpsFix through the same mutex-protected last-known-value
// contract this stub already implements.

static bool seeded = false;

static void seedLastKnownLocation() {
    xSemaphoreTake(gpsMutex, portMAX_DELAY);
    g_gpsFix.latitude = LAST_KNOWN_LATITUDE;
    g_gpsFix.longitude = LAST_KNOWN_LONGITUDE;
    g_gpsFix.valid = true;
    g_gpsFix.lastFixTime = millis();
    xSemaphoreGive(gpsMutex);

    Serial.println("[GPS] Last-known location seeded at boot from config.h.");
    Serial.println("[GPS] Will persist until a genuinely valid new GPS fix");
    Serial.println("[GPS] overwrites it — live parsing not yet active, so it");
    Serial.println("[GPS] currently holds indefinitely. See task_gps.cpp header.");
    seeded = true;
}

void gpsTaskFn(void* param) {
    esp_task_wdt_add(NULL); // self-subscribe — see resqnet_firmware.ino setup() for why
    while (true) {
        esp_task_wdt_reset(); // subscribed to TWDT — see resqnet_firmware.ino setup()

        if (!seeded) {
            seedLastKnownLocation();
        }

        // ---------------------------------------------------------------
        // LIVE PARSING GOES HERE once the NEO-6M module is confirmed
        // working (see header note above for the required standalone test):
        //
        //   while (gpsSerial.available()) {
        //       gps.encode(gpsSerial.read());
        //   }
        //   if (gps.location.isUpdated() && gps.location.isValid()) {
        //       xSemaphoreTake(gpsMutex, portMAX_DELAY);
        //       g_gpsFix.latitude = gps.location.lat();
        //       g_gpsFix.longitude = gps.location.lng();
        //       g_gpsFix.valid = true;
        //       g_gpsFix.lastFixTime = millis();
        //       xSemaphoreGive(gpsMutex);
        //   }
        //   // Deliberately NO "else" branch that clears g_gpsFix.valid —
        //   // a temporary signal loss should not erase the last known
        //   // location. Only a genuinely valid new fix ever overwrites it.
        // ---------------------------------------------------------------

        vTaskDelay(pdMS_TO_TICKS(5000)); // low priority — no live parsing active yet
    }
}