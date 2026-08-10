#pragma once
#include "types.h"

// nvs_config.h — boot-time config cache, per Phase C spec §4.

Config defaultConfig();
Config loadConfigFromNVS();       // falls back to defaultConfig() if NVS empty/invalid
void saveConfigToNVS(const Config& cfg);
void eraseNVS();
