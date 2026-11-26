#pragma once
// Stand-in for the gitignored src/config_secrets.h so config.h compiles in the
// [env:native] host test build. The tests use none of these values.
#define AP_PASS ""
#define SUPABASE_KEY ""
#define MQTT_USER ""
#define MQTT_PASS ""
