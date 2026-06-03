#pragma once
// ================================================================
//  WLOG.H — Centralized dual-output logging
//  Writes every message to both Serial AND the connected WiFi
//  telnet client, so the wireless monitor is fully functional.
//
//  INCLUDE THIS BEFORE all other custom headers in maze_robot_v3.ino
//  so that sensors.h / motors.h / movement.h / flood_fill.h can
//  all use WLOG instead of bare Serial calls.
//
//  The WiFiClient `telnetClient` is defined in maze_robot_v3.ino;
//  the extern declaration here lets every header reference it
//  without a circular dependency.
// ================================================================

#include <WiFi.h>

// Forward-declare the global telnet client (defined in .ino)
extern WiFiClient telnetClient;

// WLOG(fmt, ...) — printf-style dual output
// Always writes to Serial. Also writes to the telnet client when
// one is connected, so the wireless monitor sees all debug output.
#define WLOG(fmt, ...) do { \
    Serial.printf(fmt, ##__VA_ARGS__); \
    if (telnetClient && telnetClient.connected()) { \
        char _wbuf[256]; \
        snprintf(_wbuf, sizeof(_wbuf), fmt, ##__VA_ARGS__); \
        telnetClient.print(_wbuf); \
    } \
} while(0)
