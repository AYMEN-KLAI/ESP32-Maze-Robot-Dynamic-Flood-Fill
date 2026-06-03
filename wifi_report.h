#pragma once
#include <WiFi.h>
#include <WebServer.h>
#include "config.h"

static WebServer _wifiServer(80);
static String    _wifiStatus = "READY";
static int       _wifiSteps  = 0;
static int       _wifiRun    = 0;

static void _handleRoot() {
    bool isGoal  = (_wifiStatus == "GOAL REACHED");
    bool isStuck = (_wifiStatus == "STUCK");

    String color = isGoal ? "#22c55e" : isStuck ? "#ef4444" : "#94a3b8";

    String runLabel;
    if (_wifiRun == 1) runLabel = "1st try";
    else if (_wifiRun == 2) runLabel = "2nd try";
    else if (_wifiRun == 3) runLabel = "3rd try";
    else if (_wifiRun > 3)  runLabel = String(_wifiRun) + "th try";

    String html =
        "<!DOCTYPE html><html><head>"
        "<meta http-equiv='refresh' content='2'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<style>"
        "body{margin:0;font-family:sans-serif;background:#0f172a;color:#f1f5f9;"
        "display:flex;flex-direction:column;align-items:center;justify-content:center;"
        "min-height:100vh;text-align:center;}"
        "h1{font-size:1.4em;color:#94a3b8;margin-bottom:8px;}"
        ".run{font-size:1.1em;color:#f59e0b;margin-bottom:24px;}"
        ".status{font-size:2.8em;font-weight:700;color:" + color + ";}"
        ".steps{font-size:1.2em;color:#94a3b8;margin-top:16px;}"
        "</style></head><body>"
        "<h1>Maze Robot</h1>";

    if (_wifiRun > 0)
        html += "<div class='run'>" + runLabel + "</div>";

    html += "<div class='status'>" + _wifiStatus + "</div>";

    if (isGoal)
        html += "<div class='steps'>Steps: " + String(_wifiSteps) + "</div>";

    html += "</body></html>";
    _wifiServer.send(200, "text/html", html);
}

void wifi_init() {
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    _wifiServer.on("/", _handleRoot);
    _wifiServer.begin();
    Serial.printf("[WIFI] SSID: %s  IP: %s\n",
                  WIFI_SSID, WiFi.softAPIP().toString().c_str());
}

void wifi_set(const char* status, int steps = 0) {
    _wifiStatus = status;
    _wifiSteps  = steps;
}

void wifi_new_run() {
    _wifiRun++;
    _wifiStatus = "RUNNING";
    _wifiSteps  = 0;
}

void wifi_handle() {
    _wifiServer.handleClient();
}
