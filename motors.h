#pragma once
#include "config.h"

// ================================================================
//  MOTORS.H - Motor control + encoder ISRs
//  drive(a, b): first arg = M3/M4 side, second arg = M1/M2 side.
//  On THIS robot, M3/M4 is the physical RIGHT side and M1/M2 is
//  the physical LEFT side (confirmed by hardware testing).
// ================================================================

volatile long encLeft  = 0;
volatile long encRight = 0;
volatile bool motorsRunning = false;   // volatile: read inside ISR

void IRAM_ATTR isr_LEFT() {
    if (!motorsRunning) return;
    static uint32_t last = 0;
    uint32_t now = micros();
    if (now - last > MIN_PULSE_US) { encLeft++; last = now; }
}
void IRAM_ATTR isr_RIGHT() {
    if (!motorsRunning) return;
    static uint32_t last = 0;
    uint32_t now = micros();
    if (now - last > MIN_PULSE_US) { encRight++; last = now; }
}

void encoders_init() {
    // GPIO 34 has no internal pull-up on ESP32 — needs external 10k pull-up
    pinMode(PIN_ENC_LEFT,  INPUT);
    pinMode(PIN_ENC_RIGHT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT),  isr_LEFT,  RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT), isr_RIGHT, RISING);
    Serial.println("[ENC] Ready");
}

long enc_avg() {
    noInterrupts();
    long v = (encLeft + encRight) / 2;
    interrupts();
    return v;
}

void enc_reset() {
    noInterrupts();
    encLeft = encRight = 0;
    interrupts();
}

// ----------------------------------------------------------------
void motors_init() {
    pinMode(PIN_M1_IN1, OUTPUT); digitalWrite(PIN_M1_IN1, LOW);
    pinMode(PIN_M1_IN2, OUTPUT); digitalWrite(PIN_M1_IN2, LOW);
    pinMode(PIN_M2_IN3, OUTPUT); digitalWrite(PIN_M2_IN3, LOW);
    pinMode(PIN_M2_IN4, OUTPUT); digitalWrite(PIN_M2_IN4, LOW);
    pinMode(PIN_M3_IN1, OUTPUT); digitalWrite(PIN_M3_IN1, LOW);
    pinMode(PIN_M3_IN2, OUTPUT); digitalWrite(PIN_M3_IN2, LOW);
    pinMode(PIN_M4_IN3, OUTPUT); digitalWrite(PIN_M4_IN3, LOW);
    pinMode(PIN_M4_IN4, OUTPUT); digitalWrite(PIN_M4_IN4, LOW);

    // Core 3.x pin-based LEDC API
    ledcAttach(PIN_M1_ENA, LEDC_FREQ, LEDC_RES);
    ledcAttach(PIN_M2_ENB, LEDC_FREQ, LEDC_RES);
    ledcAttach(PIN_M3_ENA, LEDC_FREQ, LEDC_RES);
    ledcAttach(PIN_M4_ENB, LEDC_FREQ, LEDC_RES);

    ledcWrite(PIN_M1_ENA, 0);
    ledcWrite(PIN_M2_ENB, 0);
    ledcWrite(PIN_M3_ENA, 0);
    ledcWrite(PIN_M4_ENB, 0);

    Serial.println("[MOT] Ready");
}

// positive = forward, negative = backward, 0 = coast/brake
void drive(int left, int right) {
    // "left" param drives M3/M4 (physical RIGHT side on this robot)
    // "right" param drives M1/M2 (physical LEFT side on this robot)
    if (left > 0) {
        digitalWrite(PIN_M3_IN1, HIGH); digitalWrite(PIN_M3_IN2, LOW);
        digitalWrite(PIN_M4_IN3, HIGH); digitalWrite(PIN_M4_IN4, LOW);
    } else if (left < 0) {
        digitalWrite(PIN_M3_IN1, LOW);  digitalWrite(PIN_M3_IN2, HIGH);
        digitalWrite(PIN_M4_IN3, LOW);  digitalWrite(PIN_M4_IN4, HIGH);
        left = -left;
    } else {
        digitalWrite(PIN_M3_IN1, LOW); digitalWrite(PIN_M3_IN2, LOW);
        digitalWrite(PIN_M4_IN3, LOW); digitalWrite(PIN_M4_IN4, LOW);
    }
    ledcWrite(PIN_M3_ENA, constrain(left,  0, 255));
    ledcWrite(PIN_M4_ENB, constrain(left,  0, 255));

    if (right > 0) {
        digitalWrite(PIN_M1_IN1, HIGH); digitalWrite(PIN_M1_IN2, LOW);
        digitalWrite(PIN_M2_IN3, HIGH); digitalWrite(PIN_M2_IN4, LOW);
    } else if (right < 0) {
        digitalWrite(PIN_M1_IN1, LOW);  digitalWrite(PIN_M1_IN2, HIGH);
        digitalWrite(PIN_M2_IN3, LOW);  digitalWrite(PIN_M2_IN4, HIGH);
        right = -right;
    } else {
        digitalWrite(PIN_M1_IN1, LOW); digitalWrite(PIN_M1_IN2, LOW);
        digitalWrite(PIN_M2_IN3, LOW); digitalWrite(PIN_M2_IN4, LOW);
    }
    ledcWrite(PIN_M1_ENA, constrain(right, 0, 255));
    ledcWrite(PIN_M2_ENB, constrain(right, 0, 255));
}

void stop_motors() {
    motorsRunning = false;
    drive(0, 0);
}
