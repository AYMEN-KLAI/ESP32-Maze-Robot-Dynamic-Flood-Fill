#pragma once
#include "config.h"
#include "motors.h"
#include "sensors.h"

// ================================================================
//  MOVEMENT.H - Encoder + gyro movement primitives
// ================================================================

// Set to true by main loop during speed run to skip settle delays
bool speedRunMode = false;

// ---- Gyro-based turn -------------------------------------------
// target_deg > 0 = right turn, < 0 = left turn
void turn_gyro(float target_deg, int speed) {
    int dir = (target_deg > 0) ? 1 : -1;

    if (!gyroOK) {
        enc_reset();
        motorsRunning = true;
        drive(-dir * speed, dir * speed);
        unsigned long t0 = millis();
        while (enc_avg() < PULSES_90) {
            if (millis() - t0 > 3000) break;
            delay(5);
        }
        stop_motors();
        delay(150);
        return;
    }

    delay(100);  // let robot fully stop before starting turn

    float angle = 0.0f;
    unsigned long prev   = micros();
    unsigned long tStart = millis();
    bool slowing  = false;
    bool crawling = false;

    drive(-dir * speed, dir * speed);

    while (fabsf(angle) < fabsf(target_deg)) {
        if (millis() - tStart > 3000) {
            Serial.println("[TURN] timeout - check gyro axis/wiring");
            break;
        }

        mux_select(MUX_CH_IMU);
        int16_t gz = imu_read_gyro_z();
        mux_deselect();

        unsigned long now = micros();
        float dt = (now - prev) * 1e-6f;
        prev = now;

        angle += GYRO_SIGN * ((gz - gyro_bias) / GYRO_SCALE) * dt;

        if (!slowing && fabsf(angle) > fabsf(target_deg) - TURN_SLOW_DEG) {
            drive(-dir * SPEED_TURN_SLOW, dir * SPEED_TURN_SLOW);
            slowing = true;
        }
        if (!crawling && fabsf(angle) > fabsf(target_deg) - TURN_CRAWL_DEG) {
            drive(-dir * SPEED_TURN_CRAWL, dir * SPEED_TURN_CRAWL);
            crawling = true;
        }
    }
    stop_motors();

    if (!speedRunMode) {
        // Keep integrating for 1 second after stop to measure true final angle
        unsigned long settle = millis();
        while (millis() - settle < 1000) {
            mux_select(MUX_CH_IMU);
            int16_t gz = imu_read_gyro_z();
            mux_deselect();
            unsigned long now = micros();
            float dt = (now - prev) * 1e-6f;
            prev = now;
            angle += GYRO_SIGN * ((gz - gyro_bias) / GYRO_SCALE) * dt;
            delay(5);
        }
        Serial.printf("[TURN] actual=%.1f  target=%.0f  overshoot=%.1f\n",
                      angle, target_deg, angle - target_deg);
    } else {
        delay(80);
    }
}

// ---- Straight move with three-correction PID -------------------
//   1. Encoder differential  -> enc_corr
//   2. Gyro heading drift    -> gyro_corr
//   3. ToF lateral centering -> tof_corr
void move_pulses(int speed, long pulses) {
    enc_reset();
    motorsRunning = true;
    unsigned long t0 = millis();

    float heading   = 0.0f;
    unsigned long prev = micros();
    if (gyroOK) mux_select(MUX_CH_IMU);

    int  tof_corr  = 0;
    unsigned long last_tof = 0;

    unsigned long moveTimeout = 2000UL + (unsigned long)pulses * 15UL;
    while (enc_avg() < pulses) {
        if (millis() - t0 > moveTimeout) {
            Serial.println("[MOVE] timeout");
            break;
        }

        // 1. Encoder correction
        noInterrupts();
        long el = encLeft, er = encRight;
        interrupts();
        int enc_corr = constrain((int)(el - er) * 4, -40, 40);

        // 2. Gyro correction
        int gyro_corr = 0;
        if (gyroOK) {
            int16_t gz = imu_read_gyro_z();
            unsigned long now = micros();
            float dt = (now - prev) * 1e-6f;
            prev = now;
            heading -= ((gz - gyro_bias) / GYRO_SCALE) * dt;
            gyro_corr = constrain((int)(heading * 3.0f), -25, 25);
        }

        // 3. ToF centering (~16 Hz)
        if (okLeft && okRight && (millis() - last_tof >= TOF_CENTER_MS)) {
            last_tof = millis();
            uint16_t dL = read_one(tofLeft,  MUX_CH_LEFT);
            uint16_t dR = read_one(tofRight, MUX_CH_RIGHT);
            bool wL = (dL < WALL_DISTANCE);
            bool wR = (dR < WALL_DISTANCE);
            if (wL && wR) {
                tof_corr = constrain((int)((dL - dR) * TOF_CENTER_GAIN),
                                     -TOF_CENTER_CAP, TOF_CENTER_CAP);
            } else if (wL) {
                tof_corr = constrain((int)((dL - 200) * TOF_CENTER_GAIN),
                                     -TOF_CENTER_CAP, TOF_CENTER_CAP);
            } else if (wR) {
                tof_corr = constrain((int)((200 - dR) * TOF_CENTER_GAIN),
                                     -TOF_CENTER_CAP, TOF_CENTER_CAP);
            } else {
                tof_corr = 0;
            }
            if (gyroOK) { mux_select(MUX_CH_IMU); prev = micros(); }
        }

        if (digitalRead(PIN_BUTTON) == LOW) {
            if (gyroOK) mux_deselect();
            stop_motors();
            // signal main loop to handle pause
            extern void check_pause();
            check_pause();
            motorsRunning = true;  // restore after pause (encoders need this)
            // restart timing to avoid dt spike after resume
            if (gyroOK) { mux_select(MUX_CH_IMU); prev = micros(); }
            t0 = millis();  // reset timeout
        }
        int total = enc_corr + gyro_corr + tof_corr;
        drive(speed + total, speed - total - MOTOR_BIAS);
        delay(2);
    }

    if (gyroOK) mux_deselect();
    drive(-BRAKE_SPEED, -BRAKE_SPEED);
    delay(BRAKE_MS);
    stop_motors();
    delay(250);
}

// ---- Public movement API ---------------------------------------
void move_forward() {
    Serial.printf("[MOVE] forward (%d pulses)\n", PULSES_PER_CELL);
    move_pulses(SPEED_NORMAL, PULSES_PER_CELL);
}

void turn_left()   { Serial.println("[TURN] left 90");   turn_gyro(-90.0f,  SPEED_TURN); }
void turn_right()  { Serial.println("[TURN] right 90");  turn_gyro( 90.0f,  SPEED_TURN); }
void turn_around() { Serial.println("[TURN] 180");       turn_gyro(180.0f,  SPEED_TURN); }
