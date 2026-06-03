#pragma once
#include <Wire.h>
#include "VL53L0X.h"
#include "config.h"

// ================================================================
//  SENSORS.H - PCA9548A mux + 4x VL53L0X + MPU9250 gyro
//  HAL identical to maze_robot_simple.
// ================================================================

// ---- MUX helpers -----------------------------------------------
void mux_select(uint8_t ch) {
    Wire.beginTransmission(MUX_ADDR);
    Wire.write(1 << ch);
    Wire.endTransmission();
}

void mux_deselect() {
    Wire.beginTransmission(MUX_ADDR);
    Wire.write(0x00);
    Wire.endTransmission();
}

// ---- VL53L0X ---------------------------------------------------
VL53L0X tofFront, tofLeft, tofRight, tofRear;
bool okFront = false, okLeft = false, okRight = false, okRear = false;

uint16_t distFront = 9999;
uint16_t distLeft  = 9999;
uint16_t distRight = 9999;
uint16_t distRear  = 9999;

static bool _init_one(VL53L0X &tof, uint8_t ch, const char *name) {
    mux_select(ch);
    delay(10);
    if (tof.init()) {
        tof.setTimeout(200);
        tof.setMeasurementTimingBudget(25000);
        tof.startContinuous(30);
        Serial.printf("[TOF] %s OK (ch%d)\n", name, ch);
        mux_deselect();
        return true;
    }
    Serial.printf("[TOF] %s FAIL (ch%d)\n", name, ch);
    mux_deselect();
    return false;
}

void sensors_init() {
    Wire.beginTransmission(MUX_ADDR);
    if (Wire.endTransmission() != 0) {
        Serial.printf("[MUX] NOT FOUND at 0x%02X\n", MUX_ADDR);
        return;
    }
    Serial.printf("[MUX] PCA9548A at 0x%02X\n", MUX_ADDR);
    okFront = _init_one(tofFront, MUX_CH_FRONT, "FRONT");
    okLeft  = _init_one(tofLeft,  MUX_CH_LEFT,  "LEFT" );
    okRight = _init_one(tofRight, MUX_CH_RIGHT, "RIGHT");
    okRear  = _init_one(tofRear,  MUX_CH_REAR,  "REAR" );
    Serial.printf("[TOF] %d/4 sensors ready\n",
                  okFront + okLeft + okRight + okRear);
}

// Read one sensor through its mux channel (leaves mux deselected).
static uint16_t read_one(VL53L0X &tof, uint8_t ch) {
    mux_select(ch);
    uint16_t d = tof.readRangeContinuousMillimeters();
    bool to    = tof.timeoutOccurred();
    mux_deselect();
    return (to || d > 2000) ? 9999 : d;
}

void sensors_update() {
    if (okFront) distFront = read_one(tofFront, MUX_CH_FRONT);
    if (okLeft)  distLeft  = read_one(tofLeft,  MUX_CH_LEFT);
    if (okRight) distRight = read_one(tofRight, MUX_CH_RIGHT);
    if (okRear)  distRear  = read_one(tofRear,  MUX_CH_REAR);
}

bool wall_front() { return distFront < WALL_DISTANCE; }
bool wall_left()  { return distLeft  < WALL_DISTANCE; }
bool wall_right() { return distRight < WALL_DISTANCE; }
bool wall_rear()  { return distRear  < WALL_DISTANCE; }

// ---- MPU9250 Gyroscope (mux CH4) --------------------------------
bool  gyroOK    = false;
float gyro_bias = 0.0f;

static void _imu_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg); Wire.write(val);
    Wire.endTransmission();
}

// Must be called with MUX_CH_IMU already selected.
static int16_t imu_read_gyro_z() {
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(IMU_GYRO_Z_H);
    Wire.endTransmission(false);
    Wire.requestFrom(IMU_ADDR, 2);
    return ((int16_t)Wire.read() << 8) | Wire.read();
}

void gyro_init() {
    mux_select(MUX_CH_IMU);
    delay(10);
    Wire.beginTransmission(IMU_ADDR);
    if (Wire.endTransmission() != 0) {
        Serial.println("[IMU] NOT FOUND");
        mux_deselect();
        return;
    }
    _imu_write(IMU_PWR_REG,  0x00);   // wake up
    delay(100);
    _imu_write(IMU_GYRO_CFG, 0x00);   // +/-250 deg/s
    delay(10);

    Serial.println("[IMU] Calibrating (keep still)...");
    long sum = 0;
    for (int i = 0; i < 200; i++) { sum += imu_read_gyro_z(); delay(2); }
    gyro_bias = sum / 200.0f;
    gyroOK = true;
    Serial.printf("[IMU] Ready  bias=%.1f LSB\n", gyro_bias);
    mux_deselect();
}

// Re-calibrate gyro bias after motors have warmed up
void gyro_recalibrate() {
    mux_select(MUX_CH_IMU);
    long sum = 0;
    for (int i = 0; i < 200; i++) { sum += imu_read_gyro_z(); delay(2); }
    gyro_bias = sum / 200.0f;
    Serial.printf("[IMU] Recal  bias=%.1f LSB\n", gyro_bias);
    mux_deselect();
}
