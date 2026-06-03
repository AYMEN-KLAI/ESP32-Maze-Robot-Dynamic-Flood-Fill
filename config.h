#pragma once

// ================================================================
//  CONFIG.H - Maze Robot v3
//  ESP32-WROOM-32D, L298N x2, 4x DC Gearmotor
//  4x VL53L0X via PCA9548A I2C mux, MPU9250 gyro on mux CH4
//
//  TUNE BEFORE EACH RUN:
//    PULSES_PER_CELL  adjust until robot moves exactly 400mm
//    PULSES_90        run 4x90deg, adjust until net rotation = 360deg
//    MOTOR_BIAS       adjust until robot drives straight (start at 0, tune up)
//    GOAL_X / GOAL_Y  set to the finish cell
// ================================================================

// ---- Maze parameters -------------------------------------------
#define MAZE_SIZE    3     // 7x7 = cells 0..6 in each axis
#define START_X      2
#define START_Y      0
#define GOAL_X       1     // !! SET TO YOUR ACTUAL GOAL CELL !!
#define GOAL_Y       1
#define GOAL_MULTI   0     // 1 = 2x2 centre goal (cells GOAL_X..X+1, GOAL_Y..Y+1)

// ---- I2C -------------------------------------------------------
#define PIN_SDA      21
#define PIN_SCL      22

// ---- PCA9548A mux (A0/A1/A2 -> GND -> addr 0x70) ---------------
#define MUX_ADDR      0x70
#define MUX_CH_FRONT  0
#define MUX_CH_RIGHT  1
#define MUX_CH_LEFT   2
#define MUX_CH_REAR   3
#define MUX_CH_IMU    4

// ---- Motors L298N #1 -------------------------------------------
#define PIN_M1_IN1   25
#define PIN_M1_IN2   26
#define PIN_M1_ENA   27
#define PIN_M2_IN3   14
#define PIN_M2_IN4   16
#define PIN_M2_ENB   17

// ---- Motors L298N #2 -------------------------------------------
#define PIN_M3_IN1   19
#define PIN_M3_IN2   18
#define PIN_M3_ENA   23
#define PIN_M4_IN3    5
#define PIN_M4_IN4    4
#define PIN_M4_ENB   13

// ---- Encoders (one per side) -----------------------------------
// NOTE: GPIO 34 has no internal pull-up — requires external 10k pull-up resistor
#define PIN_ENC_LEFT   34
#define PIN_ENC_RIGHT  32

// ---- Button & LED ----------------------------------------------
// NOTE: GPIO 0 is a strapping pin — do NOT hold during power-on (triggers flash mode)
#define PIN_BUTTON    0
#define PIN_LED       2

// ---- Speed (0-255 PWM) -----------------------------------------
#define SPEED_NORMAL  200
#define SPEED_TURN    200
#define SPEED_MIN     110
#define MOTOR_BIAS     90   // static correction for left/right speed mismatch; tune 0-30

// ---- Encoder calibration ---------------------------------------
#define CELL_MM         400
#define WHEEL_CIRC_MM   204
#define PULSES_PER_REV  600
#define PULSES_PER_CELL 165    // !! RECALIBRATE with TEST_MOVE !!
#define PULSES_90       277   // !! RECALIBRATE with TEST_SPIN !!

// ---- Wall detection --------------------------------------------
#define WALL_DISTANCE   200   // mm; below this = wall present

// ---- ToF lateral centering -------------------------------------
#define TOF_CENTER_MS    60
#define TOF_CENTER_GAIN  0.3f
#define TOF_CENTER_CAP   30

// ---- Encoder ISR debounce --------------------------------------
#define MIN_PULSE_US  3000

// ---- LEDC PWM --------------------------------------------------
#define LEDC_FREQ   1000
#define LEDC_RES       8

// ---- MPU9250 ---------------------------------------------------
#define IMU_ADDR      0x69
#define IMU_PWR_REG   0x6B
#define IMU_GYRO_CFG  0x1B
#define IMU_GYRO_Z_H  0x47
#define GYRO_SCALE    131.0f

// ---- Gyro turn tuning ------------------------------------------
// GYRO_SIGN: flip to +1 if robot turns the OPPOSITE direction to commanded.
#define GYRO_SIGN      -1

// Stage 1: coarse slowdown
#define TURN_SLOW_DEG    12.0f
#define SPEED_TURN_SLOW  110

// Stage 2: fine crawl for last few degrees (must be >= SPEED_MIN)
#define TURN_CRAWL_DEG   0.0f
#define SPEED_TURN_CRAWL 110


// ---- Brake pulse -----------------------------------------------
#define BRAKE_SPEED  80
#define BRAKE_MS     55

// ---- WiFi Access Point -----------------------------------------
#define WIFI_SSID  "MazeRobot"
#define WIFI_PASS  "12345678"
