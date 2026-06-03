/*
 * ================================================================
 *  MAZE ROBOT v3 - Dynamic Flood Fill
 *  ESP32-WROOM-32D, L298N x2, 4x DC Gearmotor, 2x Encoder
 *  4x VL53L0X via PCA9548A mux, MPU9250 gyro on mux CH4
 *
 *  ALGORITHM
 *  At every cell transition the robot:
 *    1. Reads all 4 ToF sensors -> records any new walls.
 *    2. If a new wall was found -> re-runs flood fill.
 *    3. Moves to accessible neighbour with lowest distance.
 *    4. Stops when flood distance == 0 (goal reached).
 *
 *  CONFIGURE in config.h:
 *    START_X / START_Y    robot start cell
 *    GOAL_X  / GOAL_Y     target cell (GOAL_MULTI=1 for 2x2 centre)
 *    PULSES_PER_CELL       calibrate with TEST_MOVE
 *    PULSES_90             calibrate with TEST_SPIN (4x90deg = 360)
 *    MOTOR_BIAS            tune until robot drives straight
 *
 *  WIFI: ESP32 creates hotspot "MazeRobot" (pass: 12345678)
 *    Open browser -> 192.168.4.1 to see run status live.
 * ================================================================
 */

#include <Wire.h>
#include "VL53L0X.h"
#include "config.h"
#include "motors.h"
#include "sensors.h"
#include "movement.h"
#include "flood_fill.h"
#include "wifi_report.h"

// Set one flag to 1 to run that diagnostic; all 0 = maze mode
#define TEST_MOTORS   0
#define TEST_ENCODERS 0
#define TEST_SENSOR   0
#define TEST_MOVE     0
#define TEST_SPIN     0
#define TEST_SQUARE   1

// ================================================================
//  DIAGNOSTIC TESTS
// ================================================================

void run_test_motors() {
    Serial.println("\n=== TEST MOTORS ===");
    struct { const char *n; int in1, in2, en; } M[] = {
        {"M3 FL", PIN_M3_IN1, PIN_M3_IN2, PIN_M3_ENA},
        {"M4 RL", PIN_M4_IN3, PIN_M4_IN4, PIN_M4_ENB},
        {"M1 FR", PIN_M1_IN1, PIN_M1_IN2, PIN_M1_ENA},
        {"M2 RR", PIN_M2_IN3, PIN_M2_IN4, PIN_M2_ENB},
    };
    for (auto &m : M) {
        Serial.printf("[TEST] %s\n", m.n);
        digitalWrite(m.in1, HIGH); digitalWrite(m.in2, LOW);
        ledcWrite(m.en, SPEED_NORMAL);
        delay(1000);
        digitalWrite(m.in1, LOW); ledcWrite(m.en, 0);
        delay(500);
    }
    Serial.println("[TEST] All together 2s");
    drive(SPEED_NORMAL, SPEED_NORMAL); delay(2000); stop_motors();
    Serial.println("[TEST] Done. Any backward wheel -> swap its motor wires.");
}

void run_test_encoders() {
    Serial.println("\n=== TEST ENCODERS ===");
    Serial.println("Spin wheels by hand - counts must increase.");
    motorsRunning = true;
    enc_reset();
    unsigned long t0 = millis();
    while (millis() - t0 < 10000) {
        Serial.printf("[ENC] L:%6ld  R:%6ld\n", encLeft, encRight);
        delay(500);
    }
    motorsRunning = false;
}

void run_test_sensor() {
    Serial.println("\n=== TEST SENSORS ===");
    unsigned long t0 = millis();
    while (millis() - t0 < 10000) {
        sensors_update();
        Serial.printf("[TOF] F:%4u L:%4u R:%4u B:%4u  W:%s%s%s%s\n",
            distFront, distLeft, distRight, distRear,
            wall_front()?"F":"_", wall_left()?"L":"_",
            wall_right()?"R":"_", wall_rear()?"B":"_");
        delay(200);
    }
}

void run_test_move() {
    Serial.println("\n=== TEST MOVE ===");
    Serial.println("Robot should travel exactly one cell (400mm).");
    move_forward();
    Serial.printf("[TEST] L:%ld R:%ld avg:%ld target:%d\n",
                  encLeft, encRight, enc_avg(), PULSES_PER_CELL);
}

void motor_warmup() {
    gyro_recalibrate();  // fresh bias before run
}

void run_test_square() {
    motor_warmup();
    Serial.println("\n=== TEST SQUARE (4 x forward+left) ===");
    // forward, left, forward, left, forward, left, forward, left = back to start
    for (int i = 1; i <= 4; i++) {
        Serial.printf("[SQUARE] side %d/4\n", i);
        move_forward();
        delay(300);
        turn_left();
        delay(300);
    }
    Serial.println("[TEST] Done. Robot must be back at start, facing original direction.");
}

void run_test_spin() {
    motor_warmup();
    Serial.println("\n=== TEST SPIN (4 x 90 deg) ===");
    for (int i = 1; i <= 4; i++) {
        Serial.printf("[SPIN] %d/4\n", i);
        turn_right();
        delay(500);
    }
    Serial.println("[TEST] Done. Robot must face the same direction as start.");
}

// ================================================================
//  SETUP & LOOP
// ================================================================

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=================================");
    Serial.println("  MAZE ROBOT v3 - FLOOD FILL");
    Serial.println("=================================\n");

    pinMode(PIN_LED,    OUTPUT); digitalWrite(PIN_LED, LOW);
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);

    motors_init();
    encoders_init();
    gyro_init();
    sensors_init();
    wifi_init();

    if (TEST_MOTORS)   { run_test_motors();   while (1); }
    if (TEST_ENCODERS) { run_test_encoders(); while (1); }
    if (TEST_SENSOR)   { run_test_sensor();   while (1); }
    if (TEST_MOVE)     { run_test_move();     while (1); }
    if (TEST_SPIN)     { run_test_spin();     while (1); }
    if (TEST_SQUARE)   { run_test_square();   while (1); }

    initMaze();

    Serial.println("\nAll systems ready.");
    Serial.printf("Start=(%d,%d)  Goal=(%d,%d)%s\n",
                  START_X, START_Y, GOAL_X, GOAL_Y,
                  GOAL_MULTI ? "+2x2" : "");
    Serial.println("Press button to start run.\n");
    digitalWrite(PIN_LED, HIGH);
}

static int  _runNumber   = 0;
static bool _mazeKnown   = false;
static bool _paused      = false;

void check_pause() {
    if (digitalRead(PIN_BUTTON) != LOW) return;
    delay(50);
    if (digitalRead(PIN_BUTTON) != LOW) return;
    while (digitalRead(PIN_BUTTON) == LOW) { wifi_handle(); delay(10); }
    // Button released — now paused
    stop_motors();
    _paused = true;
    wifi_set("PAUSED");
    Serial.println("[NAV] PAUSED — press button to resume");
    digitalWrite(PIN_LED, HIGH);
    // Wait for second press to resume
    while (true) {
        wifi_handle();
        if (digitalRead(PIN_BUTTON) != LOW) { delay(10); continue; }
        delay(50);
        if (digitalRead(PIN_BUTTON) != LOW) continue;
        while (digitalRead(PIN_BUTTON) == LOW) { wifi_handle(); delay(10); }
        break;
    }
    _paused = false;
    wifi_set("RUNNING");
    digitalWrite(PIN_LED, LOW);
    Serial.println("[NAV] RESUMED");
}

void loop() {
    wifi_handle();

    if (digitalRead(PIN_BUTTON) != LOW) return;
    delay(50);
    if (digitalRead(PIN_BUTTON) != LOW) return;
    while (digitalRead(PIN_BUTTON) == LOW) { wifi_handle(); delay(10); }

    digitalWrite(PIN_LED, LOW);
    wifi_new_run();
    _runNumber++;
    motor_warmup();

    // Reset robot position and heading
    robotX       = START_X;
    robotY       = START_Y;
    robotHeading = NORTH;

    if (!_mazeKnown) {
        speedRunMode = false;
        initMaze();
        Serial.println("\n[NAV] ===== RUN 1: EXPLORATION =====");
    } else {
        speedRunMode = true;
        floodFill();
        Serial.println("\n[NAV] ===== SPEED RUN =====");
    }

    int  stepCount = 0;
    bool stuck     = false;

    while (!atGoal() && !stuck) {

        wifi_handle();
        check_pause();

        // Only sense new walls during exploration run
        if (!_mazeKnown) {
            bool newWall = updateWalls();
            if (newWall) {
                Serial.println("[NAV] New wall -> reflood");
                floodFill();
            }
        }

        if (dist[robotY][robotX] == DIST_MAX) {
            Serial.println("[NAV] Goal unreachable -> STUCK");
            stuck = true;
            break;
        }

        if (speedRunMode) {
            // 1. Find best direction from current cell
            int bestDir = -1; uint8_t bestDist = DIST_MAX;
            const int pref[4] = { robotHeading, (robotHeading+3)&3, (robotHeading+1)&3, (robotHeading+2)&3 };
            for (int i = 0; i < 4; i++) {
                int d = pref[i];
                if (walls[robotY][robotX] & WALL_BIT[d]) continue;
                int nx = robotX + DIR_DX[d], ny = robotY + DIR_DY[d];
                if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
                if (dist[ny][nx] < bestDist) { bestDist = dist[ny][nx]; bestDir = d; }
            }
            if (bestDir < 0) { stuck = true; break; }

            // 2. Turn to face bestDir
            int delta = (bestDir - robotHeading + 4) & 3;
            if      (delta == 1) turn_right();
            else if (delta == 2) turn_around();
            else if (delta == 3) turn_left();
            robotHeading = bestDir;

            // 3. Count how many consecutive cells go in bestDir without turning
            int straightCells = 0;
            int tx = robotX, ty = robotY;
            while (true) {
                if (walls[ty][tx] & WALL_BIT[bestDir]) break;
                int nx = tx + DIR_DX[bestDir], ny = ty + DIR_DY[bestDir];
                if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) break;
                tx = nx; ty = ny; straightCells++;
                if (dist[ty][tx] == 0) break;  // reached goal
                // Check next best direction — if it's not bestDir, stop here
                int nd = -1; uint8_t ndist = DIST_MAX;
                const int pref2[4] = { bestDir, (bestDir+3)&3, (bestDir+1)&3, (bestDir+2)&3 };
                for (int i = 0; i < 4; i++) {
                    int d = pref2[i];
                    if (walls[ty][tx] & WALL_BIT[d]) continue;
                    int nnx = tx + DIR_DX[d], nny = ty + DIR_DY[d];
                    if (nnx < 0 || nnx >= MAZE_SIZE || nny < 0 || nny >= MAZE_SIZE) continue;
                    if (dist[nny][nnx] < ndist) { ndist = dist[nny][nnx]; nd = d; }
                }
                if (nd != bestDir) break;
            }
            if (straightCells < 1) straightCells = 1;

            // 4. Move all straight cells in one go
            Serial.printf("[SPEED] straight %d cells\n", straightCells);
            move_pulses(SPEED_NORMAL, PULSES_PER_CELL * straightCells);
            for (int i = 0; i < straightCells; i++) {
                robotX += DIR_DX[bestDir];
                robotY += DIR_DY[bestDir];
                stepCount++;
            }
            Serial.printf("[NAV] -> (%d,%d)  dist=%d\n", robotX, robotY, dist[robotY][robotX]);
        } else {
            if (!moveToNextCell()) { stuck = true; break; }
            stepCount++;
            delay(100);
        }
    }

    if (!stuck && atGoal()) {
        Serial.printf("\n[NAV] GOAL REACHED in %d steps\n", stepCount);
        wifi_set("GOAL REACHED", stepCount);
        _mazeKnown = true;   // mark map as learned after first successful run
        for (int i = 0; i < 10; i++) {
            digitalWrite(PIN_LED, HIGH); delay(100);
            digitalWrite(PIN_LED, LOW);  delay(100);
        }
    } else {
        Serial.println("\n[NAV] STUCK - no path to goal");
        wifi_set("STUCK");
        for (int i = 0; i < 5; i++) {
            digitalWrite(PIN_LED, HIGH); delay(500);
            digitalWrite(PIN_LED, LOW);  delay(500);
        }
    }

    Serial.println("[NAV] Press button for another run.\n");
    digitalWrite(PIN_LED, HIGH);
}
