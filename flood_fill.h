#pragma once
#include "config.h"
#include "sensors.h"
#include "movement.h"

// ================================================================
//  FLOOD_FILL.H - Dynamic Flood Fill maze solver
//
//  Coordinate system
//    (x, y):  x = column (east +),  y = row (north +)
//    (0, 0)   = bottom-left = START cell
//    NORTH = y+1, EAST = x+1, SOUTH = y-1, WEST = x-1
//
//  Wall storage: walls[y][x] bitmask per cell
//    bit 0 = WALL_N, bit 1 = WALL_E, bit 2 = WALL_S, bit 3 = WALL_W
//
//  Algorithm
//    1. Seed goal cell(s) with flood distance 0.
//    2. BFS outward through open passages.
//    3. At each cell entered by the robot:
//       a. Read all 4 sensors -> record any new walls.
//       b. If any NEW wall found -> re-flood the entire maze.
//       c. Move to the accessible neighbour with lowest distance.
//    4. Repeat until flood distance at robot position == 0.
// ================================================================

#define NORTH 0
#define EAST  1
#define SOUTH 2
#define WEST  3

static const uint8_t WALL_BIT[4] = { 0x01, 0x02, 0x04, 0x08 };
static const int8_t  DIR_DX[4]   = {  0,    1,    0,   -1   };
static const int8_t  DIR_DY[4]   = {  1,    0,   -1,    0   };

#define DIST_MAX 255

static uint8_t walls[MAZE_SIZE][MAZE_SIZE];
static uint8_t dist [MAZE_SIZE][MAZE_SIZE];

static int robotX       = START_X;
static int robotY       = START_Y;
static int robotHeading = NORTH;

struct _QCell { uint8_t x; uint8_t y; };
static _QCell _bfsQ[MAZE_SIZE * MAZE_SIZE];

// Mark a wall on BOTH sides of a cell boundary
static void _setWall(int x, int y, int dir) {
    if (x < 0 || x >= MAZE_SIZE || y < 0 || y >= MAZE_SIZE) return;
    walls[y][x] |= WALL_BIT[dir];
    int nx = x + DIR_DX[dir];
    int ny = y + DIR_DY[dir];
    if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE)
        walls[ny][nx] |= WALL_BIT[(dir + 2) & 3];
}

// ================================================================
//  PUBLIC API
// ================================================================

// BFS from goal(s) -> recomputes dist[][]
void floodFill() {
    memset(dist, DIST_MAX, sizeof(dist));
    int head = 0, tail = 0;

    dist[GOAL_Y][GOAL_X] = 0;
    _bfsQ[tail++] = { GOAL_X, GOAL_Y };

#if GOAL_MULTI
    const int gx[3] = { GOAL_X+1, GOAL_X,   GOAL_X+1 };
    const int gy[3] = { GOAL_Y,   GOAL_Y+1, GOAL_Y+1 };
    for (int i = 0; i < 3; i++) {
        if (gx[i] >= 0 && gx[i] < MAZE_SIZE &&
            gy[i] >= 0 && gy[i] < MAZE_SIZE) {
            dist[gy[i]][gx[i]] = 0;
            _bfsQ[tail++] = { (uint8_t)gx[i], (uint8_t)gy[i] };
        }
    }
#endif

    while (head < tail) {
        _QCell cur = _bfsQ[head++];
        uint8_t nd = dist[cur.y][cur.x] + 1;
        for (int d = 0; d < 4; d++) {
            if (walls[cur.y][cur.x] & WALL_BIT[d]) continue;
            int nx = cur.x + DIR_DX[d];
            int ny = cur.y + DIR_DY[d];
            if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
            if (dist[ny][nx] <= nd) continue;
            dist[ny][nx] = nd;
            _bfsQ[tail++] = { (uint8_t)nx, (uint8_t)ny };
        }
    }
    Serial.printf("[FLOOD] dist[start]=%d  dist[robot]=%d\n",
                  dist[START_Y][START_X], dist[robotY][robotX]);
}

// Read sensors at current cell, update wall map.
// Returns true if any NEW wall was recorded (re-flood needed).
bool updateWalls() {
    sensors_update();
    bool newWall = false;

    // Sensor -> absolute direction mapping:
    //   front = heading+0,  right = heading+1
    //   rear  = heading+2,  left  = heading+3
    const bool seen[4] = { wall_front(), wall_right(),
                            wall_rear(),  wall_left() };
    for (int i = 0; i < 4; i++) {
        if (!seen[i]) continue;
        int absDir = (robotHeading + i) & 3;
        uint8_t before = walls[robotY][robotX];
        _setWall(robotX, robotY, absDir);
        if (walls[robotY][robotX] != before) newWall = true;
    }
    Serial.printf("[WALLS] (%d,%d) raw=0x%02X dist=%d%s\n",
                  robotX, robotY, walls[robotY][robotX],
                  dist[robotY][robotX], newWall ? " *new*" : "");
    return newWall;
}

// Move one cell toward goal.
// Preference: straight > left > right > back.
// Returns false if completely stuck.
bool moveToNextCell() {
    int     bestDir  = -1;
    uint8_t bestDist = DIST_MAX;

    const int pref[4] = {
        robotHeading,
        (robotHeading + 3) & 3,
        (robotHeading + 1) & 3,
        (robotHeading + 2) & 3,
    };

    for (int i = 0; i < 4; i++) {
        int d = pref[i];
        if (walls[robotY][robotX] & WALL_BIT[d]) continue;
        int nx = robotX + DIR_DX[d];
        int ny = robotY + DIR_DY[d];
        if (nx < 0 || nx >= MAZE_SIZE || ny < 0 || ny >= MAZE_SIZE) continue;
        if (dist[ny][nx] < bestDist) {
            bestDist = dist[ny][nx];
            bestDir  = d;
        }
    }

    if (bestDir < 0) {
        Serial.println("[NAV] STUCK: no accessible lower-distance neighbour");
        return false;
    }

    int delta = (bestDir - robotHeading + 4) & 3;
    if      (delta == 1) turn_right();
    else if (delta == 2) turn_around();
    else if (delta == 3) turn_left();
    robotHeading = bestDir;

    move_forward();

    robotX += DIR_DX[bestDir];
    robotY += DIR_DY[bestDir];

    Serial.printf("[NAV] -> (%d,%d)  dist=%d\n",
                  robotX, robotY, dist[robotY][robotX]);
    return true;
}

// True when robot is on a goal cell
bool atGoal() {
    if (dist[robotY][robotX] == 0) return true;
#if GOAL_MULTI
    if (robotX == GOAL_X   && robotY == GOAL_Y)   return true;
    if (robotX == GOAL_X+1 && robotY == GOAL_Y)   return true;
    if (robotX == GOAL_X   && robotY == GOAL_Y+1) return true;
    if (robotX == GOAL_X+1 && robotY == GOAL_Y+1) return true;
#else
    if (robotX == GOAL_X && robotY == GOAL_Y) return true;
#endif
    return false;
}

// One-time startup: clear arrays, set border walls, first flood
void initMaze() {
    memset(walls, 0, sizeof(walls));

    for (int i = 0; i < MAZE_SIZE; i++) {
        walls[i][0]           |= WALL_BIT[WEST];
        walls[i][MAZE_SIZE-1] |= WALL_BIT[EAST];
        walls[0][i]           |= WALL_BIT[SOUTH];
        walls[MAZE_SIZE-1][i] |= WALL_BIT[NORTH];
    }

    robotX       = START_X;
    robotY       = START_Y;
    robotHeading = NORTH;

    floodFill();
    Serial.printf("[MAZE] %dx%d  start=(%d,%d)  goal=(%d,%d)%s  dist=%d\n",
                  MAZE_SIZE, MAZE_SIZE, START_X, START_Y, GOAL_X, GOAL_Y,
                  GOAL_MULTI ? "+2x2" : "", dist[START_Y][START_X]);
}
