#pragma once

// Simple 1-D Kalman filter
// Q: process noise  (how fast the true value changes  — higher = trust sensor more)
// R: measurement noise (how noisy the sensor is       — higher = trust sensor less)

struct Kalman1D {
    float Q, R, x, P;
    bool  ready;

    Kalman1D(float q = 2.0f, float r = 30.0f)
        : Q(q), R(r), x(0.0f), P(100.0f), ready(false) {}

    float update(float z) {
        if (!ready) { x = z; ready = true; return x; }
        float P_pred = P + Q;
        float K      = P_pred / (P_pred + R);
        x = x + K * (z - x);
        P = (1.0f - K) * P_pred;
        return x;
    }

    void reset() { ready = false; P = 100.0f; }
};
