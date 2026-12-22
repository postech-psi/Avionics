#pragma once

// November 2026 year-end reconstruction. The Team5 ZIP used BENCH.
#ifndef AVIONICS_TAILFIN_BENCH
#define AVIONICS_TAILFIN_BENCH 0
#endif
static const bool TAILFIN_BENCH_MODE = AVIONICS_TAILFIN_BENCH != 0;
static const float TAILFIN_BENCH_QBAR_PA = 275.0f; // simulated, never measured

// 2026-11-26 confirmed geometry: nose-to-tail view, +IMU X -> +IMU Y is CCW.
// Channel = physical fin position: fin 3/4/5/6 at azimuth 30/120/210/300 deg.
// The opposite pairs are fin 3-5 and fin 4-6; all are 90 deg apart.
// Rocket front is 345 deg (-15 deg), midway between fin 3 and fin 6 (reference only).
// The PID stays in the existing IMU-aligned body frame; rotate allocation only.
// D2 belongs to the parachute and must never appear in TAILFIN_PINS.
// TAILFIN_PINS[i] = Portenta header wired to physical fin (3+i). Measured with the
// startup check on 2026-11-26: header D3->fin 6, D4->fin 4, D5->fin 3, D6->fin 5.
static const int TAILFIN_PINS[4] = {5, 4, 6, 3};
static constexpr float TAILFIN_AZIMUTH_OFFSET_DEG = 30.0f;
// Positive fin angle keeps the model's tangential [0,-sin(phi),cos(phi)] force:
// CCW push seen from the nose. 2026-11-26 startup check: all four fins CCW at +15.
// 2026-11-26 user zero trim for physical fins 3/4/5/6: +0/+11.9/+7.5/+8.3 deg.
// Neutral = 1500 + round(trim_deg / 0.0653); angle scale still needs measurement.
static const int TAILFIN_NEUTRAL_US[4] = {1500, 1682, 1615, 1627};
static const int TAILFIN_DIRECTION[4] = {1, 1, 1, 1};
static const float TAILFIN_DEG_PER_US[4] = {.0653f, .0653f, .0653f, .0653f};
static const int TAILFIN_MIN_US = 1000, TAILFIN_MAX_US = 2000;
