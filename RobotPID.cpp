/**
 * @file RobotPID.cpp
 * @brief Implementation of the RobotPID controller.
 *
 * See RobotPID.h for full documentation, tuning guide, and
 * usage examples.
 *
 * IMPLEMENTATION NOTES
 * ────────────────────
 * • All arithmetic is 32-bit float for MCU efficiency.
 * • The derivative is calculated as a backward difference:
 *     dTerm = kd × (error − prevError) / dt
 *   This is a simple and efficient 1-step finite difference.
 *   For noisy sensors, consider adding a low-pass filter on dTerm
 *   if derivative kick is a problem.
 * • constrain() is an Arduino macro that clamps a value; it maps
 *   to a single comparison + conditional move on ARM Cortex-M.
 *
 * @version 1.0.0
 * @date    2026-09-27
 */

#include "RobotPID.h"

// ============================================================
//  CONSTRUCTOR
// ============================================================

RobotPID::RobotPID(float kp_, float ki_, float kd_,
                   float maxIntegral_, float outputLimit_)
    : pTerm(0.0f), iTerm(0.0f), dTerm(0.0f),
      kp(kp_), ki(ki_), kd(kd_),
      maxIntegral(maxIntegral_), outputLimit(outputLimit_),
      _integral(0.0f), _prevError(0.0f)
{}

// ============================================================
//  COMPUTE
// ============================================================

float RobotPID::compute(float error, float dt) {
    if (dt <= 0.0f) return 0.0f;

    // ── P: Proportional ──────────────────────────────────────
    pTerm = kp * error;

    // ── I: Integral with anti-windup clamp ───────────────────
    _integral += error * dt;
    _integral = constrain(_integral, -maxIntegral, maxIntegral);
    iTerm = ki * _integral;

    // ── D: Derivative (backward difference) ──────────────────
    dTerm = kd * (error - _prevError) / dt;
    _prevError = error;

    // ── Sum & clamp output ───────────────────────────────────
    float output = pTerm + iTerm + dTerm;
    return constrain(output, -outputLimit, outputLimit);
}

// ============================================================
//  COMPUTE WITH FEED-FORWARD
// ============================================================

float RobotPID::computeFF(float error, float dt, float ff) {
    float pidOutput = compute(error, dt);
    return constrain(ff + pidOutput, -outputLimit, outputLimit);
}

// ============================================================
//  RESET
// ============================================================

void RobotPID::reset() {
    _integral  = 0.0f;
    _prevError = 0.0f;
    pTerm      = 0.0f;
    iTerm      = 0.0f;
    dTerm      = 0.0f;
}

// ============================================================
//  INTEGRAL DECAY
// ============================================================

void RobotPID::decayIntegral(float factor) {
    _integral *= factor;
}

// ============================================================
//  GAIN UPDATES
// ============================================================

void RobotPID::setGains(float kp_, float ki_, float kd_) {
    kp = kp_;
    ki = ki_;
    kd = kd_;
}

void RobotPID::setMaxIntegral(float maxIntegral_) {
    maxIntegral = maxIntegral_;
    // Re-clamp existing integrator to new limits immediately
    _integral = constrain(_integral, -maxIntegral, maxIntegral);
}

void RobotPID::setOutputLimit(float outputLimit_) {
    outputLimit = outputLimit_;
}
