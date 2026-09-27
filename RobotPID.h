/**
 * @file RobotPID.h
 * @brief General-purpose PID controller for Arduino robot firmware.
 *
 * ============================================================
 * OVERVIEW
 * ============================================================
 * RobotPID is a lightweight, reusable PID controller optimised for
 * real-time embedded use on AVR, ARM (Teensy 4.x, STM32), and ESP32.
 *
 * Features:
 *   - Standard proportional–integral–derivative computation
 *   - Anti-windup clamping on the integrator
 *   - Symmetric output limiting
 *   - Integral decay (for deadband regions)
 *   - Exposed P / I / D component values for telemetry / tuning dashboards
 *   - Feed-forward pass-through (optional, call computeFF())
 *   - Run-time gain updates without resetting state
 *   - Zero dynamic memory allocation (stack-based, ISR-safe design)
 *
 * ============================================================
 * TUNING GUIDE (for robotics velocity / heading loops)
 * ============================================================
 *   Start with Ki = Kd = 0.  Increase Kp until the robot responds
 *   quickly without oscillating.  Add Ki (small) to eliminate steady-
 *   state error.  Add Kd to damp overshoot.
 *
 *   Typical starting values for wheel velocity PID at 100 Hz:
 *     Kp = 2.0,  Ki = 0.5,  Kd = 0.05,  maxIntegral = 50
 *
 *   Typical starting values for yaw heading-lock PID at 100 Hz:
 *     Kp = 2.75, Ki = 0.25, Kd = 0.15,  maxIntegral = 1.0
 *
 * ============================================================
 * USAGE EXAMPLE (AI AGENT INTEGRATION GUIDE)
 * ============================================================
 *   #include "RobotPID.h"
 *
 *   // Construct: (kp, ki, kd, maxIntegral, outputLimit)
 *   RobotPID pid(2.0f, 0.5f, 0.05f, 50.0f, 200.0f);
 *
 *   float dt = 0.01f;  // 10 ms tick
 *
 *   // In control loop:
 *   float error  = targetVelocity - measuredVelocity;
 *   float output = pid.compute(error, dt);
 *
 *   // With feed-forward (maps target to an initial estimate):
 *   float ff     = targetVelocity * (200.0f / 3.3f);  // velocity → PWM
 *   float output = pid.computeFF(error, dt, ff);
 *
 *   // Read individual terms for a telemetry dashboard:
 *   Serial.println(pid.pTerm);
 *   Serial.println(pid.iTerm);
 *   Serial.println(pid.dTerm);
 *
 *   // Reset state (on motion segment transitions):
 *   pid.reset();
 *
 *   // Change gains at runtime:
 *   pid.setGains(newKp, newKi, newKd);
 *
 * ============================================================
 * ANTI-WINDUP STRATEGY
 * ============================================================
 * The integrator is clamped symmetrically to ±maxIntegral before
 * being multiplied by Ki.  This prevents the integral from growing
 * unboundedly when the actuator is saturated.
 *
 * Integral DECAY is available via decayIntegral(factor) where
 * factor ∈ (0, 1).  Calling pid.decayIntegral(0.95f) each tick
 * within a deadband slowly drains the integrator without a hard reset.
 *
 * ============================================================
 * @author  Robocon Firmware Team
 * @version 1.0.0
 * @date    2026-09-27
 * ============================================================
 */

#pragma once

#include <Arduino.h>

// ============================================================
//  ROBOTPID CLASS
// ============================================================

/**
 * @class RobotPID
 * @brief Discrete-time PID controller with anti-windup and telemetry.
 *
 * All computations use 32-bit float for MCU efficiency.
 * The class is entirely stack-allocated (no heap).
 */
class RobotPID {
public:
    // ──────────────────────────────────────────────────────────
    //  Exposed telemetry terms (read-only by external code)
    // ──────────────────────────────────────────────────────────

    float pTerm;        ///< Last computed proportional term (kp × error)
    float iTerm;        ///< Last computed integral term     (ki × integral)
    float dTerm;        ///< Last computed derivative term   (kd × Δerror/dt)

    // ──────────────────────────────────────────────────────────
    //  Gains (accessible for run-time dashboards)
    // ──────────────────────────────────────────────────────────

    float kp;           ///< Proportional gain
    float ki;           ///< Integral gain
    float kd;           ///< Derivative gain

    // ──────────────────────────────────────────────────────────
    //  Limits
    // ──────────────────────────────────────────────────────────

    float maxIntegral;  ///< Anti-windup clamp: integral ∈ [−maxIntegral, +maxIntegral]
    float outputLimit;  ///< Symmetric output clamp: output ∈ [−outputLimit, +outputLimit]

    // ──────────────────────────────────────────────────────────
    //  Constructor
    // ──────────────────────────────────────────────────────────

    /**
     * @brief Create a PID controller.
     *
     * @param kp_          Proportional gain  (≥ 0)
     * @param ki_          Integral gain      (≥ 0)
     * @param kd_          Derivative gain    (≥ 0)
     * @param maxIntegral_ Anti-windup clamp  (> 0)
     * @param outputLimit_ Symmetric output clamp (> 0)
     */
    RobotPID(float kp_, float ki_, float kd_,
             float maxIntegral_, float outputLimit_);

    // ──────────────────────────────────────────────────────────
    //  Core Compute
    // ──────────────────────────────────────────────────────────

    /**
     * @brief Run one PID iteration.
     *
     * Computes: output = Kp*e + Ki*∫e·dt + Kd*(Δe/Δt)
     * Output is clamped to ±outputLimit.
     *
     * @param error  Setpoint minus measured value (same unit as output).
     * @param dt     Time since the last call, in seconds.  Must be > 0.
     * @return       Control output, clamped to ±outputLimit.
     */
    float compute(float error, float dt);

    /**
     * @brief Run one PID iteration with a feed-forward term.
     *
     * output = ff + PID_correction
     *
     * The FF term is added AFTER the PID computation and the sum is
     * clamped to ±outputLimit.  Use this pattern for velocity control
     * where ff = targetVelocity × (maxPWM / maxVelocity).
     *
     * @param error  Setpoint minus measured value.
     * @param dt     Time since the last call, in seconds.
     * @param ff     Feed-forward value (same unit as output).
     * @return       FF + PID output, clamped to ±outputLimit.
     */
    float computeFF(float error, float dt, float ff);

    // ──────────────────────────────────────────────────────────
    //  State Management
    // ──────────────────────────────────────────────────────────

    /**
     * @brief Reset internal state (integral + prevError).
     *        Call when transitioning between motion segments or after stop.
     */
    void reset();

    /**
     * @brief Multiply the integrator by a factor (0 < factor ≤ 1).
     *        Use in deadband regions to slowly drain the integrator
     *        instead of resetting it abruptly.
     *
     * Example: pid.decayIntegral(0.95f);  // 5% decay per tick
     *
     * @param factor  Decay factor ∈ (0.0, 1.0].
     */
    void decayIntegral(float factor);

    // ──────────────────────────────────────────────────────────
    //  Run-time Gain Updates
    // ──────────────────────────────────────────────────────────

    /**
     * @brief Update gains without resetting integrator state.
     *        Safe to call mid-motion for online tuning.
     *
     * @param kp_  New proportional gain.
     * @param ki_  New integral gain.
     * @param kd_  New derivative gain.
     */
    void setGains(float kp_, float ki_, float kd_);

    /**
     * @brief Update the anti-windup clamp.
     * @param maxIntegral_ New clamp magnitude.
     */
    void setMaxIntegral(float maxIntegral_);

    /**
     * @brief Update the output clamp.
     * @param outputLimit_ New limit magnitude.
     */
    void setOutputLimit(float outputLimit_);

    // ──────────────────────────────────────────────────────────
    //  Diagnostic Getters
    // ──────────────────────────────────────────────────────────

    /** @brief Return the current raw integrator value (before Ki multiply). */
    float getIntegral()   const { return _integral;  }

    /** @brief Return the error from the previous compute() call. */
    float getPrevError()  const { return _prevError; }

private:
    float _integral;    ///< Raw integrator accumulator (before Ki multiply)
    float _prevError;   ///< Error from the previous compute() call (for derivative)
};
