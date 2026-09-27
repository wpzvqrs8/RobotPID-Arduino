/**
 * @file RobotPID_Example.ino
 * @brief Minimal example — RobotPID used for a wheel velocity control loop.
 *
 * This sketch shows how to use RobotPID standalone, without OmniDrive3
 * or MecanumDrive4. Useful for custom motor configurations.
 *
 * Hardware: any Arduino / Teensy
 *   - Replace encoderRead() and setMotorPWM() with your actual hardware.
 */

#include "RobotPID.h"

// ── PID instance: (kp, ki, kd, maxIntegral, outputLimit) ─────
RobotPID pidVelocity(2.0f, 0.5f, 0.05f, 50.0f, 200.0f);
RobotPID pidHeading (2.75f, 0.25f, 0.15f, 1.0f, 50.0f);

float targetVelocity = 1.5f;   // m/s

unsigned long lastTime = 0;

void setup() {
    Serial.begin(115200);
    lastTime = micros();
}

void loop() {
    unsigned long now = micros();
    float dt = (now - lastTime) * 1e-6f;
    if (dt < 0.01f) return;    // Wait for 10 ms tick
    lastTime = now;

    // ── Read your sensor here ──────────────────────────────
    float measuredVelocity = readEncoder(dt);  // replace with your encoder read

    // ── Basic PID ─────────────────────────────────────────
    float error  = targetVelocity - measuredVelocity;
    float output = pidVelocity.compute(error, dt);

    // ── Feed-Forward + PID (recommended for velocity) ─────
    float ff           = targetVelocity * (200.0f / 3.3f);   // v → PWM
    float outputWithFF = pidVelocity.computeFF(error, dt, ff);

    // ── Apply to motor ─────────────────────────────────────
    setMotorPWM((int)outputWithFF);

    // ── Telemetry (to Serial Plotter) ─────────────────────
    Serial.print("Target:");   Serial.print(targetVelocity);
    Serial.print(",Measured:"); Serial.print(measuredVelocity);
    Serial.print(",P:");        Serial.print(pidVelocity.pTerm);
    Serial.print(",I:");        Serial.print(pidVelocity.iTerm);
    Serial.print(",D:");        Serial.print(pidVelocity.dTerm);
    Serial.print(",Out:");      Serial.println(outputWithFF);

    // ── Runtime gain update example ───────────────────────
    // pidVelocity.setGains(3.0f, 0.8f, 0.1f);  // Hot-tune at runtime
}

// ── Stub functions — replace with your hardware ───────────────
float readEncoder(float dt) {
    // Replace: return (tickDelta * metersPerTick) / dt;
    return 0.0f;
}

void setMotorPWM(int pwm) {
    // Replace: analogWrite(motorPin, abs(pwm)); digitalWrite(dirPin, pwm >= 0);
}
