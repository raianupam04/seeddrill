// FuzzyPIDController.h - Advanced Fuzzy PID Implementation
#ifndef FUZZYPIDCONTROLLER_H
#define FUZZYPIDCONTROLLER_H

#include <Arduino.h>

class FuzzyPIDController {
private:
    // Fuzzy sets and membership functions
    static const uint8_t FUZZY_SETS = 7;
    float errorMF[FUZZY_SETS];
    float changeErrorMF[FUZZY_SETS];
    float outputMF[FUZZY_SETS];
    
    // Fuzzy rule base (7x7 matrix)
    int8_t ruleBase[FUZZY_SETS][FUZZY_SETS];
    
    // PID parameters
    float kp, ki, kd;
    float kp_base, ki_base, kd_base;
    float error, prevError, changeError;
    float integral, derivative;
    
    // Timing
    unsigned long lastUpdate;
    
    // Fuzzy inference methods
    float triangularMF(float value, float a, float b, float c);
    void calculateMembershipFunctions(float error, float changeError);
    float fuzzyInference();
    void defuzzification();
    
public:
    FuzzyPIDController();
    
    void initialize(float kp_init = 1.2f, float ki_init = 0.25f, float kd_init = 0.08f);
    void setErrorRange(float minError, float maxError);
    void setChangeErrorRange(float minChange, float maxChange);
    
    int computeControl(float setpoint, float processValue, int baseOutput = 0);
    
    // Getters for monitoring
    float getKp() const { return kp; }
    float getKi() const { return ki; }
    float getKd() const { return kd; }
    float getError() const { return error; }
    float getIntegral() const { return integral; }
    
    void reset();
    void printGains();
};

// Implementation
FuzzyPIDController::FuzzyPIDController() {
    // Initialize rule base (simplified Mamdani rules)
    int8_t rules[FUZZY_SETS][FUZZY_SETS] = {
        // CE: NB  NM  NS  ZE  PS  PM  PB
        {6, 6, 6, 5, 4, 3, 2},  // E: NB (Negative Big)
        {6, 6, 5, 4, 3, 2, 1},  // E: NM (Negative Medium)
        {6, 5, 4, 3, 2, 1, 0},  // E: NS (Negative Small)
        {5, 4, 3, 3, 3, 2, 1},  // E: ZE (Zero)
        {4, 3, 2, 1, 0, 1, 2},  // E: PS (Positive Small)
        {3, 2, 1, 0, 1, 2, 3},  // E: PM (Positive Medium)
        {2, 1, 0, 1, 2, 3, 4}   // E: PB (Positive Big)
    };
    
    memcpy(ruleBase, rules, sizeof(rules));
    reset();
}

void FuzzyPIDController::initialize(float kp_init, float ki_init, float kd_init) {
    kp_base = kp_init;
    ki_base = ki_init;
    kd_base = kd_init;
    
    kp = kp_base;
    ki = ki_base;
    kd = kd_base;
    
    lastUpdate = millis();
}

float FuzzyPIDController::triangularMF(float value, float a, float b, float c) {
    if (value <= a || value >= c) return 0.0f;
    if (value == b) return 1.0f;
    if (value < b) return (value - a) / (b - a);
    return (c - value) / (c - b);
}

void FuzzyPIDController::calculateMembershipFunctions(float error, float changeError) {
    // Error membership functions (for RPM error range -100 to +100)
    errorMF[0] = triangularMF(error, -100, -60, -20);   // NB
    errorMF[1] = triangularMF(error, -60, -30, 0);      // NM
    errorMF[2] = triangularMF(error, -30, -10, 10);     // NS
    errorMF[3] = triangularMF(error, -10, 0, 10);       // ZE
    errorMF[4] = triangularMF(error, -10, 10, 30);      // PS
    errorMF[5] = triangularMF(error, 0, 30, 60);        // PM
    errorMF[6] = triangularMF(error, 20, 60, 100);      // PB
    
    // Change of error membership functions (for rate range -50 to +50)
    changeErrorMF[0] = triangularMF(changeError, -50, -30, -10);
    changeErrorMF[1] = triangularMF(changeError, -30, -15, 0);
    changeErrorMF[2] = triangularMF(changeError, -15, -5, 5);
    changeErrorMF[3] = triangularMF(changeError, -5, 0, 5);
    changeErrorMF[4] = triangularMF(changeError, -5, 5, 15);
    changeErrorMF[5] = triangularMF(changeError, 0, 15, 30);
    changeErrorMF[6] = triangularMF(changeError, 10, 30, 50);
}

float FuzzyPIDController::fuzzyInference() {
    float numerator = 0.0f;
    float denominator = 0.0f;
    
    // Mamdani inference with center of gravity defuzzification
    for (int i = 0; i < FUZZY_SETS; i++) {
        for (int j = 0; j < FUZZY_SETS; j++) {
            float strength = min(errorMF[i], changeErrorMF[j]);
            
            if (strength > 0.01f) {
                // Map rule output to adjustment factor (-1.5 to +1.5)
                float output = (ruleBase[i][j] - 3) * 0.5f;
                numerator += strength * output;
                denominator += strength;
            }
        }
    }
    
    return (denominator > 0.001f) ? (numerator / denominator) : 0.0f;
}

int FuzzyPIDController::computeControl(float setpoint, float processValue, int baseOutput) {
    unsigned long currentTime = millis();
    float dt = (currentTime - lastUpdate) / 1000.0f;
    
    // Minimum update interval to prevent excessive computation
    if (dt < 0.02f) return baseOutput;
    
    // Calculate error and rate of change
    prevError = error;
    error = setpoint - processValue;
    changeError = (error - prevError) / dt;
    
    // Calculate fuzzy membership functions
    calculateMembershipFunctions(error, changeError);
    
    // Get fuzzy adjustment factor
    float gainAdjustment = fuzzyInference();
    
    // Adaptive PID gain adjustment based on operating conditions
    float speedFactor = (setpoint < 200) ? 1.3f : (setpoint > 500) ? 0.8f : 1.0f;
    float errorFactor = (abs(error) < 10) ? 1.2f : (abs(error) > 50) ? 0.7f : 1.0f;
    
    // Adjust PID gains
    kp = kp_base * (1.0f + gainAdjustment * 0.8f) * speedFactor * errorFactor;
    ki = ki_base * (1.0f + gainAdjustment * 0.6f) * speedFactor;
    kd = kd_base * (1.0f + gainAdjustment * 0.4f) * speedFactor;
    
    // Constrain gains to safe ranges
    kp = constrain(kp, 0.3f, 3.0f);
    ki = constrain(ki, 0.05f, 0.8f);
    kd = constrain(kd, 0.02f, 0.2f);
    
    // PID calculations with windup protection
    integral += error * dt;
    
    // Advanced integral windup prevention
    float maxIntegral = 50.0f / max(ki, 0.01f);
    if (abs(error) > 50.0f) maxIntegral *= 0.5f;
    integral = constrain(integral, -maxIntegral, maxIntegral);
    
    // Reset integral on direction change
    if ((error * prevError) < 0 && abs(error) > 20.0f) {
        integral *= 0.3f;
    }
    
    derivative = changeError;
    
    // Compute PID output
    float pidOutput = kp * error + ki * integral + kd * derivative;
    
    // Limit correction to prevent excessive changes
    pidOutput = constrain(pidOutput, -80.0f, 80.0f);
    
    // Apply correction to base output
    int finalOutput = baseOutput + (int)pidOutput;
    finalOutput = constrain(finalOutput, 0, 255);
    
    lastUpdate = currentTime;
    
    return finalOutput;
}

void FuzzyPIDController::reset() {
    error = 0;
    prevError = 0;
    changeError = 0;
    integral = 0;
    derivative = 0;
    lastUpdate = millis();
}

void FuzzyPIDController::printGains() {
    Serial.printf("Fuzzy PID Gains - Kp: %.3f, Ki: %.3f, Kd: %.3f\n", kp, ki, kd);
    Serial.printf("Error: %.1f, ChangeError: %.1f, Integral: %.2f\n", error, changeError, integral);
}

#endif // FUZZYPIDCONTROLLER_H