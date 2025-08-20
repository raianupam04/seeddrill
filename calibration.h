#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "Config.h"

// Forward declarations for motor control functions
void setMotorForward(int pwm);
void stopMotor();
int getCurrentPWM();

// Function declarations
void loadCalibration(EEPROMData &eepromData, float &calib_a, float &calib_b, bool &calibrated);
void printStartupBanner(float calib_a, float calib_b, bool calibrated);
bool validateCalibration(float calib_a, float calib_b, float pwmVals[], float rpmVals[], int numPoints);
void calibrateMotor();
void performMotorCalibration();

#endif // CALIBRATION_H