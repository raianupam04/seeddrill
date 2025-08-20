// TaskImplementations.cpp - Implementation of FreeRTOS tasks for dual-core operation
#include "DualCoreManager.h"
#include "Config.h"
#include "KalmanFilter.h"
#include "MotorControl.h"
#include "ErrorHandler.h"
#include "FuzzyPIDController.h"

// External references
extern TinyGPSPlus gps;
extern HardwareSerial gpsSerial;
extern ControlState controlState;
extern KalmanState kalman;
extern ErrorHandler errorHandler;
extern FuzzyPIDController fuzzyPID;
extern bool emergencyStop;
extern bool testMode;
extern float testSpeedKmh;
extern volatile unsigned long seedsDroppedCount;

// =============================================================================
// CORE 0 TASKS - GPS and Sensor Processing
// =============================================================================

void DualCoreManager::gpsProcessingTask(void* parameter) {
    DualCoreManager* manager = static_cast<DualCoreManager*>(parameter);
    GPSData gpsData = {0};
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    unsigned long lastValidGPS = 0;
    uint16_t gpsTimeoutCount = 0;
    
    Serial.println(F("[GPS_TASK] GPS processing task started on Core 0"));
    
    while (1) {
        bool dataReceived = false;
        
        // Process incoming GPS data
        while (gpsSerial.available()) {
            char c = gpsSerial.read();
            if (gps.encode(c)) {
                dataReceived = true;
                
                // Check if we have valid location and speed data
                if (gps.speed.isValid() && gps.location.isValid() && 
                    gps.satellites.isValid() && gps.hdop.isValid()) {
                    
                    // Update GPS data structure
                    gpsData.speedKmh = gps.speed.kmph();
                    gpsData.satellites = gps.satellites.value();
                    gpsData.hdop = gps.hdop.hdop();
                    gpsData.hasValidFix = true;
                    gpsData.timestamp = millis();
                    gpsData.latitude = gps.location.lat();
                    gpsData.longitude = gps.location.lng();
                    gpsData.altitude = gps.altitude.meters();
                    
                    lastValidGPS = gpsData.timestamp;
                    gpsTimeoutCount = 0;
                    
                    // Send to motor control task
                    manager->sendGPSData(gpsData);
                    
                    // Update Kalman filter with thread safety
                    if (manager->lockKalmanState(pdMS_TO_TICKS(10))) {
                        processTractorGPSMeasurement(kalman, controlState,
                                                   gpsData.speedKmh, gpsData.satellites,
                                                   gpsData.hdop, gpsData.hasValidFix,
                                                   millis() - gpsData.timestamp, true);
                        
                        applyTractorPostProcessing(kalman, controlState);
                        manager->unlockKalmanState();
                    }
                }
            }
        }
        
        // Check for GPS timeout
        unsigned long now = millis();
        if (now - lastValidGPS > GPS_TIMEOUT_MS && lastValidGPS > 0) {
            gpsTimeoutCount++;
            
            if (gpsTimeoutCount == 1) {
                errorHandler.logError(ERR_GPS_TIMEOUT, ERROR_SEVERITY_WARNING, "GPS signal timeout");
            }
            
            // Mark GPS as invalid and send update
            gpsData.hasValidFix = false;
            gpsData.timestamp = now;
            manager->sendGPSData(gpsData);
            
            // If timeout persists, try to reinitialize GPS
            if (gpsTimeoutCount > 10) { // 10 seconds at 1Hz
                Serial.println(F("[GPS_TASK] Attempting GPS reinitialization"));
                // Could add GPIO reset here if available
                gpsTimeoutCount = 0;
            }
        }
        
        // Monitor task performance
        static uint16_t loopCount = 0;
        if (++loopCount >= 100) { // Every 10 seconds at 10Hz
            UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(NULL);
            if (stackRemaining < 1000) {
                Serial.printf("[GPS_TASK] Stack low: %u words remaining\n", stackRemaining);
                errorHandler.logError(ERR_MEMORY_LOW, ERROR_SEVERITY_WARNING, "GPS task stack low");
            }
            loopCount = 0;
        }
        
        // Task runs at 10Hz
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    }
}

void DualCoreManager::sensorProcessingTask(void* parameter) {
    DualCoreManager* manager = static_cast<DualCoreManager*>(parameter);
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    // Sensor state tracking
    static bool lastHallState = HIGH;
    static unsigned long lastSeedTime = 0;
    static uint16_t seedRate = 0; // Seeds per minute
    
    Serial.println(F("[SENSOR_TASK] Sensor processing task started on Core 0"));
    
    while (1) {
        // Read hall sensor for seed counting
        bool currentHallState = digitalRead(HALL_SENSOR_PIN);
        
        if (lastHallState == HIGH && currentHallState == LOW) {
            // Seed detected
            seedsDroppedCount++;
            unsigned long seedTime = millis();
            
            // Calculate instantaneous seed rate
            if (lastSeedTime > 0) {
                unsigned long timeDiff = seedTime - lastSeedTime;
                if (timeDiff > 0) {
                    seedRate = 60000 / timeDiff; // Seeds per minute
                }
            }
            lastSeedTime = seedTime;
        }
        lastHallState = currentHallState;
        
        // System health monitoring
        static uint8_t healthCheckCounter = 0;
        if (++healthCheckCounter >= 100) { // Every 5 seconds at 20Hz
            healthCheckCounter = 0;
            
            uint32_t freeHeap = ESP.getFreeHeap();
            uint32_t minFreeHeap = ESP.getMinFreeHeap();
            
            // Memory monitoring
            if (freeHeap < MIN_FREE_HEAP) {
                errorHandler.logError(ERR_MEMORY_LOW, ERROR_SEVERITY_ERROR, "System memory low");
            }
            
            if (minFreeHeap < MIN_FREE_HEAP / 2) {
                errorHandler.logError(ERR_MEMORY_LOW, ERROR_SEVERITY_CRITICAL, "Critical memory condition");
            }
            
            // Check for memory fragmentation
            if (ESP.getLargestFreeBlock() < freeHeap * 0.7f) {
                Serial.println(F("[SENSOR_TASK] Memory fragmentation detected"));
            }
            
            // Task stack monitoring
            UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(NULL);
            if (stackRemaining < 500) {
                Serial.printf("[SENSOR_TASK] Stack low: %u words remaining\n", stackRemaining);
                errorHandler.logError(ERR_MEMORY_LOW, ERROR_SEVERITY_WARNING, "Sensor task stack low");
            }
        }
        
        // Button monitoring with debouncing
        static unsigned long lastButtonTime = 0;
        static bool lastButtonState = HIGH;
        static uint8_t buttonPressCount = 0;
        
        bool currentButtonState = digitalRead(CALIB_BUTTON_PIN);
        
        if (currentButtonState != lastButtonState) {
            if (millis() - lastButtonTime > 50) { // 50ms debounce
                if (currentButtonState == LOW) { // Button pressed
                    buttonPressCount++;
                    
                    // Long press detection (>2 seconds)
                    if (buttonPressCount > 40) { // 40 * 50ms = 2 seconds
                        Serial.println(F("[SENSOR_TASK] Long button press - calibration mode"));
                        // Could trigger calibration mode here
                        buttonPressCount = 0;
                    }
                } else { // Button released
                    if (buttonPressCount > 0 && buttonPressCount < 40) {
                        Serial.println(F("[SENSOR_TASK] Short button press"));
                        // Could toggle verbose mode or other function
                    }
                    buttonPressCount = 0;
                }
                lastButtonTime = millis();
            }
        } else if (currentButtonState == HIGH) {
            buttonPressCount = 0; // Reset if button not pressed
        }
        
        lastButtonState = currentButtonState;
        
        // Sensor diagnostics
        static uint16_t diagnosticCounter = 0;
        if (++diagnosticCounter >= 1000) { // Every 50 seconds
            diagnosticCounter = 0;
            
            Serial.printf("[SENSOR_TASK] Seeds counted: %lu, Rate: %u/min\n", 
                         seedsDroppedCount, seedRate);
            Serial.printf("[SENSOR_TASK] Free heap: %u bytes, Min free: %u bytes\n",
                         ESP.getFreeHeap(), ESP.getMinFreeHeap());
        }
        
        // Task runs at 20Hz
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));
    }
}

// =============================================================================
// CORE 1 TASKS - Motor Control and System Management
// =============================================================================

void DualCoreManager::motorControlTask(void* parameter) {
    DualCoreManager* manager = static_cast<DualCoreManager*>(parameter);
    GPSData gpsData = {0};
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    // Motor control state
    float lastTargetRPM = 0;
    unsigned long lastControlUpdate = 0;
    uint16_t stallDetectionCounter = 0;
    bool motorStallDetected = false;
    
    Serial.println(F("[MOTOR_TASK] Motor control task started on Core 1"));
    
    while (1) {
        bool hasNewGPSData = false;
        
        // Get latest GPS data from Core 0
        if (manager->receiveGPSData(gpsData, 0)) {
            hasNewGPSData = true;
        }
        
        // Thread-safe access to control state
        if (manager->lockControlState(pdMS_TO_TICKS(20))) {
            
            // Update control state with GPS data
            if (hasNewGPSData) {
                controlState.rawSpeedKmh = gpsData.speedKmh;
                controlState.satelliteCount = gpsData.satellites;
                controlState.gpsHDOP = gpsData.hdop;
                controlState.gpsLocked = gpsData.hasValidFix;
                controlState.lastGPSUpdate = gpsData.timestamp;
                
                // Update speed validity
                controlState.speedValid = gpsData.hasValidFix && 
                                        (gpsData.satellites >= GPS_MIN_SATELLITES) && 
                                        (gpsData.hdop <= GPS_MAX_HDOP);
            }
            
            // Motor control logic
            if (!emergencyStop && (controlState.speedValid || testMode)) {
                
                // Calculate target RPM
                float targetSpeed = testMode ? (testSpeedKmh / 3.6f) : controlState.filteredSpeed;
                float targetRPM = calculateIntelligentTargetRPM(targetSpeed);
                
                // Read actual motor RPM
                float actualRPM = readActualRPM();
                
                // Update control state
                controlState.targetRPM = targetRPM;
                controlState.actualRPM = actualRPM;
                
                if (targetRPM > 10.0f) {
                    // Use fuzzy PID control for better performance
                    int basePWM = calculateAdvancedPWM(targetRPM, true);
                    int controlPWM = fuzzyPID.computeControl(targetRPM, actualRPM, basePWM);
                    
                    controlState.currentPWM = controlPWM;
                    setEnhancedMotorForward(controlPWM);
                    controlState.motorRunning = true;
                    
                    // Stall detection
                    float rpmError = abs(targetRPM - actualRPM);
                    if (rpmError > 50.0f && controlPWM > 200) {
                        stallDetectionCounter++;
                        if (stallDetectionCounter > 20) { // 1 second at 20Hz
                            if (!motorStallDetected) {
                                errorHandler.logError(ERR_MOTOR_STALL, ERROR_SEVERITY_ERROR, "Motor stall detected");
                                motorStallDetected = true;
                            }
                        }
                    } else {
                        stallDetectionCounter = 0;
                        if (motorStallDetected) {
                            motorStallDetected = false;
                            Serial.println(F("[MOTOR_TASK] Motor stall cleared"));
                        }
                    }
                    
                    lastTargetRPM = targetRPM;
                    lastControlUpdate = millis();
                    
                } else {
                    // Stop motor
                    stopMotor();
                    controlState.motorRunning = false;
                    controlState.targetRPM = 0;
                    controlState.currentPWM = 0;
                    stallDetectionCounter = 0;
                    motorStallDetected = false;
                }
                
            } else {
                // Emergency stop or no valid speed - stop motor
                stopMotor();
                controlState.motorRunning = false;
                controlState.targetRPM = 0;
                controlState.currentPWM = 0;
                
                // Log reason if changed
                static bool lastEmergencyState = false;
                static bool lastSpeedValid = true;
                
                if (emergencyStop != lastEmergencyState) {
                    if (emergencyStop) {
                        Serial.println(F("[MOTOR_TASK] Emergency stop activated"));
                        errorHandler.logError(ERR_SYSTEM_OVERLOAD, ERROR_SEVERITY_CRITICAL, "Emergency stop");
                    }
                    lastEmergencyState = emergencyStop;
                }
                
                if (controlState.speedValid != lastSpeedValid) {
                    if (!controlState.speedValid) {
                        Serial.println(F("[MOTOR_TASK] Invalid speed - motor stopped"));
                    }
                    lastSpeedValid = controlState.speedValid;
                }
            }
            
            manager->unlockControlState();
        }
        
        // Performance monitoring and logging
        static uint16_t logCounter = 0;
        if (++logCounter >= 10) { // Every 500ms
            logCounter = 0;
            
            // CSV data logging
            if (controlState.speedValid || testMode) {
                Serial.printf("%.0f,%.2f,%d,%.2f,%.0f,%.0f,%d,%.1f\n",
                             (float)millis()/1000.0f,
                             controlState.rawSpeedKmh,
                             controlState.satelliteCount,
                             controlState.gpsHDOP,
                             controlState.targetRPM,
                             controlState.actualRPM,
                             controlState.currentPWM,
                             controlState.targetRPM > 0 ? 
                             (abs(controlState.targetRPM - controlState.actualRPM) / controlState.targetRPM * 100.0f) : 0.0f);
            }
        }
        
        // Task health monitoring
        static uint16_t healthCounter = 0;
        if (++healthCounter >= 200) { // Every 10 seconds
            healthCounter = 0;
            
            UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(NULL);
            if (stackRemaining < 1000) {
                Serial.printf("[MOTOR_TASK] Stack low: %u words remaining\n", stackRemaining);
                errorHandler.logError(ERR_MEMORY_LOW, ERROR_SEVERITY_WARNING, "Motor task stack low");
            }
            
            // Print fuzzy PID status
            fuzzyPID.printGains();
        }
        
        // Task runs at 20Hz for precise motor control
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));
    }
}

void DualCoreManager::systemManagementTask(void* parameter) {
    DualCoreManager* manager = static_cast<DualCoreManager*>(parameter);
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    unsigned long lastSystemCheck = 0;
    
    Serial.println(F("[SYSTEM_TASK] System management task started on Core 1"));
    
    while (1) {
        unsigned long now = millis();
        
        // Process error queue
        errorHandler.processErrors();
        
        // System health checks every 10 seconds
        if (now - lastSystemCheck > 10000) {
            lastSystemCheck = now;
            
            // Check task health
            bool tasksHealthy = manager->checkTaskHealth();
            
            // Monitor overall system performance
            uint32_t freeHeap = ESP.getFreeHeap();
            uint32_t minFreeHeap = ESP.getMinFreeHeap();
            
            Serial.printf("[SYSTEM_TASK] System Health - Heap: %u/%u, Tasks: %s\n",
                         freeHeap, minFreeHeap, tasksHealthy ? "OK" : "ISSUES");
            
            // Adaptive system optimization
            if (freeHeap < MIN_FREE_HEAP * 1.5f) {
                // Reduce non-critical operations
                Serial.println(F("[SYSTEM_TASK] Low memory - reducing system load"));
                
                // Could reduce web interface update rate, clear buffers, etc.
                if (manager->systemTaskHandle) {
                    vTaskPrioritySet(manager->systemTaskHandle, 0); // Lower priority
                }
            } else if (freeHeap > MIN_FREE_HEAP * 3) {
                // Restore normal operation
                if (manager->systemTaskHandle) {
                    vTaskPrioritySet(manager->systemTaskHandle, 1); // Normal priority
                }
            }
            
            // Watchdog pat (if using external watchdog)
            // pat_watchdog();
        }
        
        // Environmental factors update
        static uint16_t envCounter = 0;
        if (++envCounter >= 50) { // Every 5 seconds
            envCounter = 0;
            updateEnvironmentalFactors();
        }
        
        // Display updates (if LCD connected)
        static uint16_t displayCounter = 0;
        if (++displayCounter >= 10) { // Every 1 second
            displayCounter = 0;
            // updateDisplay(); // Implement if LCD is used
        }
        
        // Serial command processing (non-blocking)
        if (Serial.available()) {
            String command = Serial.readStringUntil('\n');
            command.trim();
            
            if (command.equalsIgnoreCase("status")) {
                manager->printTaskStats();
                Serial.printf("Emergency Stop: %s\n", emergencyStop ? "ACTIVE" : "CLEAR");
                Serial.printf("Test Mode: %s\n", testMode ? "ACTIVE" : "INACTIVE");
                
            } else if (command.equalsIgnoreCase("fuzzy")) {
                fuzzyPID.printGains();
                
            } else if (command.equalsIgnoreCase("reset")) {
                Serial.println(F("Resetting fuzzy PID controller..."));
                fuzzyPID.reset();
                
            } else if (command.startsWith("test ")) {
                float speed = command.substring(5).toFloat();
                if (speed >= 0 && speed <= 15.0f) {
                    testSpeedKmh = speed;
                    testMode = (speed > 0);
                    Serial.printf("Test mode %s at %.1f km/h\n", 
                                 testMode ? "enabled" : "disabled", speed);
                }
                
            } else if (command.equalsIgnoreCase("emergency")) {
                emergencyStop = !emergencyStop;
                Serial.printf("Emergency stop %s\n", emergencyStop ? "ACTIVATED" : "CLEARED");
                
            } else if (command.equalsIgnoreCase("help")) {
                Serial.println(F("Available commands:"));
                Serial.println(F("  status    - Show system status"));
                Serial.println(F("  fuzzy     - Show fuzzy PID gains"));
                Serial.println(F("  reset     - Reset fuzzy PID"));
                Serial.println(F("  test X.X  - Set test speed (0 to disable)"));
                Serial.println(F("  emergency - Toggle emergency stop"));
                Serial.println(F("  help      - Show this help"));
            }
        }
        
        // Task performance monitoring
        static uint16_t perfCounter = 0;
        if (++perfCounter >= 1000) { // Every 100 seconds
            perfCounter = 0;
            
            UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(NULL);
            Serial.printf("[SYSTEM_TASK] Stack remaining: %u words\n", stackRemaining);
            
            // Reset minimum heap counter periodically for trending
            // ESP.getMinFreeHeap(); // This resets the minimum counter on some ESP32 versions
        }
        
        // Task runs at 10Hz (low priority background tasks)
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    }
}