// DualCoreManager.h - Dual Core Task Management for ESP32
#ifndef DUALCOREMANAGER_H
#define DUALCOREMANAGER_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// Forward declarations
struct GPSData;
struct ControlState;
struct KalmanState;
class ErrorHandler;

class DualCoreManager {
public:
    // Task handles
    TaskHandle_t gpsTaskHandle = NULL;
    TaskHandle_t sensorTaskHandle = NULL;
    TaskHandle_t motorTaskHandle = NULL;
    TaskHandle_t systemTaskHandle = NULL;
    
    // Communication queues
    QueueHandle_t gpsDataQueue;
    QueueHandle_t motorCommandQueue;
    QueueHandle_t errorQueue;
    QueueHandle_t logQueue;
    
    // Synchronization
    SemaphoreHandle_t controlStateMutex;
    SemaphoreHandle_t kalmanMutex;
    SemaphoreHandle_t serialMutex;
    
    // Configuration
    struct TaskConfig {
        uint32_t stackSize;
        UBaseType_t priority;
        BaseType_t coreId;
    };
    
private:
    bool isInitialized = false;
    
public:
    DualCoreManager();
    ~DualCoreManager();
    
    bool initialize();
    void startTasks();
    void stopTasks();
    
    // Task monitoring
    void printTaskStats();
    bool checkTaskHealth();
    
    // Inter-task communication helpers
    bool sendGPSData(const GPSData& data);
    bool receiveGPSData(GPSData& data, TickType_t timeout = 0);
    
    // Thread-safe access to shared data
    bool lockControlState(TickType_t timeout = pdMS_TO_TICKS(50));
    void unlockControlState();
    
    bool lockKalmanState(TickType_t timeout = pdMS_TO_TICKS(50));
    void unlockKalmanState();
    
    // Task functions (static for FreeRTOS)
    static void gpsProcessingTask(void* parameter);
    static void sensorProcessingTask(void* parameter);
    static void motorControlTask(void* parameter);
    static void systemManagementTask(void* parameter);
    
private:
    void createQueues();
    void createSemaphores();
    void deleteQueues();
    void deleteSemaphores();
};

// Data structures for inter-task communication
struct GPSData {
    float speedKmh;
    int satellites;
    float hdop;
    bool hasValidFix;
    unsigned long timestamp;
    double latitude;
    double longitude;
    float altitude;
};

struct MotorCommand {
    float targetRPM;
    bool enable;
    unsigned long timestamp;
};

struct SystemError {
    uint16_t code;
    uint8_t severity;
    unsigned long timestamp;
    char message[64];
};

struct LogEntry {
    uint8_t level;
    unsigned long timestamp;
    char message[128];
};

// Global instance
extern DualCoreManager dualCore;

// External references
extern ControlState controlState;
extern KalmanState kalman;
extern ErrorHandler errorHandler;

// Implementation
DualCoreManager::DualCoreManager() {
    // Constructor - initialize handles to NULL
    gpsDataQueue = NULL;
    motorCommandQueue = NULL;
    errorQueue = NULL;
    logQueue = NULL;
    
    controlStateMutex = NULL;
    kalmanMutex = NULL;
    serialMutex = NULL;
}

DualCoreManager::~DualCoreManager() {
    stopTasks();
    deleteQueues();
    deleteSemaphores();
}

bool DualCoreManager::initialize() {
    if (isInitialized) return true;
    
    Serial.println(F("[DUAL_CORE] Initializing dual-core system..."));
    
    // Create communication channels
    createQueues();
    createSemaphores();
    
    // Verify all resources were created successfully
    if (!gpsDataQueue || !motorCommandQueue || !errorQueue || 
        !controlStateMutex || !kalmanMutex) {
        Serial.println(F("[DUAL_CORE] Failed to create FreeRTOS objects"));
        return false;
    }
    
    isInitialized = true;
    Serial.println(F("[DUAL_CORE] Initialization complete"));
    return true;
}

void DualCoreManager::createQueues() {
    // Create queues with appropriate sizes
    gpsDataQueue = xQueueCreate(5, sizeof(GPSData));
    motorCommandQueue = xQueueCreate(3, sizeof(MotorCommand));
    errorQueue = xQueueCreate(20, sizeof(SystemError));
    logQueue = xQueueCreate(50, sizeof(LogEntry));
    
    if (gpsDataQueue) Serial.println(F("[DUAL_CORE] GPS data queue created"));
    if (motorCommandQueue) Serial.println(F("[DUAL_CORE] Motor command queue created"));
    if (errorQueue) Serial.println(F("[DUAL_CORE] Error queue created"));
    if (logQueue) Serial.println(F("[DUAL_CORE] Log queue created"));
}

void DualCoreManager::createSemaphores() {
    controlStateMutex = xSemaphoreCreateMutex();
    kalmanMutex = xSemaphoreCreateMutex();
    serialMutex = xSemaphoreCreateMutex();
    
    if (controlStateMutex) Serial.println(F("[DUAL_CORE] Control state mutex created"));
    if (kalmanMutex) Serial.println(F("[DUAL_CORE] Kalman mutex created"));
    if (serialMutex) Serial.println(F("[DUAL_CORE] Serial mutex created"));
}

void DualCoreManager::startTasks() {
    if (!isInitialized) {
        Serial.println(F("[DUAL_CORE] Not initialized - cannot start tasks"));
        return;
    }
    
    Serial.println(F("[DUAL_CORE] Starting tasks on both cores..."));
    
    // Core 0 tasks - GPS and sensor processing
    TaskConfig gpsConfig = {4096, 3, 0};  // High priority for GPS
    TaskConfig sensorConfig = {3072, 2, 0};
    
    xTaskCreatePinnedToCore(
        gpsProcessingTask,
        "GPS_Task",
        gpsConfig.stackSize,
        this,
        gpsConfig.priority,
        &gpsTaskHandle,
        gpsConfig.coreId
    );
    
    xTaskCreatePinnedToCore(
        sensorProcessingTask,
        "Sensor_Task", 
        sensorConfig.stackSize,
        this,
        sensorConfig.priority,
        &sensorTaskHandle,
        sensorConfig.coreId
    );
    
    // Core 1 tasks - Motor control and system management
    TaskConfig motorConfig = {4096, 4, 1};  // Highest priority for motor
    TaskConfig systemConfig = {3072, 1, 1}; // Lowest priority for system tasks
    
    xTaskCreatePinnedToCore(
        motorControlTask,
        "Motor_Task",
        motorConfig.stackSize,
        this,
        motorConfig.priority,
        &motorTaskHandle,
        motorConfig.coreId
    );
    
    xTaskCreatePinnedToCore(
        systemManagementTask,
        "System_Task",
        systemConfig.stackSize,
        this,
        systemConfig.priority,
        &systemTaskHandle,
        systemConfig.coreId
    );
    
    // Wait for tasks to start
    delay(100);
    
    Serial.printf("[DUAL_CORE] Tasks started - GPS: %s, Sensor: %s, Motor: %s, System: %s\n",
                 gpsTaskHandle ? "OK" : "FAIL",
                 sensorTaskHandle ? "OK" : "FAIL", 
                 motorTaskHandle ? "OK" : "FAIL",
                 systemTaskHandle ? "OK" : "FAIL");
}

void DualCoreManager::stopTasks() {
    Serial.println(F("[DUAL_CORE] Stopping all tasks..."));
    
    if (gpsTaskHandle) {
        vTaskDelete(gpsTaskHandle);
        gpsTaskHandle = NULL;
    }
    
    if (sensorTaskHandle) {
        vTaskDelete(sensorTaskHandle);
        sensorTaskHandle = NULL;
    }
    
    if (motorTaskHandle) {
        vTaskDelete(motorTaskHandle);
        motorTaskHandle = NULL;
    }
    
    if (systemTaskHandle) {
        vTaskDelete(systemTaskHandle);
        systemTaskHandle = NULL;
    }
    
    Serial.println(F("[DUAL_CORE] All tasks stopped"));
}

bool DualCoreManager::sendGPSData(const GPSData& data) {
    if (!gpsDataQueue) return false;
    
    // Use overwrite to always have latest data
    return xQueueOverwrite(gpsDataQueue, &data) == pdTRUE;
}

bool DualCoreManager::receiveGPSData(GPSData& data, TickType_t timeout) {
    if (!gpsDataQueue) return false;
    
    return xQueueReceive(gpsDataQueue, &data, timeout) == pdTRUE;
}

bool DualCoreManager::lockControlState(TickType_t timeout) {
    if (!controlStateMutex) return false;
    return xSemaphoreTake(controlStateMutex, timeout) == pdTRUE;
}

void DualCoreManager::unlockControlState() {
    if (controlStateMutex) {
        xSemaphoreGive(controlStateMutex);
    }
}

bool DualCoreManager::lockKalmanState(TickType_t timeout) {
    if (!kalmanMutex) return false;
    return xSemaphoreTake(kalmanMutex, timeout) == pdTRUE;
}

void DualCoreManager::unlockKalmanState() {
    if (kalmanMutex) {
        xSemaphoreGive(kalmanMutex);
    }
}

void DualCoreManager::printTaskStats() {
    Serial.println(F("\n=== TASK STATISTICS ==="));
    
    if (gpsTaskHandle) {
        UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(gpsTaskHandle);
        Serial.printf("GPS Task - Stack remaining: %u words, Core: %d\n", 
                     stackRemaining, xTaskGetAffinity(gpsTaskHandle));
    }
    
    if (sensorTaskHandle) {
        UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(sensorTaskHandle);
        Serial.printf("Sensor Task - Stack remaining: %u words, Core: %d\n", 
                     stackRemaining, xTaskGetAffinity(sensorTaskHandle));
    }
    
    if (motorTaskHandle) {
        UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(motorTaskHandle);
        Serial.printf("Motor Task - Stack remaining: %u words, Core: %d\n", 
                     stackRemaining, xTaskGetAffinity(motorTaskHandle));
    }
    
    if (systemTaskHandle) {
        UBaseType_t stackRemaining = uxTaskGetStackHighWaterMark(systemTaskHandle);
        Serial.printf("System Task - Stack remaining: %u words, Core: %d\n", 
                     stackRemaining, xTaskGetAffinity(systemTaskHandle));
    }
    
    // Queue statistics
    if (gpsDataQueue) {
        UBaseType_t waiting = uxQueueMessagesWaiting(gpsDataQueue);
        Serial.printf("GPS Queue: %u messages waiting\n", waiting);
    }
    
    if (errorQueue) {
        UBaseType_t waiting = uxQueueMessagesWaiting(errorQueue);
        Serial.printf("Error Queue: %u messages waiting\n", waiting);
    }
    
    Serial.printf("Free heap: %u bytes\n", ESP.getFreeHeap());
    Serial.println(F("========================"));
}

bool DualCoreManager::checkTaskHealth() {
    bool healthy = true;
    
    // Check stack usage - warn if less than 512 words remaining
    if (gpsTaskHandle && uxTaskGetStackHighWaterMark(gpsTaskHandle) < 512) {
        Serial.println(F("[WARNING] GPS task stack running low"));
        healthy = false;
    }
    
    if (sensorTaskHandle && uxTaskGetStackHighWaterMark(sensorTaskHandle) < 512) {
        Serial.println(F("[WARNING] Sensor task stack running low"));
        healthy = false;
    }
    
    if (motorTaskHandle && uxTaskGetStackHighWaterMark(motorTaskHandle) < 512) {
        Serial.println(F("[WARNING] Motor task stack running low"));
        healthy = false;
    }
    
    if (systemTaskHandle && uxTaskGetStackHighWaterMark(systemTaskHandle) < 512) {
        Serial.println(F("[WARNING] System task stack running low"));
        healthy = false;
    }
    
    // Check queue overflow
    if (errorQueue && uxQueueMessagesWaiting(errorQueue) > 15) {
        Serial.println(F("[WARNING] Error queue near full"));
        healthy = false;
    }
    
    return healthy;
}

void DualCoreManager::deleteQueues() {
    if (gpsDataQueue) {
        vQueueDelete(gpsDataQueue);
        gpsDataQueue = NULL;
    }
    
    if (motorCommandQueue) {
        vQueueDelete(motorCommandQueue);
        motorCommandQueue = NULL;
    }
    
    if (errorQueue) {
        vQueueDelete(errorQueue);
        errorQueue = NULL;
    }
    
    if (logQueue) {
        vQueueDelete(logQueue);
        logQueue = NULL;
    }
}

void DualCoreManager::deleteSemaphores() {
    if (controlStateMutex) {
        vSemaphoreDelete(controlStateMutex);
        controlStateMutex = NULL;
    }
    
    if (kalmanMutex) {
        vSemaphoreDelete(kalmanMutex);
        kalmanMutex = NULL;
    }
    
    if (serialMutex) {
        vSemaphoreDelete(serialMutex);
        serialMutex = NULL;
    }
}

#endif // DUALCOREMANAGER_H