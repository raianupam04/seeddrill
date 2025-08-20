#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ==================== HARDWARE PIN DEFINITIONS ====================
#define GPS_RX_PIN          16
#define GPS_TX_PIN          17
#define R_PWM               25      // Right motor PWM
#define L_PWM               26      // Left motor PWM  
#define R_EN                27      // Right motor enable
#define L_EN                14      // Left motor enable
#define R_IS                35      // Right motor current sense
#define L_IS                34      // Left motor current sense
#define HALL_SENSOR_PIN     2       // Hall sensor for seed counting
#define CALIB_BUTTON_PIN    0       // Calibration button
#define LCD_SDA             21      // LCD I2C data
#define LCD_SCL             22      // LCD I2C clock

// ==================== ENHANCED MOTOR CONTROL PARAMETERS ====================
// Research-based motor parameters for agricultural applications
#define MOTOR_PWM_MIN       65      // Increased minimum for better torque
#define MOTOR_PWM_MAX       245     // Safe maximum with headroom
#define MOTOR_RPM_MAX       1200.0f // Realistic maximum for seed drill motors
#define MOTOR_TO_ROLLER_GEAR_RATIO  2.8f    // Optimized gear ratio
#define SEEDS_PER_REVOLUTION        12.0f   // Optimized seed distribution

// Motor efficiency parameters (research-based)
#define MOTOR_NOMINAL_EFFICIENCY    0.78f   // Typical DC motor efficiency under load
#define MOTOR_STATIC_FRICTION       55.0f   // PWM needed to overcome static friction
#define MOTOR_LOAD_COMPENSATION     1.35f   // Seed drill load factor
#define MOTOR_TEMPERATURE_COEFF     0.95f   // Temperature derating coefficient

// PWM control parameters
#define PWM_FREQUENCY              25000    // 25kHz for optimal motor performance
#define PWM_RESOLUTION             8        // 8-bit resolution (0-255)
#define PWM_RAMP_RATE              15.0f    // PWM change rate per update cycle
#define STARTUP_BOOST_PWM          120      // Enhanced startup boost
#define STARTUP_BOOST_DURATION     3000     // Startup boost duration (ms)

// ==================== PRECISION SEEDING PARAMETERS ====================
// Based on agricultural research for optimal seed placement
#define TARGET_SEED_SPACING        0.12f    // 12cm spacing for corn/soybeans
#define MIN_OPERATING_SPEED        0.8f     // 0.8 km/h minimum for precision
#define MAX_OPERATING_SPEED        12.0f    // 12 km/h maximum for accuracy
#define SEED_SPACING_TOLERANCE     0.02f    // ±2cm tolerance
#define SEED_DEPTH_COMPENSATION    1.05f    // 5% extra for seed depth variations

// Speed-dependent seeding parameters
#define LOW_SPEED_THRESHOLD        2.0f     // Below this speed, apply low-speed corrections
#define HIGH_SPEED_THRESHOLD       8.0f     // Above this speed, apply high-speed corrections
#define LOW_SPEED_CORRECTION       1.08f    // 8% over-seeding at low speeds
#define HIGH_SPEED_CORRECTION      0.96f    // 4% under-seeding at high speeds

// ==================== GPS PARAMETERS ====================
#define GPS_MIN_SATELLITES         5        // Increased for better accuracy
#define GPS_MAX_HDOP              3.0f      // Stricter HDOP requirement
#define GPS_TIMEOUT_MS            3000      // Shorter timeout for responsiveness
#define GPS_UPDATE_RATE           10        // 10Hz GPS update rate
#define GPS_ACCURACY_THRESHOLD    2.0f      // 2m accuracy threshold
#define GPS_DATA_MAX_AGE          2000      // Maximum age of GPS data (ms)

// ==================== ENHANCED CALIBRATION PARAMETERS ====================
#define EEPROM_VERSION            42
#define EEPROM_SIZE              512
#define NUM_CALIB_POINTS         8          // More points for better accuracy
#define MIN_R_SQUARED            0.90f      // Stricter R-squared requirement
#define MIN_VALID_RPM            15.0f      // Higher minimum RPM
#define MAX_VALID_RPM            800.0f     // Realistic maximum RPM
#define STABILIZATION_DELAY      5000       // Longer stabilization time
#define CALIBRATION_TIMEOUT      30000      // Calibration timeout

// Calibration quality thresholds
#define MIN_CALIBRATION_POINTS   4          // Minimum calibration points
#define MAX_CALIBRATION_ERROR    15.0f      // Maximum acceptable error
#define CALIBRATION_SLOPE_MIN    0.3f       // Minimum reasonable slope
#define CALIBRATION_SLOPE_MAX    1.2f       // Maximum reasonable slope
#define CALIBRATION_INTERCEPT_MIN 40.0f     // Minimum intercept
#define CALIBRATION_INTERCEPT_MAX 120.0f    // Maximum intercept

// ==================== SYSTEM PARAMETERS ====================
#define MIN_FREE_HEAP           15000       // Increased minimum free heap
#define WATCHDOG_TIMEOUT        30000       // Watchdog timeout
#define SYSTEM_UPDATE_INTERVAL  100         // System update interval (ms)
#define DIAGNOSTIC_INTERVAL     10000       // Diagnostic update interval (ms)
#define HEALTH_CHECK_INTERVAL   30000       // Health check interval (ms)

// System safety parameters
#define MAX_LOOP_TIME           200         // Maximum loop time (ms)
#define CPU_USAGE_THRESHOLD     80.0f       // CPU usage warning threshold
#define MEMORY_LEAK_THRESHOLD   5000        // Memory leak detection threshold

// ==================== FILTERING PARAMETERS ====================
#define SPEED_FILTER_ALPHA      0.3f        // Low-pass filter coefficient
#define RPM_FILTER_ALPHA        0.75f       // RPM measurement filter
#define PWM_FILTER_ALPHA        0.8f        // PWM output filter
#define ACCELERATION_FILTER     0.2f        // Acceleration filter coefficient

// Advanced filtering parameters
#define KALMAN_Q_SPEED          0.04f       // Speed process noise
#define KALMAN_Q_ACCEL          0.02f       // Acceleration process noise
#define KALMAN_R_BASE           0.08f       // Base measurement noise
#define VIBRATION_THRESHOLD     0.15f       // Vibration detection threshold

// ==================== PID CONTROL PARAMETERS ====================
#define DEFAULT_KP              1.2f        // Default proportional gain
#define DEFAULT_KI              0.25f       // Default integral gain
#define DEFAULT_KD              0.08f       // Default derivative gain
#define MAX_INTEGRAL            50.0f       // Maximum integral term
#define PID_UPDATE_RATE         50          // PID update rate (ms)

// PID tuning limits
#define PID_KP_MIN              0.5f
#define PID_KP_MAX              2.0f
#define PID_KI_MIN              0.1f
#define PID_KI_MAX              0.5f
#define PID_KD_MIN              0.02f
#define PID_KD_MAX              0.15f

// ==================== ERROR HANDLING PARAMETERS ====================
#define MAX_CONSECUTIVE_ERRORS  5           // Maximum consecutive errors
#define ERROR_RECOVERY_TIME     5000        // Error recovery time (ms)
#define EMERGENCY_STOP_TIMEOUT  10000       // Emergency stop timeout
#define SYSTEM_RESET_THRESHOLD  10          // System reset error threshold

// Performance monitoring
#define MAX_ACCEPTABLE_ERROR    15.0f       // Maximum RPM error percentage
#define HIGH_ERROR_THRESHOLD    25.0f       // High error warning threshold
#define STALL_DETECTION_PWM     200         // PWM for stall detection
#define STALL_DETECTION_RPM     100         // RPM for stall detection

// ==================== COMMUNICATION PARAMETERS ====================
#define SERIAL_BAUD_RATE        115200      // Serial communication baud rate
#define GPS_BAUD_RATE          9600         // GPS baud rate
#define I2C_FREQUENCY          100000       // I2C frequency (100kHz)
#define SPI_FREQUENCY          1000000      // SPI frequency (1MHz)

// Web server parameters
#define WEB_SERVER_PORT        80           // Web server port
#define WEBSOCKET_PORT         81           // WebSocket port
#define MAX_WEBSOCKET_CLIENTS  5            // Maximum WebSocket clients
#define WEB_UPDATE_INTERVAL    500          // Web interface update interval

// ==================== DISPLAY PARAMETERS ====================
#define LCD_ADDRESS            0x27         // LCD I2C address
#define LCD_COLUMNS            20           // LCD columns
#define LCD_ROWS               4            // LCD rows
#define DISPLAY_UPDATE_RATE    1000         // Display update rate (ms)
#define BACKLIGHT_TIMEOUT      30000        // Backlight timeout (ms)

// ==================== STRUCTURE DEFINITIONS ====================

// EEPROM data structure for calibration
struct EEPROMData {
    int version;                            // EEPROM version for compatibility
    float a;                                // Calibration coefficient A (slope)
    float b;                                // Calibration coefficient B (intercept)
    float reserved1;                        // Reserved for future use
    float reserved2;                        // Reserved for future use
    uint32_t checksum;                      // Data integrity checksum
};

// Enhanced control state structure
struct ControlState {
    // GPS data
    bool gpsLocked;                         // GPS lock status
    bool speedValid;                        // Speed validity flag
    float rawSpeedKmh;                      // Raw GPS speed in km/h
    float filteredSpeed;                    // Filtered speed in m/s
    float acceleration;                     // Acceleration in m/s²
    int satelliteCount;                     // Number of satellites
    float gpsHDOP;                          // Horizontal dilution of precision
    unsigned long lastGPSUpdate;            // Last GPS update timestamp
    
    // Motor control
    bool motorRunning;                      // Motor running status
    float targetRPM;                        // Target motor RPM
    float actualRPM;                        // Actual motor RPM
    float motorLoad;                        // Estimated motor load
    int currentPWM;                         // Current PWM value
    
    // System flags
    bool systemReady;                       // System ready status
    bool calibrationMode;                   // Calibration mode flag
    bool testMode;                          // Test mode flag
    bool emergencyStop;                     // Emergency stop flag
    unsigned long lastUpdate;               // Last update timestamp
    
    // Performance metrics
    float rpmError;                         // RPM tracking error
    float speedError;                       // Speed tracking error
    float efficiency;                       // System efficiency
    unsigned long operatingTime;            // Total operating time
};

// Detailed system statistics
struct DetailedStats {
    // Performance counters
    unsigned long loopCount;                // Main loop counter
    unsigned long totalRuntime;             // Total runtime in milliseconds
    float avgLoopTime;                      // Average loop time
    float maxLoopTime;                      // Maximum loop time
    float minLoopTime;                      // Minimum loop time
    float cpuUsage;                         // CPU usage percentage
    
    // Memory statistics
    uint32_t freeHeap;                      // Current free heap
    uint32_t minFreeHeap;                   // Minimum free heap
    uint32_t maxUsedHeap;                   // Maximum used heap
    
    // GPS statistics
    float gpsDataRate;                      // GPS data rate (Hz)
    int gpsPackets;                         // GPS packets received
    int gpsErrors;                          // GPS errors
    int gpsTimeouts;                        // GPS timeouts
    int currentPWM;                         // Current PWM value
    // Motor statistics
    float avgRPM;                           // Average RPM
    float maxRPM;                           // Maximum RPM
    float maxSpeed;                         // Maximum speed
    float actualSpacing;                    // Actual seed spacing
    float spacingError;                     // Seed spacing error
    
    // System health
    float totalDistance;                    // Total distance traveled
    float totalOperatingTime;               // Total operating time
    int wifiClients;                        // Connected WiFi clients
    String lastError;                       // Last error message
    String systemHealth;                    // System health status
};

// Motor parameter structure
struct MotorParams {
    // PID parameters
    float kp, ki, kd;                       // PID gains
    float integral;                         // Integral accumulator
    float lastError;                        // Previous error
    unsigned long lastUpdate;               // Last update time
    
    // Physical parameters
    float efficiency;                       // Motor efficiency
    float staticFriction;                   // Static friction compensation
    float loadCompensation;                 // Load compensation factor
    float temperatureCoeff;                 // Temperature coefficient
    
    // Environmental factors
    float soilDensityFactor;               // Soil density factor
    float moistureFactor;                   // Moisture factor
    float seedTypeFactor;                   // Seed type factor
};

// System configuration structure
struct SystemConfig {
    // Seeding parameters
    float targetSpacing;                    // Target seed spacing
    float seedsPerRevolution;               // Seeds per revolution
    float gearRatio;                        // Motor to roller gear ratio
    
    // Operating limits
    float minSpeed;                         // Minimum operating speed
    float maxSpeed;                         // Maximum operating speed
    float maxRPM;                          // Maximum RPM
    
    // Calibration data
    bool calibrated;                        // Calibration status
    float calibA;                           // Calibration slope
    float calibB;                           // Calibration intercept
    
    // System flags
    bool autoMode;                          // Automatic mode
    bool debugMode;                         // Debug mode
    bool webEnabled;                        // Web interface enabled
};

// ==================== GLOBAL VARIABLE DECLARATIONS ====================
// These variables are defined in their respective source files

// Motor control variables (defined in MotorControl.cpp)
extern float calib_a;                       // Calibration slope coefficient
extern float calib_b;                       // Calibration intercept coefficient
extern bool calibrated;                     // Calibration status flag
extern ControlState controlState;           // Main control state
extern bool emergencyStop;                  // Emergency stop flag
extern bool testMode;                       // Test mode flag
extern float testSpeedKmh;                  // Test speed in km/h
extern bool testSpeedSet;                   // Test speed set flag

// System statistics (defined in main file)
extern DetailedStats detailedStats;        // Detailed system statistics

// Configuration (defined in main file)
extern SystemConfig systemConfig;          // System configuration

// ==================== UTILITY MACROS ====================
#define CONSTRAIN(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))
#define MAP(x, in_min, in_max, out_min, out_max) (((x) - (in_min)) * ((out_max) - (out_min)) / ((in_max) - (in_min)) + (out_min))
#define ABS(x) ((x) < 0 ? -(x) : (x))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

// Debugging macros
#ifdef DEBUG_MODE
    #define DEBUG_PRINT(x) Serial.print(x)
    #define DEBUG_PRINTLN(x) Serial.println(x)
    #define DEBUG_PRINTF(fmt, ...) Serial.printf(fmt, ##__VA_ARGS__)
#else
    #define DEBUG_PRINT(x)
    #define DEBUG_PRINTLN(x)
    #define DEBUG_PRINTF(fmt, ...)
#endif

// ==================== FUNCTION MACROS ====================
#define IS_VALID_SPEED(speed) ((speed) >= MIN_OPERATING_SPEED && (speed) <= MAX_OPERATING_SPEED)
#define IS_VALID_RPM(rpm) ((rpm) >= 0 && (rpm) <= MOTOR_RPM_MAX)
#define IS_GPS_LOCKED() (controlState.gpsLocked && controlState.satelliteCount >= GPS_MIN_SATELLITES)
#define IS_SYSTEM_READY() (controlState.systemReady && !emergencyStop && ESP.getFreeHeap() > MIN_FREE_HEAP)

// Time conversion macros
#define MS_TO_SEC(ms) ((ms) / 1000.0f)
#define SEC_TO_MS(sec) ((sec) * 1000)
#define MIN_TO_MS(min) ((min) * 60 * 1000)
#define HOUR_TO_MS(hour) ((hour) * 60 * 60 * 1000)

// Unit conversion macros
#define KMH_TO_MS(kmh) ((kmh) / 3.6f)
#define MS_TO_KMH(ms) ((ms) * 3.6f)
#define RPM_TO_RPS(rpm) ((rpm) / 60.0f)
#define RPS_TO_RPM(rps) ((rps) * 60.0f)

// ==================== VERSION INFORMATION ====================
#define FIRMWARE_VERSION_MAJOR  2
#define FIRMWARE_VERSION_MINOR  1
#define FIRMWARE_VERSION_PATCH  0
#define FIRMWARE_VERSION_STRING "2.1.0"
#define BUILD_DATE             __DATE__
#define BUILD_TIME             __TIME__

#endif // CONFIG_H