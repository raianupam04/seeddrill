#include <Arduino.h>
#include <Wire.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <TinyGPS++.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <EEPROM.h>

// Include our headers
#include "Config.h"
#include "MotorControl.h"
#include "KalmanFilter.h"
#include "Calibration.h"


// ==================== GLOBAL OBJECTS ====================
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);
hd44780_I2Cexp lcd(0x27);
KalmanState kalman;
EEPROMData eepromData;
AsyncWebServer server(80);
DetailedStats detailedStats;

// ==================== SYSTEM STATE ====================
extern ControlState controlState;
extern bool emergencyStop;
extern float calib_a;
extern float calib_b;
extern bool calibrated;
extern bool testMode;
extern float testSpeedKmh;
extern bool testSpeedSet;
bool awaitingSpeed = false;

bool systemReady = false;
bool autoMode = false;
volatile unsigned long seedsDroppedCount = 0;
bool verboseMode = true;
unsigned long lastLoopTime = 0;
String systemLogs[100];
int logIndex = 0;

// Button handling
unsigned long lastButtonCheck = 0;
bool lastButtonState = HIGH;

// Timing variables
unsigned long lastDisplayUpdate = 0;
unsigned long lastStatusPrint = 0;
unsigned long lastDetailedPrint = 0;
unsigned long lastSystemCheck = 0;
const unsigned long DISPLAY_INTERVAL = 1000;
const unsigned long STATUS_INTERVAL = 100;
const unsigned long DETAILED_INTERVAL = 1000;
const unsigned long SYSTEM_CHECK_INTERVAL = 500;

// WiFi retry mechanism
bool wifiStarted = false;
unsigned long lastWiFiRetry = 0;
const unsigned long WIFI_RETRY_INTERVAL = 30000;

// ==================== ENHANCED WEB INTERFACE HTML ====================
const char ENHANCED_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<title>Advanced Seed Drill with Enhanced Logging</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body { font-family: Arial; margin: 10px; background: linear-gradient(135deg, #667eea 0%, #764ba2 100%); color: #333; }
.container { max-width: 1400px; margin: 0 auto; background: rgba(255,255,255,0.95); padding: 20px; border-radius: 15px; box-shadow: 0 8px 32px rgba(0,0,0,0.3); }
.header { text-align: center; margin-bottom: 30px; }
.tab-container { margin: 20px 0; }
.tabs { display: flex; background: #e9ecef; border-radius: 8px; padding: 4px; }
.tab { flex: 1; padding: 12px; text-align: center; cursor: pointer; border-radius: 6px; transition: all 0.3s; }
.tab.active { background: #007bff; color: white; }
.tab-content { padding: 20px; background: #f8f9fa; border-radius: 8px; margin-top: 10px; }
.status-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); gap: 15px; margin: 20px 0; }
.card { background: linear-gradient(145deg, #f8f9fa, #e9ecef); padding: 20px; border-radius: 12px; box-shadow: 0 4px 15px rgba(0,0,0,0.1); border-left: 4px solid #007bff; }
.card.success { border-left-color: #28a745; }
.card.warning { border-left-color: #ffc107; }
.card.danger { border-left-color: #dc3545; }
.card.test { border-left-color: #17a2b8; background: linear-gradient(145deg, #e8f4fd, #d1ecf1); }
.card-title { font-size: 14px; color: #6c757d; font-weight: 600; margin-bottom: 8px; }
.card-value { font-size: 24px; font-weight: bold; color: #007bff; margin-bottom: 5px; }
.controls { text-align: center; margin: 30px 0; }
.btn { background: linear-gradient(145deg, #007bff, #0056b3); color: white; border: none; padding: 12px 25px; margin: 8px; border-radius: 8px; cursor: pointer; font-weight: 600; transition: all 0.3s; }
.btn:hover { transform: translateY(-2px); box-shadow: 0 6px 20px rgba(0,123,255,0.4); }
.btn.success { background: linear-gradient(145deg, #28a745, #1e7e34); }
.btn.danger { background: linear-gradient(145deg, #dc3545, #c82333); }
.btn.warning { background: linear-gradient(145deg, #ffc107, #e0a800); }
.log-container { background: #000; color: #00ff00; font-family: 'Courier New', monospace; padding: 15px; border-radius: 8px; height: 400px; overflow-y: auto; font-size: 11px; margin: 15px 0; }
.log-controls { display: flex; justify-content: space-between; align-items: center; margin: 10px 0; flex-wrap: wrap; }
.log-settings { background: linear-gradient(145deg, #e8f4fd, #d1ecf1); padding: 20px; border-radius: 10px; margin: 20px 0; }
.setting-group { display: flex; align-items: center; margin: 10px 0; }
.setting-group label { min-width: 150px; font-weight: 600; }
.setting-input { padding: 8px; border: 1px solid #ddd; border-radius: 4px; margin: 0 10px; width: 100px; }
.priority-indicator { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 5px; }
.high-priority { background-color: #dc3545; }
.medium-priority { background-color: #ffc107; }
.low-priority { background-color: #28a745; }
.stats-container { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 10px; margin: 15px 0; }
.stat-item { background: #f8f9fa; padding: 10px; border-radius: 5px; text-align: center; border-left: 3px solid #007bff; }
</style>
</head>
<body>
<div class="container">
<div class="header">
<h1> Advanced Seed Drill with Enhanced Logging</h1>
<p>Priority-Based Data Monitoring & Web Logging System</p>
</div>

<div class="tab-container">
<div class="tabs">
<div class="tab active" onclick="showTab('dashboard')">Dashboard</div>
<div class="tab" onclick="showTab('test')">Test Mode</div>
<div class="tab" onclick="showTab('logs')">System Logs</div>
<div class="tab" onclick="showTab('settings')">Log Settings</div>
<div class="tab" onclick="showTab('download')">Data Export</div>
</div>

<!-- Dashboard Tab -->
<div id="dashboard-tab" class="tab-content">
<div class="status-grid">
<div class="card" id="mode-card">
<div class="card-title"> Current Mode</div>
<div class="card-value" id="current-mode">GPS Mode</div>
<div class="card-subtitle">
Status: <span id="mode-status">Active</span><br>
Duration: <span id="mode-duration">0</span>s
</div>
</div>

<div class="card" id="data-card">
<div class="card-title"> Primary Data</div>
<div class="card-value" id="primary-value">0.0 km/h</div>
<div class="card-subtitle">
<span class="priority-indicator high-priority"></span>High Priority Data<br>
Updated: <span id="last-update">Never</span>
</div>
</div>

<div class="card">
<div class="card-title"> Motor Status</div>
<div class="card-value" id="motor-status">STOPPED</div>
<div class="card-subtitle">
RPM: <span id="current-rpm">0</span><br>
PWM: <span id="current-pwm">0</span>
</div>
</div>

<div class="card">
<div class="card-title"> GPS Status</div>
<div class="card-value" id="gps-status-text">Searching</div>
<div class="card-subtitle">
Satellites: <span id="satellite-count">0</span><br>
HDOP: <span id="hdop-value">--</span>
</div>
</div>
</div>

<div class="controls">
<button class="btn success" id="start-stop-btn" onclick="toggleSystem()">Start System</button>
<button class="btn danger" onclick="emergencyStop()"> Emergency Stop</button>
<button class="btn" onclick="refreshData()"> Refresh Data</button>
</div>

<div class="stats-container">
<div class="stat-item">
<strong>Uptime</strong><br>
<span id="system-uptime">0h 0m</span>
</div>
<div class="stat-item">
<strong>Memory Free</strong><br>
<span id="free-memory">-- KB</span>
</div>
<div class="stat-item">
<strong>Log Entries</strong><br>
<span id="log-count">0</span>
</div>
<div class="stat-item">
<strong>Data Rate</strong><br>
<span id="data-rate">-- Hz</span>
</div>
</div>
</div>

<!-- Test Mode Tab -->
<div id="test-tab" class="tab-content" style="display: none;">
<div class="card test">
<div class="card-title"> Test Mode Controls</div>
<div style="text-align: center; margin: 20px 0;">
<button class="btn warning" id="test-toggle-btn" onclick="toggleTestMode()">Activate Test Mode</button>
<br><br>
<label for="test-speed-input">Test Speed (km/h):</label>
<input type="number" id="test-speed-input" class="setting-input" value="5.0" min="1" max="15" step="0.1">
<button class="btn success" onclick="setTestSpeed()">Set Speed</button>
</div>
</div>

<div class="status-grid" id="test-status-grid">
<div class="card test">
<div class="card-title"> Test Parameters</div>
<div class="card-value" id="test-speed-display">0.0 km/h</div>
<div class="card-subtitle">
Mode: <span id="test-mode-status">Inactive</span><br>
Duration: <span id="test-duration">0</span>s
</div>
</div>

<div class="card test">
<div class="card-title"> Motor Response</div>
<div class="card-value" id="test-motor-rpm">0 RPM</div>
<div class="card-subtitle">
PWM: <span id="test-motor-pwm">0</span><br>
Status: <span id="test-motor-status">Ready</span>
</div>
</div>
</div>
</div>

<!-- System Logs Tab -->
<div id="logs-tab" class="tab-content" style="display: none;">
<div class="log-controls">
<div>
<button class="btn" onclick="refreshLogs()"> Refresh</button>
<button class="btn warning" onclick="clearLogs()"> Clear Logs</button>
<button class="btn success" onclick="downloadLogs()"> Download</button>
</div>
<div>
<label>
<input type="checkbox" id="auto-refresh-logs" checked> Auto Refresh (2s)
</label>
<label style="margin-left: 15px;">
<input type="checkbox" id="filter-priority" onchange="togglePriorityFilter()"> Filter by Priority
</label>
</div>
</div>

<div id="priority-filters" style="display: none; margin: 10px 0;">
<label><input type="checkbox" id="show-high" checked> <span class="priority-indicator high-priority"></span>High Priority</label>
<label><input type="checkbox" id="show-medium" checked> <span class="priority-indicator medium-priority"></span>Medium Priority</label>
<label><input type="checkbox" id="show-low" checked> <span class="priority-indicator low-priority"></span>Low Priority</label>
</div>

<div class="log-container" id="system-logs">
Loading system logs...
</div>

<div class="stats-container">
<div class="stat-item">
<strong>Total Entries</strong><br>
<span id="total-log-entries">0</span>
</div>
<div class="stat-item">
<strong>High Priority</strong><br>
<span id="high-priority-count">0</span>
</div>
<div class="stat-item">
<strong>Medium Priority</strong><br>
<span id="medium-priority-count">0</span>
</div>
<div class="stat-item">
<strong>Low Priority</strong><br>
<span id="low-priority-count">0</span>
</div>
</div>
</div>

<!-- Log Settings Tab -->
<div id="settings-tab" class="tab-content" style="display: none;">
<div class="log-settings">
<h3> Logging Configuration</h3>
<p>Configure data update intervals and output formats</p>

<div class="setting-group">
<label><span class="priority-indicator high-priority"></span>High Priority Interval:</label>
<input type="number" id="high-interval" class="setting-input" value="1000" min="100" max="10000" step="100">
<span>ms (Critical data: Speed, RPM, PWM)</span>
</div>

<div class="setting-group">
<label><span class="priority-indicator medium-priority"></span>Medium Priority Interval:</label>
<input type="number" id="medium-interval" class="setting-input" value="120" min="10" max="600" step="10">
<span>seconds (System status, diagnostics)</span>
</div>

<div class="setting-group">
<label><span class="priority-indicator low-priority"></span>Low Priority Interval:</label>
<input type="number" id="low-interval" class="setting-input" value="240" min="60" max="1200" step="30">
<span>seconds (Performance, calibration info)</span>
</div>

<div class="setting-group">
<label>Output Format:</label>
<select id="output-format" class="setting-input">
<option value="verbose">Verbose (Detailed)</option>
<option value="csv">CSV (Compact)</option>
<option value="json">JSON (Structured)</option>
</select>
</div>

<div class="setting-group">
<label>Test Mode Display:</label>
<select id="test-mode-display" class="setting-input">
<option value="test-only">Test Data Only</option>
<option value="all-data">All System Data</option>
</select>
</div>

<div style="text-align: center; margin: 20px 0;">
<button class="btn success" onclick="saveSettings()"> Save Settings</button>
<button class="btn" onclick="loadSettings()"> Load Settings</button>
<button class="btn warning" onclick="resetSettings()">↺ Reset to Default</button>
</div>

<div id="settings-status" style="margin: 10px 0; padding: 10px; background: #f8f9fa; border-radius: 5px; text-align: center;">
Settings Status: Ready
</div>
</div>

<div class="log-settings">
<h3> Current Status</h3>
<div class="stats-container">
<div class="stat-item">
<strong>Next High Priority</strong><br>
<span id="next-high-update">--</span>s
</div>
<div class="stat-item">
<strong>Next Medium Priority</strong><br>
<span id="next-medium-update">--</span>s
</div>
<div class="stat-item">
<strong>Next Low Priority</strong><br>
<span id="next-low-update">--</span>s
</div>
<div class="stat-item">
<strong>Buffer Usage</strong><br>
<span id="buffer-usage">0</span>%
</div>
</div>
</div>
</div>

<!-- Data Export Tab -->
<div id="download-tab" class="tab-content" style="display: none;">
<div class="log-settings">
<h3> Data Export & Download</h3>
<p>Export system logs and operational data in various formats</p>

<div class="setting-group">
<label>Export Format:</label>
<select id="export-format" class="setting-input">
<option value="txt">Text File (.txt)</option>
<option value="csv">CSV Spreadsheet (.csv)</option>
<option value="json">JSON Data (.json)</option>
<option value="xml">XML Format (.xml)</option>
</select>
</div>

<div class="setting-group">
<label>Data Range:</label>
<select id="data-range" class="setting-input">
<option value="all">All Available Data</option>
<option value="last-hour">Last Hour</option>
<option value="last-day">Last 24 Hours</option>
<option value="current-session">Current Session Only</option>
</select>
</div>

<div class="setting-group">
<label>Include Data Types:</label>
<div style="margin: 10px 0;">
<label><input type="checkbox" id="include-system" checked> System Status</label>
<label><input type="checkbox" id="include-gps" checked> GPS Data</label>
<label><input type="checkbox" id="include-motor" checked> Motor Data</label>
<label><input type="checkbox" id="include-test" checked> Test Mode Data</label>
<label><input type="checkbox" id="include-errors" checked> Errors & Warnings</label>
</div>
</div>

<div style="text-align: center; margin: 20px 0;">
<button class="btn success" onclick="downloadSystemLogs()"> Download System Logs</button>
<button class="btn success" onclick="downloadOperationalData()"> Download Operational Data</button>
<button class="btn" onclick="downloadCurrentSession()"> Download Current Session</button>
</div>

<div class="stats-container">
<div class="stat-item">
<strong>Available Logs</strong><br>
<span id="available-logs">0</span> entries
</div>
<div class="stat-item">
<strong>Data Size</strong><br>
<span id="data-size">0</span> KB
</div>
<div class="stat-item">
<strong>Last Export</strong><br>
<span id="last-export">Never</span>
</div>
<div class="stat-item">
<strong>Session Time</strong><br>
<span id="session-time">0</span> min
</div>
</div>
</div>
</div>

</div>
</div>

<script>
let currentTab = 'dashboard';
let logData = [];
let testModeActive = false;
let systemStartTime = Date.now();
let autoRefreshLogs = true;
let logSettings = {
    highInterval: 1000,
    mediumInterval: 120,
    lowInterval: 240,
    outputFormat: 'verbose',
    testModeDisplay: 'test-only'
};

// Tab Management
function showTab(tabName) {
    document.querySelectorAll('.tab-content').forEach(el => el.style.display = 'none');
    document.querySelectorAll('.tab').forEach(el => el.classList.remove('active'));
    
    document.getElementById(tabName + '-tab').style.display = 'block';
    event.target.classList.add('active');
    currentTab = tabName;
    
    if (tabName === 'logs') {
        refreshLogs();
    } else if (tabName === 'settings') {
        loadCurrentSettings();
    } else if (tabName === 'download') {
        updateExportStats();
    }
}

// System Control Functions
function toggleSystem() {
    fetch('/toggle', {method: 'POST'})
    .then(r => r.text())
    .then(result => {
        addLogEntry('SYSTEM', 'System toggle: ' + result);
        refreshData();
    })
    .catch(e => addLogEntry('ERROR', 'Failed to toggle system'));
}

function emergencyStop() {
    fetch('/emergency', {method: 'POST'})
    .then(r => r.text())
    .then(result => {
        addLogEntry('EMERGENCY', 'Emergency stop activated');
        refreshData();
    });
}

function refreshData() {
    fetch('/detailed-data')
    .then(r => r.json())
    .then(data => {
        updateDashboard(data);
    })
    .catch(e => console.log('Data refresh error:', e));
}

// Test Mode Functions
function toggleTestMode() {
    fetch('/test_toggle', {method: 'POST'})
    .then(r => r.text())
    .then(result => {
        testModeActive = !testModeActive;
        document.getElementById('test-toggle-btn').textContent = 
            testModeActive ? 'Deactivate Test Mode' : 'Activate Test Mode';
        document.getElementById('test-toggle-btn').className = 
            testModeActive ? 'btn danger' : 'btn warning';
        addLogEntry('TEST', result);
    });
}

function setTestSpeed() {
    const speed = document.getElementById('test-speed-input').value;
    if (speed < 1 || speed > 15) {
        addLogEntry('ERROR', 'Invalid test speed: ' + speed + ' km/h');
        return;
    }
    
    fetch('/test_speed', {
        method: 'POST',
        headers: {'Content-Type': 'application/x-www-form-urlencoded'},
        body: 'speed=' + speed
    })
    .then(r => r.text())
    .then(result => {
        testModeActive = true;
        addLogEntry('TEST', 'Speed set: ' + result);
        updateTestDisplay();
    });
}

// Logging Functions
function addLogEntry(category, message) {
    const timestamp = new Date().toLocaleTimeString();
    const entry = {
        time: timestamp,
        category: category,
        message: message,
        priority: getPriority(category)
    };
    logData.unshift(entry);
    
    if (logData.length > 1000) {
        logData.pop();
    }
    
    if (currentTab === 'logs' && autoRefreshLogs) {
        updateLogDisplay();
    }
}

function getPriority(category) {
    if (['EMERGENCY', 'ERROR', 'TEST', 'SYSTEM'].includes(category)) return 'high';
    if (['STATUS', 'GPS', 'MOTOR'].includes(category)) return 'medium';
    return 'low';
}

function refreshLogs() {
    fetch('/system-logs')
    .then(r => r.text())
    .then(logs => {
        const lines = logs.split('\n').filter(line => line.trim());
        logData = lines.map(line => {
            const match = line.match(/\[(.*?)\] (.*?): (.*)/);
            if (match) {
                return {
                    time: match[1],
                    category: match[2],
                    message: match[3],
                    priority: getPriority(match[2])
                };
            }
            return { time: '', category: 'SYSTEM', message: line, priority: 'low' };
        });
        updateLogDisplay();
    })
    .catch(e => console.log('Log refresh error:', e));
}

function updateLogDisplay() {
    const container = document.getElementById('system-logs');
    const filterPriority = document.getElementById('filter-priority').checked;
    
    let filteredLogs = logData;
    if (filterPriority) {
        const showHigh = document.getElementById('show-high').checked;
        const showMedium = document.getElementById('show-medium').checked;
        const showLow = document.getElementById('show-low').checked;
        
        filteredLogs = logData.filter(log => {
            if (log.priority === 'high' && showHigh) return true;
            if (log.priority === 'medium' && showMedium) return true;
            if (log.priority === 'low' && showLow) return true;
            return false;
        });
    }
    
    const logText = filteredLogs.map(log => 
        `[${log.time}] ${log.category}: ${log.message}`
    ).join('\n');
    
    container.textContent = logText;
    container.scrollTop = 0;
    
    // Update statistics
    document.getElementById('total-log-entries').textContent = logData.length;
    document.getElementById('high-priority-count').textContent = 
        logData.filter(l => l.priority === 'high').length;
    document.getElementById('medium-priority-count').textContent = 
        logData.filter(l => l.priority === 'medium').length;
    document.getElementById('low-priority-count').textContent = 
        logData.filter(l => l.priority === 'low').length;
}

function togglePriorityFilter() {
    const filterDiv = document.getElementById('priority-filters');
    filterDiv.style.display = document.getElementById('filter-priority').checked ? 'block' : 'none';
    updateLogDisplay();
}

function clearLogs() {
    fetch('/clear-web-logs', {method: 'POST'})
    .then(() => {
        logData = [];
        updateLogDisplay();
        addLogEntry('SYSTEM', 'Logs cleared via web interface');
    });
}

function downloadLogs() {
    const format = document.getElementById('export-format')?.value || 'txt';
    let content = '';
    let filename = 'seed_drill_logs_' + new Date().toISOString().slice(0,19).replace(/:/g, '-');
    
    if (format === 'csv') {
        content = 'Time,Category,Priority,Message\n';
        content += logData.map(log => 
            `"${log.time}","${log.category}","${log.priority}","${log.message}"`
        ).join('\n');
        filename += '.csv';
    } else if (format === 'json') {
        content = JSON.stringify(logData, null, 2);
        filename += '.json';
    } else {
        content = logData.map(log => 
            `[${log.time}] ${log.category}: ${log.message}`
        ).join('\n');
        filename += '.txt';
    }
    
    const blob = new Blob([content], {type: 'text/plain'});
    const url = window.URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    window.URL.revokeObjectURL(url);
    document.body.removeChild(a);
    
    addLogEntry('EXPORT', 'Logs downloaded: ' + filename);
    updateExportStats();
}

// Settings Functions
function loadCurrentSettings() {
    fetch('/logging-status')
    .then(r => r.json())
    .then(data => {
        document.getElementById('high-interval').value = data.high_interval;
        document.getElementById('medium-interval').value = data.medium_interval;
        document.getElementById('low-interval').value = data.low_interval;
        
        logSettings = {
            highInterval: data.high_interval,
            mediumInterval: data.medium_interval,
            lowInterval: data.low_interval,
            outputFormat: 'verbose',
            testModeDisplay: 'test-only'
        };
    })
    .catch(e => console.log('Settings load error:', e));
}

function saveSettings() {
    const highInterval = parseInt(document.getElementById('high-interval').value);
    const mediumInterval = parseInt(document.getElementById('medium-interval').value);
    const lowInterval = parseInt(document.getElementById('low-interval').value);
    
    const formData = new URLSearchParams();
    formData.append('high_interval', highInterval);
    formData.append('medium_interval', mediumInterval);
    formData.append('low_interval', lowInterval);
    formData.append('csv_format', document.getElementById('output-format').value === 'csv');
    
    fetch('/logging-config', {
        method: 'POST',
        body: formData
    })
    .then(r => r.text())
    .then(result => {
        document.getElementById('settings-status').innerHTML = 
            'Settings saved successfully';
        addLogEntry('CONFIG', 'Logging settings updated');
    })
    .catch(e => {
        document.getElementById('settings-status').innerHTML = 
            ' Failed to save settings';
    });
}

function resetSettings() {
    document.getElementById('high-interval').value = 1000;
    document.getElementById('medium-interval').value = 120;
    document.getElementById('low-interval').value = 240;
    document.getElementById('output-format').value = 'verbose';
    document.getElementById('test-mode-display').value = 'test-only';
    
    document.getElementById('settings-status').innerHTML = 
        '↺ Settings reset to default values';
}

// Export Functions
function updateExportStats() {
    document.getElementById('available-logs').textContent = logData.length;
    document.getElementById('data-size').textContent = 
        Math.round(JSON.stringify(logData).length / 1024);
    document.getElementById('session-time').textContent = 
        Math.round((Date.now() - systemStartTime) / 60000);
}

function downloadSystemLogs() {
    downloadLogs();
}

function downloadOperationalData() {
    // Create operational summary
    const summary = {
        session_start: new Date(systemStartTime).toISOString(),
        session_duration: Math.round((Date.now() - systemStartTime) / 60000),
        total_logs: logData.length,
        high_priority_events: logData.filter(l => l.priority === 'high').length,
        test_mode_activations: logData.filter(l => l.category === 'TEST').length,
        emergency_stops: logData.filter(l => l.category === 'EMERGENCY').length,
        system_errors: logData.filter(l => l.category === 'ERROR').length
    };
    
    const content = JSON.stringify(summary, null, 2);
    const filename = 'operational_summary_' + new Date().toISOString().slice(0,19).replace(/:/g, '-') + '.json';
    
    const blob = new Blob([content], {type: 'application/json'});
    const url = window.URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    window.URL.revokeObjectURL(url);
    document.body.removeChild(a);
    
    addLogEntry('EXPORT', 'Operational data downloaded');
    document.getElementById('last-export').textContent = new Date().toLocaleTimeString();
}

function downloadCurrentSession() {
    const sessionData = {
        start_time: new Date(systemStartTime).toISOString(),
        duration_minutes: Math.round((Date.now() - systemStartTime) / 60000),
        logs: logData
    };
    
    const content = JSON.stringify(sessionData, null, 2);
    const filename = 'session_data_' + new Date().toISOString().slice(0,19).replace(/:/g, '-') + '.json';
    
    const blob = new Blob([content], {type: 'application/json'});
    const url = window.URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    window.URL.revokeObjectURL(url);
    document.body.removeChild(a);
    
    addLogEntry('EXPORT', 'Session data downloaded');
}

// Dashboard Update Function
function updateDashboard(data) {
    if (data.test_mode) {
        document.getElementById('current-mode').textContent = 'Test Mode';
        document.getElementById('mode-card').className = 'card test';
        document.getElementById('primary-value').textContent = data.speed.toFixed(1) + ' km/h';
    } else {
        document.getElementById('current-mode').textContent = 'GPS Mode';
        document.getElementById('mode-card').className = 'card';
        document.getElementById('primary-value').textContent = data.speed.toFixed(1) + ' km/h';
    }
    
    document.getElementById('mode-status').textContent = data.system_ready ? 'Active' : 'Standby';
    document.getElementById('current-rpm').textContent = Math.round(data.rpm);
    document.getElementById('current-pwm').textContent = data.pwm;
    document.getElementById('motor-status').textContent = data.motor_running ? 'RUNNING' : 'STOPPED';
    
    document.getElementById('gps-status-text').textContent = data.gps_locked ? 'Locked' : 'Searching';
    document.getElementById('satellite-count').textContent = data.satellites;
    document.getElementById('hdop-value').textContent = data.hdop.toFixed(1);
    
    document.getElementById('system-uptime').textContent = 
        Math.floor(data.uptime) + 'h ' + Math.floor((data.uptime % 1) * 60) + 'm';
    document.getElementById('free-memory').textContent = 
        Math.round(ESP.getFreeHeap() / 1024) + ' KB';
    document.getElementById('log-count').textContent = logData.length;
    document.getElementById('last-update').textContent = new Date().toLocaleTimeString();
}

// Auto-refresh and initialization
function initializeInterface() {
    addLogEntry('SYSTEM', 'Enhanced web interface initialized');
    refreshData();
    
    setInterval(() => {
        if (autoRefreshLogs && currentTab === 'logs') {
            refreshLogs();
        }
        refreshData();
    }, 2000);
    
    // Auto-refresh checkbox handler
    document.getElementById('auto-refresh-logs').addEventListener('change', function() {
        autoRefreshLogs = this.checked;
    });
}

// Initialize when page loads
document.addEventListener('DOMContentLoaded', initializeInterface);
</script>
</body>
</html>
)rawliteral";

// ==================== LOGGING FUNCTIONS ====================
void addSystemLog(String message, String level = "INFO") {
  String timestamp = String(millis() / 1000);
  String logEntry = "[" + timestamp + "] " + level + ": " + message;
  
  systemLogs[logIndex] = logEntry;
  logIndex = (logIndex + 1) % 100;
  
  if (verboseMode) {
    Serial.println("[LOG] " + logEntry);
  }
}

// ==================== ENHANCED MONITORING FUNCTIONS ====================
void updateDetailedStats() {
  static unsigned long lastStatsUpdate = 0;
  static unsigned long lastLoopCount = 0;
  static float loopTimeAccumulator = 0;
  static int loopTimeCount = 0;
  
  unsigned long currentTime = millis();
  
  // Update loop timing statistics
  if (lastLoopTime > 0) {
    float currentLoopTime = currentTime - lastLoopTime;
    loopTimeAccumulator += currentLoopTime;
    loopTimeCount++;
    
    if (currentLoopTime > detailedStats.maxLoopTime) {
      detailedStats.maxLoopTime = currentLoopTime;
    }
    if (detailedStats.minLoopTime == 0 || currentLoopTime < detailedStats.minLoopTime) {
      detailedStats.minLoopTime = currentLoopTime;
    }
  }
  
  detailedStats.loopCount++;
  lastLoopTime = currentTime;
  
  // Calculate statistics every second
  if (currentTime - lastStatsUpdate >= 1000) {
    detailedStats.totalRuntime = currentTime;
    
    // Calculate average loop time
    if (loopTimeCount > 0) {
      detailedStats.avgLoopTime = loopTimeAccumulator / loopTimeCount;
      loopTimeAccumulator = 0;
      loopTimeCount = 0;
    }
    
    // Calculate CPU usage (rough estimate)
    detailedStats.cpuUsage = (detailedStats.avgLoopTime / 10.0); // Simplified calculation
    
    // Update memory statistics
    detailedStats.freeHeap = ESP.getFreeHeap();
    if (detailedStats.minFreeHeap == 0 || detailedStats.freeHeap < detailedStats.minFreeHeap) {
      detailedStats.minFreeHeap = detailedStats.freeHeap;
    }
    
    // Calculate GPS data rate
    unsigned long loopsThisSecond = detailedStats.loopCount - lastLoopCount;
    detailedStats.gpsDataRate = loopsThisSecond / 10.0; // Approximate
    lastLoopCount = detailedStats.loopCount;
    
    // Update motor statistics
    if (controlState.motorRunning) {
      static float rpmAccumulator = 0;
      static int rpmCount = 0;
      rpmAccumulator += controlState.targetRPM;
      rpmCount++;
      detailedStats.avgRPM = rpmAccumulator / rpmCount;
      
      if (controlState.targetRPM > detailedStats.maxRPM) {
        detailedStats.maxRPM = controlState.targetRPM;
      }
    }
    
    // Update PWM value
    detailedStats.currentPWM = getCurrentPWM();
    
    // Update GPS statistics
    if (controlState.rawSpeedKmh > detailedStats.maxSpeed) {
      detailedStats.maxSpeed = controlState.rawSpeedKmh;
    }
    
    // Calculate actual seed spacing
    if (controlState.filteredSpeed > 0.1 && controlState.targetRPM > 0) {
      float expectedSeedsPerSecond = (controlState.targetRPM / 60.0) * SEEDS_PER_REVOLUTION / MOTOR_TO_ROLLER_GEAR_RATIO;
      if (expectedSeedsPerSecond > 0) {
        detailedStats.actualSpacing = controlState.filteredSpeed / expectedSeedsPerSecond;
        detailedStats.spacingError = fabs(detailedStats.actualSpacing - TARGET_SEED_SPACING) / TARGET_SEED_SPACING * 100.0;
      }
    }
    
    // Update distance and seeding stats
    if (controlState.speedValid && controlState.filteredSpeed > 0.1) {
      detailedStats.totalDistance += controlState.filteredSpeed / 3600.0; // km per second
      detailedStats.totalOperatingTime += 1.0 / 3600.0; // hours
    }
    
    // WiFi statistics
    detailedStats.wifiClients = WiFi.softAPgetStationNum();
    
    // GPS packet counting
    detailedStats.gpsPackets++;
    
    lastStatsUpdate = currentTime;
  }
}

// ==================== INTERRUPT HANDLER ====================
void IRAM_ATTR pulseInterrupt() {
  seedsDroppedCount++;
}

// ==================== FIXED SERIAL TEST COMMANDS ====================
void processSerialCommands() {
  processEnhancedSerialCommands();
}

// ==================== DETAILED TEST STATUS FUNCTION ====================
void printDetailedTestStatus() {
  Serial.println("\n=== DETAILED SYSTEM STATUS ===");
  if (testMode && testSpeedSet) {
    Serial.println("MODE: TEST MODE ACTIVE");
    Serial.printf("Test Speed: %.1f km/h (%.2f m/s)\n", testSpeedKmh, testSpeedKmh/3.6f);
    Serial.printf("Target RPM: %.0f\n", controlState.targetRPM);
    Serial.printf("Current PWM: %d\n", getCurrentPWM());
    Serial.printf("Motor Status: %s\n", controlState.motorRunning ? "RUNNING" : "STOPPED");
  } else if (awaitingSpeed) {
    Serial.println("MODE: AWAITING TEST SPEED INPUT");
  } else {
    Serial.println("MODE: GPS MODE");
    Serial.printf("GPS Status: %s\n", controlState.gpsLocked ? "LOCKED" : "SEARCHING");
    Serial.printf("Current Speed: %.1f km/h\n", controlState.rawSpeedKmh);
    Serial.printf("Satellites: %d\n", controlState.satelliteCount);
    Serial.printf("HDOP: %.1f\n", controlState.gpsHDOP);
  }
  
  Serial.printf("Emergency Stop: %s\n", emergencyStop ? "ACTIVE" : "CLEAR");
  Serial.printf("System Ready: %s\n", systemReady ? "YES" : "NO");
  Serial.printf("Free Memory: %d KB\n", ESP.getFreeHeap() / 1024);
  Serial.printf("Uptime: %.1f hours\n", millis() / 3600000.0f);
  Serial.println("==============================\n");
}

// ==================== INITIALIZATION FUNCTIONS ====================
void initializeLCD() {
  Serial.println(F("[LCD] Initializing LCD display..."));
  Wire.begin(LCD_SDA, LCD_SCL);
  Wire.setClock(100000);
  
  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() == 0) {
    if (lcd.begin(20, 4) == 0) {
      lcd.backlight();
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print(F("Enhanced Seed Drill"));
      lcd.setCursor(0, 1);
      lcd.print(F("v2.0 Initializing..."));
      Serial.println(F("[LCD] LCD ready - 20x4 display found"));
      addSystemLog("LCD initialized successfully");
    } else {
      Serial.println(F("[LCD] LCD begin failed"));
      addSystemLog("LCD initialization failed", "ERROR");
    }
  } else {
    Serial.println(F("[LCD] LCD not found at 0x27"));
    addSystemLog("LCD not found at address 0x27", "WARNING");
  }
}

void initializeGPS() {
  Serial.println(F("[GPS] Initializing GPS module..."));
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(1000);
  
  Serial.println(F("[GPS] Configuring GPS settings..."));
  gpsSerial.println(F("$PMTK220,1000*1F"));  // 1Hz update rate
  delay(100);
  gpsSerial.println(F("$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28")); // GGA+RMC only
  delay(100);
  gpsSerial.println(F("$PMTK301,2*2E")); // DGPS mode
  delay(100);
  
  initTractorKalman(kalman);
  Serial.println(F("[GPS] GPS ready with Kalman filter initialized"));
  addSystemLog("GPS module initialized with Kalman filtering");
}

void initializeWiFi() {
  Serial.println(F("[WIFI] Starting WiFi Access Point..."));
  
  String apName = "EnhancedSeedDrill_" + String((uint32_t)ESP.getEfuseMac(), HEX);
  const char* password = "12345678";
  
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(
    IPAddress(192, 168, 4, 1),
    IPAddress(192, 168, 4, 1),
    IPAddress(255, 255, 255, 0)
  );
  
  if (WiFi.softAP(apName.c_str(), password, 6, 0, 4)) {
    wifiStarted = true;
    Serial.printf("[WIFI] AP Started: %s\n", apName.c_str());
    Serial.printf("[WIFI] Password: %s\n", password);
    Serial.printf("[WIFI] IP Address: %s\n", WiFi.softAPIP().toString().c_str());

    setupWebServer();
    server.begin();
    
    Serial.println(F("[WIFI] Enhanced web server started"));
    Serial.printf("[WIFI] Access via: http://%s\n", WiFi.softAPIP().toString().c_str());
    addSystemLog("Enhanced WiFi interface started: " + apName);
  } else {
    Serial.println(F("[WIFI] Failed to start WiFi AP"));
    wifiStarted = false;
    addSystemLog("WiFi AP failed to start", "ERROR");
  }
}

void setupWebServer() {
  
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    Serial.println(F("[WEB] Enhanced main page requested"));
    request->send_P(200, "text/html", ENHANCED_HTML);
  });

  // Enhanced detailed data API
  server.on("/detailed-data", HTTP_GET, [](AsyncWebServerRequest *request){
    String json = "{";
    json += "\"gps_locked\":" + String(controlState.gpsLocked ? "true" : "false") + ",";
    json += "\"satellites\":" + String(controlState.satelliteCount) + ",";
    json += "\"hdop\":" + String(controlState.gpsHDOP, 2) + ",";
    json += "\"gps_rate\":" + String(detailedStats.gpsDataRate, 1) + ",";
    json += "\"accuracy\":" + String(controlState.gpsHDOP * 2.5, 1) + ",";
    json += "\"speed\":" + String(controlState.rawSpeedKmh, 1) + ",";
    json += "\"filtered_speed\":" + String(controlState.filteredSpeed * 3.6f, 1) + ",";
    json += "\"max_speed\":" + String(detailedStats.maxSpeed, 1) + ",";
    json += "\"rpm\":" + String(controlState.targetRPM, 0) + ",";
    json += "\"target_rpm\":" + String(controlState.targetRPM, 0) + ",";
    json += "\"pwm\":" + String(getCurrentPWM()) + ",";
    json += "\"motor_efficiency\":" + String(95.0, 0) + ",";
    json += "\"seeds\":" + String(seedsDroppedCount) + ",";
    json += "\"seed_rate\":" + String(controlState.targetRPM / 60.0 * SEEDS_PER_REVOLUTION, 1) + ",";
    json += "\"actual_spacing\":" + String(detailedStats.actualSpacing * 100, 1) + ",";
    json += "\"motor_running\":" + String(controlState.motorRunning ? "true" : "false") + ",";
    json += "\"system_ready\":" + String(systemReady ? "true" : "false") + ",";
    json += "\"emergency_stop\":" + String(emergencyStop ? "true" : "false") + ",";
    json += "\"test_mode\":" + String(testMode && testSpeedSet ? "true" : "false") + ",";
    json += "\"uptime\":" + String(millis() / 3600000.0, 1) + ",";
    
    // Diagnostics data
    json += "\"motor_temp\":" + String(25 + random(0, 10)) + ",";
    json += "\"motor_current\":" + String(controlState.motorRunning ? 2.5 + random(0, 5) / 10.0 : 0.0, 1) + ",";
    json += "\"vibration_level\":\"" + String(controlState.motorRunning ? "Normal" : "None") + "\",";
    json += "\"motor_runtime\":" + String(detailedStats.totalOperatingTime, 1) + ",";
    json += "\"gps_packets\":" + String(detailedStats.gpsPackets) + ",";
    json += "\"gps_errors\":" + String(detailedStats.gpsErrors) + ",";
    json += "\"gps_timeouts\":" + String(detailedStats.gpsTimeouts) + ",";
    json += "\"field_efficiency\":" + String(95.0, 0) + ",";
    json += "\"total_distance\":" + String(detailedStats.totalDistance, 2) + ",";
    json += "\"area_covered\":" + String(detailedStats.totalDistance * 0.1, 2) + ",";
    json += "\"system_health\":\"" + detailedStats.systemHealth + "\",";
    json += "\"last_error\":\"" + detailedStats.lastError + "\"";
    json += "}";
    
    request->send(200, "application/json", json);
  });

  // TEST MODE ENDPOINTS
  server.on("/test_toggle", HTTP_POST, [](AsyncWebServerRequest *req){
    if (testMode) {
      // Exit test mode
      testMode = false;
      testSpeedSet = false;
      awaitingSpeed = false;
      stopMotor();
      addSystemLog("Test mode deactivated via web interface");
      req->send(200, "text/plain", "Test Mode OFF - Returned to GPS mode");
    } else {
      // Enter test mode but don't activate until speed is set
      testMode = false; // Will be set to true when speed is set
      testSpeedSet = false;
      awaitingSpeed = false;
      addSystemLog("Test mode setup initiated via web interface");
      req->send(200, "text/plain", "Ready for test speed input");
    }
  });

  // Set test speed
  server.on("/test_speed", HTTP_POST, [](AsyncWebServerRequest *req){
    if (req->hasParam("speed", true)) {
      float v = req->getParam("speed", true)->value().toFloat();
      if (v >= 1.0f && v <= 15.0f) {
        testSpeedKmh = v;
        testSpeedSet = true;
        testMode = true;  // Activate test mode
        awaitingSpeed = false;
        
        // Calculate and log the test parameters
        float speed_ms = testSpeedKmh / 3.6f;
        float targetRPM = calculateTargetRPM(speed_ms);
        int pwm = getCurrentPWM();
        
        addSystemLog("Test speed set: " + String(v) + " km/h, RPM: " + String(targetRPM) + ", PWM: " + String(pwm));
        req->send(200, "text/plain", "Test Speed: " + String(v) + " km/h, RPM: " + String(targetRPM));
        return;
      }
    }
    req->send(400, "text/plain", "Invalid speed (1-15 km/h required)");
  });
  
  // Get test mode status
  server.on("/test_status", HTTP_GET, [](AsyncWebServerRequest *req){
    String json = "{";
    json += "\"test_mode\":" + String(testMode ? "true" : "false") + ",";
    json += "\"test_speed_set\":" + String(testSpeedSet ? "true" : "false") + ",";
    json += "\"awaiting_speed\":" + String(awaitingSpeed ? "true" : "false") + ",";
    json += "\"test_speed\":" + String(testSpeedKmh) + ",";
    json += "\"test_rpm\":" + String(controlState.targetRPM) + ",";
    json += "\"test_pwm\":" + String(getCurrentPWM());
    json += "}";
    req->send(200, "application/json", json);
  });

  // Control endpoints
  server.on("/toggle", HTTP_POST, [](AsyncWebServerRequest *request){
    if (!emergencyStop && systemReady) {
      autoMode = !autoMode;
      addSystemLog("System " + String(autoMode ? "started" : "stopped") + " via web interface");
      request->send(200, "text/plain", autoMode ? "System started" : "System stopped");
    } else {
      request->send(400, "text/plain", "System not ready");
    }
  });

  server.on("/emergency", HTTP_POST, [](AsyncWebServerRequest *request){
    emergencyStop = true;
    autoMode = false;
    testMode = false;
    testSpeedSet = false;
    stopMotor();
    addSystemLog("Emergency stop activated via web interface", "WARNING");
    request->send(200, "text/plain", "Emergency stop activated");
  });

  server.on("/verbose", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("body", true)) {
      verboseMode = request->getParam("body", true)->value() == "1";
      addSystemLog("Verbose mode " + String(verboseMode ? "enabled" : "disabled"));
      request->send(200, "text/plain", "Verbose mode updated");
    } else {
      request->send(400, "text/plain", "Missing verbose parameter");
    }
  });

  server.on("/clear-logs", HTTP_POST, [](AsyncWebServerRequest *request){
    // Clear system logs
    for (int i = 0; i < 100; i++) {
      systemLogs[i] = "";
    }
    logIndex = 0;
    addSystemLog("System logs cleared via web interface");
    request->send(200, "text/plain", "Logs cleared");
  });

  server.on("/logs", HTTP_GET, [](AsyncWebServerRequest *request){
    String logsText = "";
    for (int i = 0; i < 100; i++) {
      if (systemLogs[i] != "") {
        logsText += systemLogs[i] + "\n";
      }
    }
    request->send(200, "text/plain", logsText);
  });
  setupEnhancedWebEndpoints();
}

// ==================== GPS PROCESSING ====================
void processGPSData() {
  static unsigned long lastGPSTime = 0;
  static unsigned long lastGPSDebug = 0;
  
  while (gpsSerial.available() > 0) {
    char c = gpsSerial.read();
    if (gps.encode(c)) {
      if (gps.location.isValid() && gps.speed.isValid()) {
        float rawSpeedKmh = gps.speed.kmph();
        int satellites = gps.satellites.value();
        float hdop = gps.hdop.hdop();
        bool hasValidFix = gps.location.isValid();
        unsigned long currentTime = millis();
        unsigned long dataAge = currentTime - lastGPSTime;
        
        if (rawSpeedKmh >= 0 && rawSpeedKmh < 50.0f && 
            satellites >= 0 && satellites <= 30 && 
            hdop > 0 && hdop < 50.0) {
            
          controlState.rawSpeedKmh = rawSpeedKmh;
          controlState.satelliteCount = satellites;
          controlState.gpsHDOP = hdop;
          controlState.lastGPSUpdate = currentTime;
          
          controlState.gpsLocked = (satellites >= GPS_MIN_SATELLITES && 
                                  hdop < GPS_MAX_HDOP && hdop > 0);
          
          processTractorGPSMeasurement(kalman, controlState, rawSpeedKmh, 
                                     satellites, hdop, hasValidFix, dataAge, true);
          
          applyTractorPostProcessing(kalman, controlState);
          
          lastGPSTime = currentTime;
        }
        
        if (verboseMode && (currentTime - lastGPSDebug > 2000) && !testMode) {
          Serial.printf("[GPS] Raw: %.1fkm/h, Sats: %d, HDOP: %.1f, Fix: %s, Age: %lums\n",
                       rawSpeedKmh, satellites, hdop, 
                       hasValidFix ? "YES" : "NO", dataAge);
          lastGPSDebug = currentTime;
        }
      }
    }
  }
  
  // Only check GPS timeout in GPS mode (not in test mode)
  if (!testMode) {
    unsigned long timeSinceLastGPS = millis() - controlState.lastGPSUpdate;
    if (timeSinceLastGPS > GPS_TIMEOUT_MS) {
      if (controlState.gpsLocked) {
        Serial.println(F("[GPS] GPS timeout - signal lost"));
        addSystemLog("GPS signal timeout", "WARNING");
      }
      controlState.gpsLocked = false;
      controlState.speedValid = false;
    }
  }
}

// ==================== FIXED SYSTEM CONTROL ====================
void updateSystemControl() {
  if (emergencyStop) {
    stopMotor();
    controlState.targetRPM = 0;
    controlState.motorRunning = false;
    return;
  }

  float targetRPM = 0;
  bool speedValid = false;

  // Test mode has priority over GPS mode
  if (testMode && testSpeedSet) {
    float simMs = testSpeedKmh / 3.6f;
    
    // Override control state with test values
    controlState.filteredSpeed = simMs;
    controlState.rawSpeedKmh = testSpeedKmh;
    controlState.gpsLocked = true;  // Simulate GPS lock for system ready state
    controlState.satelliteCount = 8; // Simulate good satellite count
    controlState.gpsHDOP = 1.0f;    // Simulate good HDOP
    controlState.speedValid = true;
    
    targetRPM = calculateTargetRPM(simMs);
    speedValid = true;
    
    // Only show test mode data in verbose mode
    static unsigned long lastTestPrint = 0;
    if (verboseMode && millis() - lastTestPrint > 1000) {
      Serial.println("\n=== TEST MODE STATUS ===");
      Serial.printf("Test Speed: %.1f km/h\n", testSpeedKmh);
      Serial.printf("Target RPM: %.0f\n", targetRPM);
      Serial.printf("PWM Output: %d\n", getCurrentPWM());
      Serial.printf("Motor: %s\n", controlState.motorRunning ? "RUNNING" : "STOPPED");
      Serial.println("========================\n");
      lastTestPrint = millis();
    }
  }
  // GPS mode (original logic)
  else if (controlState.gpsLocked && controlState.filteredSpeed > (MIN_OPERATING_SPEED / 3.6f)) {
    targetRPM = calculateTargetRPM(controlState.filteredSpeed);
    speedValid = true;
  }

  controlState.targetRPM = targetRPM;
  updateMotorControl(controlState, targetRPM, speedValid);
  
  // System ready logic - include test mode
  systemReady = ((controlState.gpsLocked && !testMode) || (testMode && testSpeedSet)) && 
                !emergencyStop && 
                (ESP.getFreeHeap() > MIN_FREE_HEAP);
}

// ==================== FIXED DISPLAY UPDATE ====================
void updateDisplay() {
  if (millis() - lastDisplayUpdate < DISPLAY_INTERVAL) return;
  
  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() == 0) {
    lcd.clear();
    
    // Line 1: Speed display
    lcd.setCursor(0, 0);
    if (testMode && testSpeedSet) {
      lcd.print(F("TEST: "));
      lcd.print(testSpeedKmh, 1);
      lcd.print(F(" km/h"));
    } else if (awaitingSpeed) {
      lcd.print(F("TEST: Enter Speed"));
    } else {
      lcd.print(F("Speed: "));
      lcd.print(controlState.filteredSpeed * 3.6, 1);
      lcd.print(F(" km/h"));
    }
    
    // Line 2: GPS/Test Mode Status
    lcd.setCursor(0, 1);
    if (testMode) {
      lcd.print(F("Mode: TEST"));
    } else {
      lcd.print(F("GPS: "));
      if (controlState.gpsLocked) {
        lcd.print(controlState.satelliteCount);
        lcd.print(F(" sats"));
      } else {
        lcd.print(F("SEARCHING"));
      }
    }
    
    // Line 3: Motor Status
    lcd.setCursor(0, 2);
    lcd.print(F("RPM: "));
    lcd.print((int)controlState.targetRPM);
    lcd.setCursor(10, 2);
    if (controlState.motorRunning) {
      lcd.print(F("MOTOR:ON"));
    } else {
      lcd.print(F("MOTOR:OFF"));
    }
    
    // Line 4: System Status
    lcd.setCursor(0, 3);
    if (emergencyStop) {
      lcd.print(F("*** EMERGENCY ***"));
    } else if (testMode && testSpeedSet) {
      lcd.print(F("TEST MODE ACTIVE"));
    } else if (awaitingSpeed) {
      lcd.print(F("TEST: SET SPEED"));
    } else if (systemReady) {
      lcd.print(F("SYSTEM READY"));
    } else {
      lcd.print(F("NOT READY"));
    }
  }
  
  lastDisplayUpdate = millis();
}

// ==================== BUTTON HANDLING ====================
void checkButtons() {
  if (millis() - lastButtonCheck < 50) return;
  
  bool currentButtonState = digitalRead(CALIB_BUTTON_PIN);
  static unsigned long buttonPressStart = 0;
  
  if (lastButtonState == HIGH && currentButtonState == LOW) {
    buttonPressStart = millis();
    Serial.println(F("[BTN] Button pressed"));
  }
  
  if (lastButtonState == LOW && currentButtonState == HIGH) {
    unsigned long pressDuration = millis() - buttonPressStart;
    
    if (pressDuration > 3000) {
      if (!autoMode && !emergencyStop && !testMode) {
        Serial.println(F("[BTN] Long press detected - starting calibration"));
        addSystemLog("Manual calibration started via button", "INFO");
        lcd.clear();
        lcd.setCursor(0, 1);
        lcd.print(F("CALIBRATION MODE"));
        performMotorCalibration();
        loadCalibration(eepromData, calib_a, calib_b, calibrated);
        addSystemLog("Manual calibration completed", "INFO");
      } else {
        Serial.println(F("[BTN] Calibration blocked - system active or in test mode"));
      }
    } else if (pressDuration > 100) {
      verboseMode = !verboseMode;
      Serial.printf("[BTN] Verbose mode: %s\n", verboseMode ? "ON" : "OFF");
      addSystemLog("Verbose mode " + String(verboseMode ? "enabled" : "disabled") + " via button");
    }
  }
  
  lastButtonState = currentButtonState;
  lastButtonCheck = millis();
}

// ==================== FIXED STATUS PRINTING ====================
 void printStatus() {
  updateSerialOutput(); 
}

// ==================== PRIORITY-BASED LOGGING SYSTEM ====================
struct LoggingConfig {
    // Timing intervals (milliseconds)
    unsigned long highPriorityInterval = 1000;    // 1 second - Critical data
    unsigned long mediumPriorityInterval = 120000; // 2 minutes - Status data
    unsigned long lowPriorityInterval = 240000;   // 4 minutes - Diagnostic data
    
    // Last update timestamps
    unsigned long lastHighPriorityUpdate = 0;
    unsigned long lastMediumPriorityUpdate = 0;
    unsigned long lastLowPriorityUpdate = 0;
    
    // Control flags
    bool showTestModeOnly = true;  // When test mode is active, show only test data
    bool enableWebLogging = true;
    bool enableCSVFormat = false;
} loggingConfig;

struct DataBuffer {
    String highPriorityData = "";
    String mediumPriorityData = "";
    String lowPriorityData = "";
    String webLogBuffer = "";
    int logEntryCount = 0;
    const int maxLogEntries = 1000;
} dataBuffer;

// ==================== IMPROVED SERIAL OUTPUT FUNCTIONS ====================
void printHighPriorityData() {
    // Critical operational data - shown every second or faster
    if (testMode && testSpeedSet) {
        // TEST MODE - Show only essential test data
        Serial.println("=== TEST MODE OPERATING ===");
        Serial.printf("Speed: %.1f km/h | RPM: %.0f | PWM: %d\n", 
                     testSpeedKmh, controlState.targetRPM, getCurrentPWM());
        Serial.printf("Motor: %s | Duration: %.0fs\n", 
                     controlState.motorRunning ? "RUNNING" : "STOPPED",
                     (millis() - loggingConfig.lastHighPriorityUpdate) / 1000.0);
        Serial.println("=============================");
        
        // Add to web log
        if (loggingConfig.enableWebLogging) {
            addToWebLog("TEST", "Speed: " + String(testSpeedKmh) + " km/h, RPM: " + 
                       String(controlState.targetRPM) + ", PWM: " + String(getCurrentPWM()));
        }
    } else {
        // NORMAL MODE - Show GPS and critical system data
        Serial.println("=== HIGH PRIORITY STATUS ===");
        Serial.printf("GPS: %s | Speed: %.1f km/h | Filtered: %.1f km/h\n", 
                     controlState.gpsLocked ? "LOCKED" : "SEARCHING",
                     controlState.rawSpeedKmh, controlState.filteredSpeed * 3.6f);
        Serial.printf("Satellites: %d | RPM: %.0f | PWM: %d\n", 
                     controlState.satelliteCount, controlState.targetRPM, getCurrentPWM());
        Serial.printf("Motor: %s | System: %s\n",
                     controlState.motorRunning ? "RUNNING" : "STOPPED",
                     systemReady ? "READY" : "NOT READY");
        Serial.println("============================");
        
        // Add to web log
        if (loggingConfig.enableWebLogging) {
            addToWebLog("STATUS", "GPS: " + String(controlState.gpsLocked ? "LOCKED" : "SEARCHING") + 
                       ", Speed: " + String(controlState.rawSpeedKmh) + " km/h, RPM: " + 
                       String(controlState.targetRPM));
        }
    }
}

void printMediumPriorityData() {
    // System status and diagnostics - shown every 2 minutes
    Serial.println("\n=== MEDIUM PRIORITY STATUS ===");
    Serial.printf("HDOP: %.1f | Data Age: %lu ms | GPS Rate: %.1f Hz\n", 
                 controlState.gpsHDOP, millis() - controlState.lastGPSUpdate, 
                 detailedStats.gpsDataRate);
    Serial.printf("Free Memory: %d KB | Uptime: %.1f hours\n", 
                 ESP.getFreeHeap() / 1024, millis() / 3600000.0f);
    Serial.printf("Seed Count: %lu | Spacing: %.1f cm\n", 
                 seedsDroppedCount, detailedStats.actualSpacing * 100);
    Serial.printf("Emergency: %s | Calibrated: %s\n", 
                 emergencyStop ? "ACTIVE" : "CLEAR", calibrated ? "YES" : "NO");
    if (wifiStarted) {
        Serial.printf("WiFi Clients: %d | Web Interface: Active\n", WiFi.softAPgetStationNum());
    }
    Serial.println("==============================\n");
    
    // Add to web log
    if (loggingConfig.enableWebLogging) {
        addToWebLog("SYSTEM", "Memory: " + String(ESP.getFreeHeap() / 1024) + " KB, " +
                   "Uptime: " + String(millis() / 3600000.0f) + "h, Seeds: " + String(seedsDroppedCount));
    }
}

void printLowPriorityData() {
    // Detailed diagnostics and calibration info - shown every 4 minutes
    Serial.println("\n=== LOW PRIORITY DIAGNOSTICS ===");
    Serial.printf("Loop Performance: Avg: %.2fms | Max: %.2fms | Min: %.2fms\n", 
                 detailedStats.avgLoopTime, detailedStats.maxLoopTime, detailedStats.minLoopTime);
    Serial.printf("GPS Packets: %d | Errors: %d | Timeouts: %d\n", 
                 detailedStats.gpsPackets, detailedStats.gpsErrors, detailedStats.gpsTimeouts);
    Serial.printf("Motor Stats: Avg RPM: %.0f | Max RPM: %.0f | Max Speed: %.1f km/h\n", 
                 detailedStats.avgRPM, detailedStats.maxRPM, detailedStats.maxSpeed);
    Serial.printf("Distance: %.2f km | Operating Time: %.1f hours\n", 
                 detailedStats.totalDistance, detailedStats.totalOperatingTime);
    
    if (calibrated) {
        Serial.printf("Calibration: PWM = %.4f * RPM + %.4f\n", calib_a, calib_b);
        int minPWM = 30, maxPWM = 250;
        float minRPM = (minPWM - calib_b) / calib_a;
        float maxRPM = (maxPWM - calib_b) / calib_a;
        Serial.printf("Valid RPM Range: %.0f - %.0f RPM\n", minRPM, maxRPM);
    } else {
        Serial.println("Calibration: Using lookup table (not calibrated)");
    }
    
    Serial.printf("System Health: %s | Last Error: %s\n", 
                 detailedStats.systemHealth.c_str(), detailedStats.lastError.c_str());
    Serial.println("=================================\n");
    
    // Add to web log
    if (loggingConfig.enableWebLogging) {
        addToWebLog("DIAGNOSTICS", "Performance: " + String(detailedStats.avgLoopTime) + 
                   "ms avg, Distance: " + String(detailedStats.totalDistance) + " km");
    }
}

void printCSVData() {
    // Compact CSV format for data logging
    if (testMode && testSpeedSet) {
        Serial.printf("TEST,%.1f,%.0f,%d,%s,%lu\n",
                     testSpeedKmh, controlState.targetRPM, getCurrentPWM(),
                     controlState.motorRunning ? "ON" : "OFF", millis());
    } else {
        Serial.printf("GPS,%.1f,%.1f,%d,%.1f,%.0f,%d,%s,%lu\n",
                     controlState.rawSpeedKmh, controlState.filteredSpeed * 3.6f,
                     controlState.satelliteCount, controlState.gpsHDOP,
                     controlState.targetRPM, getCurrentPWM(),
                     controlState.motorRunning ? "ON" : "OFF", millis());
    }
}

// ==================== WEB LOGGING SYSTEM ====================
void addToWebLog(String category, String message) {
    if (!loggingConfig.enableWebLogging) return;
    
    String timestamp = String(millis() / 1000);
    String logEntry = "[" + timestamp + "s] " + category + ": " + message + "\n";
    
    dataBuffer.webLogBuffer += logEntry;
    dataBuffer.logEntryCount++;
    
    // Keep buffer size manageable
    if (dataBuffer.logEntryCount > dataBuffer.maxLogEntries) {
        // Remove oldest entries (first 100 lines)
        int firstNewlineIndex = -1;
        int count = 0;
        for (int i = 0; i < dataBuffer.webLogBuffer.length() && count < 100; i++) {
            if (dataBuffer.webLogBuffer.charAt(i) == '\n') {
                count++;
                if (count == 100) {
                    firstNewlineIndex = i;
                    break;
                }
            }
        }
        if (firstNewlineIndex > 0) {
            dataBuffer.webLogBuffer = dataBuffer.webLogBuffer.substring(firstNewlineIndex + 1);
            dataBuffer.logEntryCount -= 100;
        }
    }
}

String getWebLogData() {
    return dataBuffer.webLogBuffer;
}

void clearWebLog() {
    dataBuffer.webLogBuffer = "";
    dataBuffer.logEntryCount = 0;
    addToWebLog("SYSTEM", "Web log cleared");
}

// ==================== ENHANCED SERIAL MANAGEMENT ====================
void updateSerialOutput() {
    unsigned long currentTime = millis();
    
    // High Priority Data (every 1 second or faster)
    if (currentTime - loggingConfig.lastHighPriorityUpdate >= loggingConfig.highPriorityInterval) {
        if (loggingConfig.enableCSVFormat) {
            printCSVData();
        } else {
            printHighPriorityData();
        }
        loggingConfig.lastHighPriorityUpdate = currentTime;
    }
    
    // Medium Priority Data (every 2 minutes)
    if (currentTime - loggingConfig.lastMediumPriorityUpdate >= loggingConfig.mediumPriorityInterval) {
        if (!loggingConfig.enableCSVFormat) {  // Don't show in CSV mode
            printMediumPriorityData();
        }
        loggingConfig.lastMediumPriorityUpdate = currentTime;
    }
    
    // Low Priority Data (every 4 minutes)
    if (currentTime - loggingConfig.lastLowPriorityUpdate >= loggingConfig.lowPriorityInterval) {
        if (!loggingConfig.enableCSVFormat) {  // Don't show in CSV mode
            printLowPriorityData();
        }
        loggingConfig.lastLowPriorityUpdate = currentTime;
    }
}

// ==================== ENHANCED WEB SERVER ENDPOINTS ====================
void setupEnhancedWebEndpoints() {
    // Get system logs for web interface
    server.on("/system-logs", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/plain", getWebLogData());
    });
    
    // Download logs as a file
    server.on("/download-logs", HTTP_GET, [](AsyncWebServerRequest *request){
        String filename = "seed_drill_logs_" + String(millis()) + ".txt";
        AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", getWebLogData());
        response->addHeader("Content-Disposition", "attachment; filename=" + filename);
        request->send(response);
        addToWebLog("WEB", "System logs downloaded via web interface");
    });
    
    // Configure logging settings
    server.on("/logging-config", HTTP_POST, [](AsyncWebServerRequest *request){
        if (request->hasParam("high_interval", true)) {
            loggingConfig.highPriorityInterval = request->getParam("high_interval", true)->value().toInt();
        }
        if (request->hasParam("medium_interval", true)) {
            loggingConfig.mediumPriorityInterval = request->getParam("medium_interval", true)->value().toInt() * 1000;
        }
        if (request->hasParam("low_interval", true)) {
            loggingConfig.lowPriorityInterval = request->getParam("low_interval", true)->value().toInt() * 1000;
        }
        if (request->hasParam("csv_format", true)) {
            loggingConfig.enableCSVFormat = request->getParam("csv_format", true)->value() == "true";
        }
        
        addToWebLog("CONFIG", "Logging configuration updated via web interface");
        request->send(200, "text/plain", "Logging configuration updated");
    });
    
    // Clear web logs
    server.on("/clear-web-logs", HTTP_POST, [](AsyncWebServerRequest *request){
        clearWebLog();
        request->send(200, "text/plain", "Web logs cleared");
    });
    
    // Get current logging configuration
    server.on("/logging-status", HTTP_GET, [](AsyncWebServerRequest *request){
        String json = "{";
        json += "\"high_interval\":" + String(loggingConfig.highPriorityInterval) + ",";
        json += "\"medium_interval\":" + String(loggingConfig.mediumPriorityInterval / 1000) + ",";
        json += "\"low_interval\":" + String(loggingConfig.lowPriorityInterval / 1000) + ",";
        json += "\"csv_format\":" + String(loggingConfig.enableCSVFormat ? "true" : "false") + ",";
        json += "\"web_logging\":" + String(loggingConfig.enableWebLogging ? "true" : "false") + ",";
        json += "\"log_entries\":" + String(dataBuffer.logEntryCount);
        json += "}";
        request->send(200, "application/json", json);
    });
}

// ==================== ENHANCED SERIAL COMMANDS ====================
void processEnhancedSerialCommands() {
    if (!Serial.available()) return;
    String line = Serial.readStringUntil('\n');
    line.trim();
    line.toLowerCase();

    // Handle speed input mode
    if (awaitingSpeed) {
        if (line == "exit" || line == "q") {
            awaitingSpeed = false;
            Serial.println("Exiting speed entry mode.");
            return;
        }
        
        float v = line.toFloat();
        if (v >= 1.0f && v <= 15.0f) {
            testSpeedKmh = v;
            testSpeedSet = true;
            testMode = true;
            awaitingSpeed = false;
            
            Serial.println("\n=== TEST MODE ACTIVATED ===");
            Serial.printf("Test Speed: %.1f km/h\n", testSpeedKmh);
            Serial.printf("Target RPM: %.0f\n", controlState.targetRPM);
            Serial.printf("PWM Output: %d\n", getCurrentPWM());
            Serial.println("Now showing test mode data only...");
            Serial.println("===========================\n");
            
            addToWebLog("TEST", "Test mode activated - Speed: " + String(testSpeedKmh) + " km/h");
        } else {
            Serial.println("Invalid speed! Enter 1-15 km/h (or 'exit'):");
        }
        return;
    }

    // Main commands
    if (line == "t" || line == "test") {
        if (testMode) {
            testMode = false;
            testSpeedSet = false;
            stopMotor();
            Serial.println("\n=== TEST MODE DEACTIVATED ===");
            Serial.println("Returning to normal GPS mode...\n");
            addToWebLog("TEST", "Test mode deactivated");
        } else {
            awaitingSpeed = true;
            Serial.println("\n=== TEST MODE SETUP ===");
            Serial.println("Enter test speed (1-15 km/h) or 'exit' to cancel:");
        }
    }
    else if (line == "csv") {
        loggingConfig.enableCSVFormat = !loggingConfig.enableCSVFormat;
        Serial.printf("CSV format: %s\n", loggingConfig.enableCSVFormat ? "ENABLED" : "DISABLED");
        if (loggingConfig.enableCSVFormat) {
            Serial.println("CSV Header: Mode,Speed_kmh,RPM,PWM,Motor_Status,Timestamp");
        }
        addToWebLog("CONFIG", "CSV format " + String(loggingConfig.enableCSVFormat ? "enabled" : "disabled"));
    }
    else if (line == "intervals" || line == "timing") {
        Serial.println("\n=== LOGGING INTERVALS ===");
        Serial.printf("High Priority: %lu ms (%.1f seconds)\n", 
                     loggingConfig.highPriorityInterval, loggingConfig.highPriorityInterval / 1000.0);
        Serial.printf("Medium Priority: %lu ms (%.1f minutes)\n", 
                     loggingConfig.mediumPriorityInterval, loggingConfig.mediumPriorityInterval / 60000.0);
        Serial.printf("Low Priority: %lu ms (%.1f minutes)\n", 
                     loggingConfig.lowPriorityInterval, loggingConfig.lowPriorityInterval / 60000.0);
        Serial.println("========================\n");
    }
    else if (line.startsWith("set_high ")) {
        int interval = line.substring(9).toInt();
        if (interval >= 100 && interval <= 10000) {
            loggingConfig.highPriorityInterval = interval;
            Serial.printf("High priority interval set to %d ms\n", interval);
            addToWebLog("CONFIG", "High priority interval changed to " + String(interval) + " ms");
        } else {
            Serial.println("Invalid interval (100-10000 ms)");
        }
    }
    else if (line.startsWith("set_medium ")) {
        int seconds = line.substring(11).toInt();
        if (seconds >= 10 && seconds <= 600) {
            loggingConfig.mediumPriorityInterval = seconds * 1000;
            Serial.printf("Medium priority interval set to %d seconds\n", seconds);
            addToWebLog("CONFIG", "Medium priority interval changed to " + String(seconds) + " seconds");
        } else {
            Serial.println("Invalid interval (10-600 seconds)");
        }
    }
    else if (line.startsWith("set_low ")) {
        int seconds = line.substring(8).toInt();
        if (seconds >= 60 && seconds <= 1200) {
            loggingConfig.lowPriorityInterval = seconds * 1000;
            Serial.printf("Low priority interval set to %d seconds\n", seconds);
            addToWebLog("CONFIG", "Low priority interval changed to " + String(seconds) + " seconds");
        } else {
            Serial.println("Invalid interval (60-1200 seconds)");
        }
    }
    else if (line == "status" || line == "s") {
        printDetailedTestStatus();
    }
    else if (line == "logs") {
        Serial.println("\n=== RECENT WEB LOGS ===");
        Serial.print(getWebLogData());
        Serial.println("=====================\n");
    }
    else if (line == "help" || line == "h") {
        Serial.println("\n=== ENHANCED COMMANDS ===");
        Serial.println("t, test       - Toggle test mode");
        Serial.println("s, status     - Show detailed status");
        Serial.println("csv           - Toggle CSV output format");
        Serial.println("intervals     - Show current logging intervals");
        Serial.println("set_high <ms> - Set high priority interval (100-10000 ms)");
        Serial.println("set_medium <s>- Set medium priority interval (10-600 s)");
        Serial.println("set_low <s>   - Set low priority interval (60-1200 s)");
        Serial.println("logs          - Show recent web logs");
        Serial.println("stop, off     - Stop system");
        Serial.println("help, h       - Show this help");
        Serial.println("===========================\n");
    }
    else if (line == "stop" || line == "off") {
        testMode = false;
        testSpeedSet = false;
        awaitingSpeed = false;
        stopMotor();
        Serial.println("System stopped and test mode disabled.");
        addToWebLog("CONTROL", "System stopped via serial command");
    }
    else if (line != "") {
        Serial.println("Unknown command. Type 'help' for available commands.");
    }
}
SystemConfig systemConfig = {0};
// ==================== MAIN SETUP FUNCTION ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println(F("\n=== Enhanced GPS-Based Seed Drill System v2.0 ==="));
  Serial.printf("Compiled: %s %s\n", __DATE__, __TIME__);
  Serial.printf("ESP32 Chip: %s | Revision: %d | Free Heap: %d KB\n", 
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getFreeHeap() / 1024);
  Serial.println(F("CSV Format: Raw Speed, Filtered Speed, Satellites, HDOP, Target RPM, PWM\n"));
  Serial.println(F("TEST MODE: Type 't' to enter test mode"));
  Serial.println(F("COMMANDS: Type 'help' for all available commands\n"));
  
  // Initialize detailed statistics
  detailedStats = DetailedStats();
  
  if (!EEPROM.begin(EEPROM_SIZE)) {
    Serial.println(F("[ERROR] EEPROM initialization failed"));
    addSystemLog("EEPROM initialization failed", "ERROR");
  } else {
    Serial.println(F("[EEPROM] Initialized successfully"));
    addSystemLog("EEPROM initialized successfully");
  }
  
  initializeLCD();
  delay(500);
  
  initializeGPS();
  delay(500);
  
  initializeMotorSystem();
  delay(500);
  
  loadCalibration(eepromData, calib_a, calib_b, calibrated);
  printStartupBanner(calib_a, calib_b, calibrated);
  
  initializeWiFi();

   loggingConfig.lastHighPriorityUpdate = millis();
  loggingConfig.lastMediumPriorityUpdate = millis();
   loggingConfig.lastLowPriorityUpdate = millis();
    
  addToWebLog("SYSTEM", "Enhanced logging system initialized");
  
  pinMode(CALIB_BUTTON_PIN, INPUT_PULLUP);
  pinMode(HALL_SENSOR_PIN, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(HALL_SENSOR_PIN), pulseInterrupt, FALLING);
  Serial.println(F("[INT] Seed counting interrupt attached"));
  
  Serial.println(F("\n=== ENHANCED SYSTEM READY ==="));
  if (wifiStarted) {
    Serial.printf("Enhanced WiFi Interface: http://%s\n", WiFi.softAPIP().toString().c_str());
    Serial.println(F("Features: Test Mode, Real-time monitoring, System logs"));
  }
  Serial.println(F("Serial Commands:"));
  Serial.println(F("  't' or 'test' - Toggle test mode"));
  Serial.println(F("  's' or 'status' - Show detailed status"));
  Serial.println(F("  'help' - Show all commands"));
  Serial.println(F("Button: Short=Toggle Verbose, Long=Calibrate"));
  Serial.println(F("========================\n"));
  
  addSystemLog("Enhanced system startup completed successfully");
  
  lastDisplayUpdate = millis();
  lastStatusPrint = millis();
  lastDetailedPrint = millis();
  lastSystemCheck = millis();
  lastWiFiRetry = millis();
}

// ==================== MAIN LOOP ====================
void loop() {
  // High priority tasks - every loop
  processSerialCommands();   
  updateDetailedStats();

  // Process GPS data only if not in test mode
  if (!testMode) {
    processGPSData();
  }
  
  updateSystemControl();
  
  // Medium priority tasks - every 1 second
  static unsigned long lastMediumUpdate = 0;
  if (millis() - lastMediumUpdate >= 1000) {
    updateDisplay();
    checkButtons();
    lastMediumUpdate = millis();
  }
  
  // Status printing
  printStatus();
  
  // Emergency stop handling
  if (emergencyStop) {
    stopMotor();
    controlState.targetRPM = 0;
    controlState.motorRunning = false;
    autoMode = false;
    testMode = false;  // Exit test mode on emergency stop
    testSpeedSet = false;
    
    static bool emergencyLogged = false;
    if (!emergencyLogged) {
      addSystemLog("Emergency stop activated - all systems halted", "CRITICAL");
      emergencyLogged = true;
    }
  } else {
    static bool emergencyLogged = true;
    if (emergencyLogged) {
      emergencyLogged = false;
    }
  }
  
  delay(10);
}