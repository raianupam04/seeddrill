// MemoryOptimizer.h - Memory management and optimization for ESP32
#ifndef MEMORYOPTIMIZER_H
#define MEMORYOPTIMIZER_H

#include <Arduino.h>

// Memory pool configuration
#define SMALL_BLOCK_SIZE 32
#define MEDIUM_BLOCK_SIZE 128
#define LARGE_BLOCK_SIZE 512

#define SMALL_POOL_COUNT 20
#define MEDIUM_POOL_COUNT 10
#define LARGE_POOL_COUNT 5

class MemoryOptimizer {
private:
    struct MemoryPool {
        uint8_t smallPool[SMALL_POOL_COUNT][SMALL_BLOCK_SIZE];
        uint8_t mediumPool[MEDIUM_POOL_COUNT][MEDIUM_BLOCK_SIZE];
        uint8_t largePool[LARGE_POOL_COUNT][LARGE_BLOCK_SIZE];
        
        uint32_t smallUsed;  // Bitfield for used blocks
        uint32_t mediumUsed; // Bitfield for used blocks
        uint32_t largeUsed;  // Bitfield for used blocks
        
        uint16_t allocations;
        uint16_t deallocations;
        uint16_t failures;
    };
    
    MemoryPool pool;
    bool initialized;
    
public:
    MemoryOptimizer();
    
    void initialize();
    void* allocate(size_t size);
    void deallocate(void* ptr);
    
    // Statistics
    void printStats();
    uint16_t getFreeBlocks(uint8_t poolType);
    float getFragmentation();
    
    // Cleanup and defragmentation
    void cleanup();
    bool isMemoryHealthy();
};

// Optimized string class for embedded systems
class EmbeddedString {
private:
    char* data;
    uint16_t capacity;
    uint16_t length;
    bool fromPool;
    
    void ensureCapacity(uint16_t newCapacity);
    
public:
    EmbeddedString(uint16_t initialCapacity = 64);
    EmbeddedString(const char* str);
    EmbeddedString(const EmbeddedString& other);
    ~EmbeddedString();
    
    EmbeddedString& operator=(const EmbeddedString& other);
    EmbeddedString& operator+=(const char* str);
    EmbeddedString& operator+=(const EmbeddedString& other);
    
    const char* c_str() const { return data ? data : ""; }
    uint16_t size() const { return length; }
    uint16_t getCapacity() const { return capacity; }
    bool empty() const { return length == 0; }
    
    void clear();
    void reserve(uint16_t newCapacity);
    void append(const char* str);
    void append(char c);
    void appendFormatted(const char* format, ...);
};

// Stack-based circular buffer for logs
template<typename T, size_t SIZE>
class CircularBuffer {
private:
    T buffer[SIZE];
    size_t head;
    size_t tail;
    size_t count;
    
public:
    CircularBuffer() : head(0), tail(0), count(0) {}
    
    bool push(const T& item) {
        if (count < SIZE) {
            buffer[head] = item;
            head = (head + 1) % SIZE;
            count++;
            return true;
        } else {
            // Overwrite oldest item
            buffer[head] = item;
            head = (head + 1) % SIZE;
            tail = (tail + 1) % SIZE;
            return false; // Indicates overflow
        }
    }
    
    bool pop(T& item) {
        if (count > 0) {
            item = buffer[tail];
            tail = (tail + 1) % SIZE;
            count--;
            return true;
        }
        return false;
    }
    
    bool peek(T& item) const {
        if (count > 0) {
            item = buffer[tail];
            return true;
        }
        return false;
    }
    
    size_t size() const { return count; }
    size_t capacity() const { return SIZE; }
    bool empty() const { return count == 0; }
    bool full() const { return count == SIZE; }
    
    void clear() { head = tail = count = 0; }
    
    // Iterator support for debugging
    const T& operator[](size_t index) const {
        return buffer[(tail + index) % SIZE];
    }
};

// Memory monitoring and debugging
class MemoryMonitor {
private:
    struct HeapStats {
        uint32_t totalAllocations;
        uint32_t totalFree;
        uint32_t peakUsage;
        uint32_t currentFree;
        uint32_t minFree;
        uint32_t fragmentationLevel;
    };
    
    HeapStats stats;
    unsigned long lastUpdate;
    
public:
    MemoryMonitor() : lastUpdate(0) {
        memset(&stats, 0, sizeof(stats));
    }
    
    void update();
    void printDetailedStats();
    bool checkHealth();
    uint8_t getHealthScore(); // 0-100
    
    uint32_t getFreeHeap() const { return stats.currentFree; }
    uint32_t getMinFreeHeap() const { return stats.minFree; }
    uint8_t getFragmentation() const { return stats.fragmentationLevel; }
};

// Global instances
extern MemoryOptimizer memoryPool;
extern MemoryMonitor memMonitor;

// Macros for easy memory management
#define SAFE_ALLOC(size) memoryPool.allocate(size)
#define SAFE_FREE(ptr) do { if(ptr) { memoryPool.deallocate(ptr); ptr = nullptr; } } while(0)

// Implementation details

MemoryOptimizer::MemoryOptimizer() : initialized(false) {
    memset(&pool, 0, sizeof(pool));
}

void MemoryOptimizer::initialize() {
    if (initialized) return;
    
    // Initialize bitmasks
    pool.smallUsed = 0;
    pool.mediumUsed = 0;
    pool.largeUsed = 0;
    
    pool.allocations = 0;
    pool.deallocations = 0;
    pool.failures = 0;
    
    initialized = true;
    Serial.println(F("[MEM] Memory pool initialized"));
    printStats();
}

void* MemoryOptimizer::allocate(size_t size) {
    if (!initialized) initialize();
    
    void* ptr = nullptr;
    
    if (size <= SMALL_BLOCK_SIZE && pool.smallUsed != 0xFFFFFFFF) {
        // Find free small block
        for (int i = 0; i < SMALL_POOL_COUNT && i < 32; i++) {
            if (!(pool.smallUsed & (1UL << i))) {
                pool.smallUsed |= (1UL << i);
                ptr = pool.smallPool[i];
                break;
            }
        }
    } else if (size <= MEDIUM_BLOCK_SIZE && pool.mediumUsed != 0x3FF) {
        // Find free medium block
        for (int i = 0; i < MEDIUM_POOL_COUNT; i++) {
            if (!(pool.mediumUsed & (1UL << i))) {
                pool.mediumUsed |= (1UL << i);
                ptr = pool.mediumPool[i];
                break;
            }
        }
    } else if (size <= LARGE_BLOCK_SIZE && pool.largeUsed != 0x1F) {
        // Find free large block
        for (int i = 0; i < LARGE_POOL_COUNT; i++) {
            if (!(pool.largeUsed & (1UL << i))) {
                pool.largeUsed |= (1UL << i);
                ptr = pool.largePool[i];
                break;
            }
        }
    }
    
    if (ptr) {
        pool.allocations++;
        memset(ptr, 0, size); // Clear allocated memory
    } else {
        pool.failures++;
        // Fallback to regular malloc
        ptr = malloc(size);
        if (ptr) {
            memset(ptr, 0, size);
        }
    }
    
    return ptr;
}

void MemoryOptimizer::deallocate(void* ptr) {
    if (!ptr) return;
    
    bool foundInPool = false;
    
    // Check small pool
    for (int i = 0; i < SMALL_POOL_COUNT && i < 32; i++) {
        if (ptr == pool.smallPool[i]) {
            pool.smallUsed &= ~(1UL << i);
            foundInPool = true;
            break;
        }
    }
    
    if (!foundInPool) {
        // Check medium pool
        for (int i = 0; i < MEDIUM_POOL_COUNT; i++) {
            if (ptr == pool.mediumPool[i]) {
                pool.mediumUsed &= ~(1UL << i);
                foundInPool = true;
                break;
            }
        }
    }
    
    if (!foundInPool) {
        // Check large pool
        for (int i = 0; i < LARGE_POOL_COUNT; i++) {
            if (ptr == pool.largePool[i]) {
                pool.largeUsed &= ~(1UL << i);
                foundInPool = true;
                break;
            }
        }
    }
    
    if (foundInPool) {
        pool.deallocations++;
    } else {
        // Was allocated with regular malloc
        free(ptr);
    }
}

void MemoryOptimizer::printStats() {
    Serial.println(F("\n=== MEMORY POOL STATISTICS ==="));
    Serial.printf("Small blocks (32B): %d/%d free\n", 
                 getFreeBlocks(0), SMALL_POOL_COUNT);
    Serial.printf("Medium blocks (128B): %d/%d free\n", 
                 getFreeBlocks(1), MEDIUM_POOL_COUNT);
    Serial.printf("Large blocks (512B): %d/%d free\n", 
                 getFreeBlocks(2), LARGE_POOL_COUNT);
    Serial.printf("Allocations: %d, Deallocations: %d, Failures: %d\n",
                 pool.allocations, pool.deallocations, pool.failures);
    Serial.printf("Success rate: %.1f%%\n",
                 pool.allocations > 0 ? (100.0f * (pool.allocations - pool.failures) / pool.allocations) : 100.0f);
    Serial.println(F("=============================="));
}

uint16_t MemoryOptimizer::getFreeBlocks(uint8_t poolType) {
    switch (poolType) {
        case 0: // Small
            return SMALL_POOL_COUNT - __builtin_popcount(pool.smallUsed);
        case 1: // Medium
            return MEDIUM_POOL_COUNT - __builtin_popcount(pool.mediumUsed);
        case 2: // Large
            return LARGE_POOL_COUNT - __builtin_popcount(pool.largeUsed);
        default:
            return 0;
    }
}

// EmbeddedString implementation
EmbeddedString::EmbeddedString(uint16_t initialCapacity) 
    : data(nullptr), capacity(0), length(0), fromPool(false) {
    
    if (initialCapacity > 0) {
        reserve(initialCapacity);
    }
}

EmbeddedString::EmbeddedString(const char* str) 
    : data(nullptr), capacity(0), length(0), fromPool(false) {
    
    if (str) {
        uint16_t len = strlen(str);
        reserve(len + 1);
        if (data) {
            strcpy(data, str);
            length = len;
        }
    }
}

EmbeddedString::~EmbeddedString() {
    if (fromPool) {
        memoryPool.deallocate(data);
    } else if (data) {
        free(data);
    }
}

void EmbeddedString::reserve(uint16_t newCapacity) {
    if (newCapacity <= capacity) return;
    
    char* newData = nullptr;
    bool newFromPool = false;
    
    // Try pool allocation first
    if (newCapacity <= MEDIUM_BLOCK_SIZE) {
        newData = (char*)memoryPool.allocate(newCapacity);
        newFromPool = (newData != nullptr);
    }
    
    // Fallback to malloc
    if (!newData) {
        newData = (char*)malloc(newCapacity);
    }
    
    if (newData) {
        // Copy existing data
        if (data && length > 0) {
            memcpy(newData, data, length + 1);
        } else if (newData) {
            newData[0] = '\0';
        }
        
        // Free old data
        if (fromPool) {
            memoryPool.deallocate(data);
        } else if (data) {
            free(data);
        }
        
        data = newData;
        capacity = newFromPool ? MEDIUM_BLOCK_SIZE : newCapacity;
        fromPool = newFromPool;
    }
}

void EmbeddedString::append(const char* str) {
    if (!str) return;
    
    uint16_t addLen = strlen(str);
    ensureCapacity(length + addLen + 1);
    
    if (data) {
        strcat(data, str);
        length += addLen;
    }
}

void EmbeddedString::appendFormatted(const char* format, ...) {
    va_list args;
    va_start(args, format);
    
    // Calculate required size
    va_list argsCopy;
    va_copy(argsCopy, args);
    int needed = vsnprintf(nullptr, 0, format, argsCopy);
    va_end(argsCopy);
    
    if (needed > 0) {
        ensureCapacity(length + needed + 1);
        
        if (data) {
            vsnprintf(data + length, capacity - length, format, args);
            length += needed;
        }
    }
    
    va_end(args);
}

void EmbeddedString::ensureCapacity(uint16_t newCapacity) {
    if (newCapacity > capacity) {
        reserve(newCapacity + 32); // Add some extra capacity
    }
}

// Memory monitor implementation
void MemoryMonitor::update() {
    unsigned long now = millis();
    if (now - lastUpdate < 1000) return; // Update max once per second
    
    lastUpdate = now;
    
    uint32_t currentFree = ESP.getFreeHeap();
    uint32_t minFree = ESP.getMinFreeHeap();
    uint32_t largestBlock = ESP.getLargestFreeBlock();
    
    stats.currentFree = currentFree;
    stats.minFree = minFree;
    
    // Calculate fragmentation (simplified)
    if (currentFree > 0) {
        stats.fragmentationLevel = 100 - (largestBlock * 100 / currentFree);
    } else {
        stats.fragmentationLevel = 100;
    }
}

void MemoryMonitor::printDetailedStats() {
    update();
    
    Serial.println(F("\n=== DETAILED MEMORY STATISTICS ==="));
    Serial.printf("ESP32 Free Heap: %u bytes\n", stats.currentFree);
    Serial.printf("Minimum Free Heap: %u bytes\n", stats.minFree);
    Serial.printf("Largest Free Block: %u bytes\n", ESP.getLargestFreeBlock());
    Serial.printf("Total Heap Size: %u bytes\n", ESP.getHeapSize());
    Serial.printf("Fragmentation Level: %u%%\n", stats.fragmentationLevel);
    
    // Pool statistics
    memoryPool.printStats();
    
    Serial.printf("Memory Health Score: %u/100\n", getHealthScore());
    Serial.println(F("=================================="));
}

uint8_t MemoryMonitor::getHealthScore() {
    update();
    
    uint8_t score = 100;
    
    // Penalize low free memory
    if (stats.currentFree < 20000) score -= 40;
    else if (stats.currentFree < 40000) score -= 20;
    else if (stats.currentFree < 60000) score -= 10;
    
    // Penalize fragmentation
    if (stats.fragmentationLevel > 80) score -= 30;
    else if (stats.fragmentationLevel > 60) score -= 20;
    else if (stats.fragmentationLevel > 40) score -= 10;
    
    return score;
}

bool MemoryMonitor::checkHealth() {
    return getHealthScore() >= 70;
}

#endif // MEMORYOPTIMIZER_H