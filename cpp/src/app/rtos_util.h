// Small typed wrappers around FreeRTOS primitives, all statically allocated.
#pragma once

#ifdef ARDUINO

#include "arduino_freertos.h"
#include "message_buffer.h"
#include "queue.h"
#include "semphr.h"

#include "services/log_output.h"

namespace ap::rtos {

// Holds the latest value of T. Writers overwrite, readers copy.
// This is how tasks share data: nobody holds a pointer into another task's objects.
template <typename T>
class Mailbox {
public:
    void init() { handle_ = xQueueCreateStatic(1, sizeof(T), storage_, &control_); }
    void publish(const T& value) { xQueueOverwrite(handle_, &value); }
    bool peek(T& out) const { return xQueuePeek(handle_, &out, 0) == pdTRUE; }

private:
    QueueHandle_t handle_ = nullptr;
    StaticQueue_t control_{};
    alignas(8) uint8_t storage_[sizeof(T)] = {};
};

// Fixed-size FIFO of T (e.g. arm/disarm requests).
template <typename T, size_t N>
class Fifo {
public:
    void init() { handle_ = xQueueCreateStatic(N, sizeof(T), storage_, &control_); }
    bool push(const T& value) { return xQueueSend(handle_, &value, 0) == pdTRUE; }
    bool pop(T& out) { return xQueueReceive(handle_, &out, 0) == pdTRUE; }

private:
    QueueHandle_t handle_ = nullptr;
    StaticQueue_t control_{};
    alignas(8) uint8_t storage_[N * sizeof(T)] = {};
};

// Byte stream of whole log lines from many tasks to one consumer task.
template <size_t Bytes>
class LineBuffer {
public:
    void init() {
        buffer_ = xMessageBufferCreateStatic(Bytes, storage_, &control_);
        lock_ = xSemaphoreCreateMutexStatic(&lock_control_);
    }
    // Never blocks the caller for more than a tick; drops (and counts) when full.
    void push(const char* text, size_t len) {
        if (xSemaphoreTake(lock_, 1) != pdTRUE) {
            ++dropped_;
            return;
        }
        if (xMessageBufferSend(buffer_, text, len, 0) != len) ++dropped_;
        xSemaphoreGive(lock_);
    }
    size_t pop(char* out, size_t size, TickType_t wait) { return xMessageBufferReceive(buffer_, out, size, wait); }
    uint32_t dropped() const { return dropped_; }

private:
    MessageBufferHandle_t buffer_ = nullptr;
    StaticMessageBuffer_t control_{};
    uint8_t storage_[Bytes + 1] = {};
    SemaphoreHandle_t lock_ = nullptr;
    StaticSemaphore_t lock_control_{};
    volatile uint32_t dropped_ = 0;
};

}  // namespace ap::rtos

#endif  // ARDUINO
