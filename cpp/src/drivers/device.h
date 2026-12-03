// The interface every peripheral driver implements.
//
// Rules for drivers (they keep the RTOS layer simple):
//   * begin() and poll() never block for long. Slow sequences (resets,
//     conversions) are split into steps and continued on the next poll().
//   * poll() is called repeatedly by exactly one task (the owner of its bus).
//   * Drivers never talk to other drivers, tasks, the logger or the RTOS.
//     They take `now_ms` and produce samples; that's it.
//
// Adding a new peripheral: see docs/ADDING_A_PERIPHERAL.md.
#pragma once

#include <cstdint>

#include "core/health.h"
#include "core/log_line.h"
#include "core/params.h"

namespace ap {

class Device {
public:
    explicit Device(const char* name) : name_(name) {}
    virtual ~Device() = default;

    const char* name() const { return name_; }
    const Health& health() const { return health_; }

    // (Re)start the device. Must be safe to call again at any time.
    virtual void begin(uint32_t now_ms) = 0;
    // Do one bounded unit of work.
    virtual void poll(uint32_t now_ms) = 0;
    // Expose settings. Called once at startup.
    virtual void register_params(ParamRegistry&) {}

    // Logging hooks used by the generic bench firmware and the logger.
    virtual const char* log_stream() const { return nullptr; }
    virtual const char* log_fields() const { return nullptr; }
    // Fills `line` and returns true if a sample arrived since the last call.
    virtual bool take_log_line(LogLine&) { return false; }

    // How long without a sample before health turns Stale.
    virtual uint32_t stale_after_ms() const { return 500; }

    // Called by the owner once per cycle (after poll()).
    void update_health(uint32_t now_ms) { health_.update(now_ms, stale_after_ms()); }

    // Any task may ask for a restart; the owning task performs it on its next
    // cycle (so begin() always runs on the task that owns the bus).
    void request_restart() { restart_requested_ = true; }
    bool take_restart_request() {
        const bool requested = restart_requested_;
        restart_requested_ = false;
        return requested;
    }

    // Convenience for owners: restart if asked, poll, refresh health.
    void service(uint32_t now_ms) {
        if (take_restart_request()) begin(now_ms);
        poll(now_ms);
        update_health(now_ms);
    }

protected:
    Health health_;

private:
    const char* name_;
    volatile bool restart_requested_ = false;
};

// A device that produces one kind of sample.
template <typename SampleT>
class Sensor : public Device {
public:
    using Device::Device;

    const SampleT& latest() const { return latest_; }

    // True once per new sample.
    bool take(SampleT& out) {
        if (!fresh_) return false;
        out = latest_;
        fresh_ = false;
        return true;
    }

    const char* log_stream() const override { return SampleT::kStream; }
    const char* log_fields() const override { return SampleT::kFields; }
    bool take_log_line(LogLine& line) override {
        if (!log_pending_) return false;
        log_sample_.log(line);
        log_pending_ = false;
        return true;
    }

protected:
    // Drivers call this when a valid sample is ready.
    void publish(const SampleT& s) {
        latest_ = s;
        log_sample_ = s;
        fresh_ = true;
        log_pending_ = true;
        health_.sample_ok(s.t_ms);
    }

    // A reading that should appear in the log but must not be used
    // (e.g. a rangefinder reporting "no target"). Health is not changed.
    void publish_invalid(const SampleT& s) {
        log_sample_ = s;
        log_pending_ = true;
    }

private:
    SampleT latest_{};
    SampleT log_sample_{};
    bool fresh_ = false;
    bool log_pending_ = false;
};

}  // namespace ap
