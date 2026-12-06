// Runtime-tunable parameters.
//
// Every module keeps its settings in a plain Config struct (with defaults right
// in the struct). At startup each module registers the fields it wants to expose:
//
//     params.add_float("baro.osr", &config.osr, 256, 4096, "oversampling");
//
// After that the same value can be read/changed from the USB console
// (get/set/params), from a ground station over MAVLink (PARAM_SET), and loaded
// from / saved to PARAMS.TXT on the SD card. Names are at most 16 characters so
// they fit in a MAVLink param_id.
#pragma once

#include <cstddef>
#include <cstdint>

namespace ap {

enum class ParamType : uint8_t { Float, Int };

// Flags describe when a change takes effect.
enum ParamFlags : uint8_t {
    kParamLive = 0,          // read every cycle, takes effect immediately
    kParamRestartDevice = 1, // takes effect on "restart <device>" / reboot
    kParamReboot = 2,        // takes effect after reboot only
};

struct Param {
    static constexpr size_t kMaxName = 16;
    const char* name;
    ParamType type;
    void* value;
    float min;
    float max;
    uint8_t flags;
    const char* help;

    float get() const;
};

enum class SetResult : uint8_t { Ok, UnknownName, OutOfRange, BadValue };
const char* to_string(SetResult r);

class ParamRegistry {
public:
    static constexpr size_t kCapacity = 192;

    bool add_float(const char* name, float* value, float min, float max, const char* help,
                   uint8_t flags = kParamLive);
    bool add_int(const char* name, int32_t* value, int32_t min, int32_t max, const char* help,
                 uint8_t flags = kParamLive);

    const Param* find(const char* name) const;
    int index_of(const char* name) const;
    size_t count() const { return count_; }
    const Param& at(size_t i) const { return params_[i]; }

    SetResult set(const char* name, float value);
    SetResult set_from_text(const char* name, const char* text);

    // "name=value" lines, as stored in PARAMS.TXT. Lines starting with '#' are comments.
    SetResult apply_line(const char* line);
    // Writes "name=value\n" into out. Returns characters written.
    size_t format_line(const Param& p, char* out, size_t size) const;

    // Incremented on every successful set(); modules can poll it to re-read config.
    uint32_t generation() const { return generation_; }
    // Number of registrations rejected (duplicate/too long/full). Should be 0.
    uint32_t rejected() const { return rejected_; }

private:
    bool add(const Param& p);

    Param params_[kCapacity] = {};
    size_t count_ = 0;
    uint32_t generation_ = 0;
    uint32_t rejected_ = 0;
};

}  // namespace ap
