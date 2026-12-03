// Text command interface on the USB serial port (same commands in every
// firmware, plus extras a firmware adds with add_command()).
//
// Replies are '#' lines so they can sit in the same stream as data:
//   #ok,...   #error,...   #param,name,value,min,max,flags,help
// Every command line received is echoed as "#cmd,<t_ms>,<line>" so a captured
// log is a complete record of what was changed and when.
//
// Built-in commands:
//   help                    list commands
//   hello                   firmware identity (#hello,...)
//   schema                  re-print the #schema lines
//   status                  health line for every device
//   params [prefix]         list parameters
//   get <name>              one parameter
//   set <name> <value>      change a parameter (logged as #param_set)
//   restart <device|all>    re-run a device's begin()
//   log on|off              stream data lines on USB (default on)
#pragma once

#include <cstddef>
#include <cstdint>

#include "core/params.h"
#include "drivers/device.h"
#include "services/log_output.h"

namespace ap {

struct FirmwareInfo {
    const char* name;     // e.g. "bench_baro" or "flight"
    const char* language; // "cpp" or "rust"
    const char* version;  // git describe / build id
};

class Console {
public:
    using Handler = void (*)(void* context, int argc, char** argv, uint32_t now_ms, LogOutput& out);
    // Prints the schema lines (devices are printed by the console itself).
    using SchemaPrinter = void (*)(void* context, LogOutput& out);

    Console(const FirmwareInfo& info, ParamRegistry& params, Device* const* devices, size_t device_count)
        : info_(info), params_(params), devices_(devices), device_count_(device_count) {}

    bool add_command(const char* name, const char* usage, Handler handler, void* context);
    void set_schema_printer(SchemaPrinter printer, void* context) {
        schema_printer_ = printer;
        schema_context_ = context;
    }

    // Feed raw bytes; complete lines are executed.
    void feed(char c, uint32_t now_ms, LogOutput& out);
    // Execute one command line (modified in place).
    void execute(char* line, uint32_t now_ms, LogOutput& out);

    bool data_logging_enabled() const { return data_logging_; }
    void print_hello(LogOutput& out) const;
    void print_schema(LogOutput& out);
    void print_param(const Param& p, LogOutput& out) const;

private:
    struct Command {
        const char* name;
        const char* usage;
        Handler handler;
        void* context;
    };
    static constexpr size_t kMaxCommands = 16;
    static constexpr size_t kMaxLine = 96;

    void builtin_set(int argc, char** argv, uint32_t now_ms, LogOutput& out);
    void builtin_restart(int argc, char** argv, LogOutput& out);

    const FirmwareInfo info_;
    ParamRegistry& params_;
    Device* const* devices_;
    size_t device_count_;
    Command commands_[kMaxCommands] = {};
    size_t command_count_ = 0;
    SchemaPrinter schema_printer_ = nullptr;
    void* schema_context_ = nullptr;
    char line_[kMaxLine + 1] = {};
    size_t line_len_ = 0;
    bool data_logging_ = true;
};

}  // namespace ap
