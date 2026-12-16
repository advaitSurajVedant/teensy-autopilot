#include "services/console.h"

#include <cstdio>
#include <cstring>

namespace ap {

namespace {
int split(char* line, char** argv, int max_args) {
    int argc = 0;
    char* p = line;
    while (*p && argc < max_args) {
        while (*p == ' ' || *p == '\t') *p++ = '\0';
        if (!*p) break;
        argv[argc++] = p;
        while (*p && *p != ' ' && *p != '\t') ++p;
    }
    return argc;
}

void reply(LogOutput& out, const char* kind, const char* text) {
    LogLine line;
    line.raw("#").raw(kind).raw(",").raw(text);
    out.write(line);
}
}  // namespace

bool Console::add_command(const char* name, const char* usage, Handler handler, void* context) {
    if (command_count_ >= kMaxCommands) return false;
    commands_[command_count_++] = {name, usage, handler, context};
    return true;
}

void Console::print_hello(LogOutput& out) const {
    LogLine line;
    line.raw("#hello,").raw(info_.name).raw(",").raw(info_.language).raw(",").raw(info_.version);
    out.write(line);
}

void Console::print_schema(LogOutput& out) {
    for (size_t i = 0; i < device_count_; ++i) {
        if (devices_[i]->log_stream() != nullptr) {
            LogLine line;
            line.raw("#schema,").raw(devices_[i]->log_stream()).raw(",t_ms,").raw(devices_[i]->log_fields());
            out.write(line);
        }
    }
    LogLine health;
    health.raw("#schema,health,t_ms,device,state,ok,errors,rate_hz");
    out.write(health);
    if (schema_printer_ != nullptr) schema_printer_(schema_context_, out);
}

void Console::print_param(const Param& p, LogOutput& out) const {
    LogLine line;
    line.raw("#param,").raw(p.name);
    if (p.type == ParamType::Float) {
        line.fmt(",%g", static_cast<double>(p.get()));
    } else {
        line.fmt(",%ld", static_cast<long>(*static_cast<const int32_t*>(p.value)));
    }
    line.fmt(",%g,%g,%u", static_cast<double>(p.min), static_cast<double>(p.max), p.flags).s(p.help);
    out.write(line);
}

void Console::feed(char c, uint32_t now_ms, LogOutput& out) {
    if (c == '\r' || c == '\n') {
        if (line_len_ > 0) {
            line_[line_len_] = '\0';
            execute(line_, now_ms, out);
        }
        line_len_ = 0;
        return;
    }
    if (line_len_ < kMaxLine) line_[line_len_++] = c;
}

void Console::builtin_set(int argc, char** argv, uint32_t now_ms, LogOutput& out) {
    if (argc != 3) return reply(out, "error", "usage: set <name> <value>");
    const SetResult r = params_.set_from_text(argv[1], argv[2]);
    if (r != SetResult::Ok) {
        LogLine line;
        line.raw("#error,set ").raw(argv[1]).raw(": ").raw(to_string(r));
        return out.write(line);
    }
    const Param* p = params_.find(argv[1]);
    // The change is recorded in the data log itself, timestamped.
    LogLine changed("#param_set", now_ms);
    changed.s(p->name).fmt(",%g", static_cast<double>(p->get()));
    out.write(changed);
    if (p->flags & kParamRestartDevice) reply(out, "ok", "applies after: restart <device>");
    else if (p->flags & kParamReboot) reply(out, "ok", "applies after reboot");
    else reply(out, "ok", "applied");
}

void Console::builtin_restart(int argc, char** argv, LogOutput& out) {
    if (argc != 2) return reply(out, "error", "usage: restart <device|all>");
    bool found = false;
    for (size_t i = 0; i < device_count_; ++i) {
        if (strcmp(argv[1], "all") == 0 || strcmp(argv[1], devices_[i]->name()) == 0) {
            devices_[i]->request_restart();
            found = true;
        }
    }
    reply(out, found ? "ok" : "error", found ? "restart requested" : "no such device");
}

void Console::execute(char* line, uint32_t now_ms, LogOutput& out) {
    {
        LogLine echo("#cmd", now_ms);
        echo.s(line);
        out.write(echo);
    }
    char* argv[6];
    const int argc = split(line, argv, 6);
    if (argc == 0) return;
    const char* cmd = argv[0];

    if (strcmp(cmd, "help") == 0) {
        reply(out, "help", "hello | schema | status | params [prefix] | get <name> | set <name> <value>");
        reply(out, "help", "restart <device|all> | log on|off");
        for (size_t i = 0; i < command_count_; ++i) reply(out, "help", commands_[i].usage);
    } else if (strcmp(cmd, "hello") == 0) {
        print_hello(out);
    } else if (strcmp(cmd, "schema") == 0) {
        print_schema(out);
    } else if (strcmp(cmd, "status") == 0) {
        for (size_t i = 0; i < device_count_; ++i) {
            const Health& h = devices_[i]->health();
            LogLine l("#status", now_ms);
            l.s(devices_[i]->name()).s(to_string(h.state())).u(h.ok_count()).u(h.error_count());
            out.write(l);
        }
    } else if (strcmp(cmd, "params") == 0) {
        const char* prefix = argc > 1 ? argv[1] : "";
        for (size_t i = 0; i < params_.count(); ++i) {
            if (strncmp(params_.at(i).name, prefix, strlen(prefix)) == 0) print_param(params_.at(i), out);
        }
        reply(out, "ok", "params");
    } else if (strcmp(cmd, "get") == 0 && argc == 2) {
        const Param* p = params_.find(argv[1]);
        if (p) print_param(*p, out);
        else reply(out, "error", "unknown parameter");
    } else if (strcmp(cmd, "set") == 0) {
        builtin_set(argc, argv, now_ms, out);
    } else if (strcmp(cmd, "restart") == 0) {
        builtin_restart(argc, argv, out);
    } else if (strcmp(cmd, "log") == 0 && argc == 2) {
        data_logging_ = strcmp(argv[1], "off") != 0;
        reply(out, "ok", data_logging_ ? "log on" : "log off");
    } else {
        for (size_t i = 0; i < command_count_; ++i) {
            if (strcmp(cmd, commands_[i].name) == 0) {
                commands_[i].handler(commands_[i].context, argc, argv, now_ms, out);
                return;
            }
        }
        reply(out, "error", "unknown command (try help)");
    }
}

}  // namespace ap
