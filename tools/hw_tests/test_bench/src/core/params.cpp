#include "core/params.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ap {

float Param::get() const {
    if (type == ParamType::Float) return *static_cast<const float*>(value);
    return static_cast<float>(*static_cast<const int32_t*>(value));
}

const char* to_string(SetResult r) {
    switch (r) {
        case SetResult::Ok: return "ok";
        case SetResult::UnknownName: return "unknown parameter";
        case SetResult::OutOfRange: return "out of range";
        case SetResult::BadValue: return "not a number";
    }
    return "?";
}

bool ParamRegistry::add(const Param& p) {
    const size_t len = strlen(p.name);
    if (count_ >= kCapacity || len == 0 || len > Param::kMaxName || find(p.name) != nullptr) {
        ++rejected_;
        return false;
    }
    params_[count_++] = p;
    return true;
}

bool ParamRegistry::add_float(const char* name, float* value, float min, float max,
                              const char* help, uint8_t flags) {
    return add(Param{name, ParamType::Float, value, min, max, flags, help});
}

bool ParamRegistry::add_int(const char* name, int32_t* value, int32_t min, int32_t max,
                            const char* help, uint8_t flags) {
    return add(Param{name, ParamType::Int, value, static_cast<float>(min),
                     static_cast<float>(max), flags, help});
}

int ParamRegistry::index_of(const char* name) const {
    for (size_t i = 0; i < count_; ++i) {
        if (strcmp(params_[i].name, name) == 0) return static_cast<int>(i);
    }
    return -1;
}

const Param* ParamRegistry::find(const char* name) const {
    const int i = index_of(name);
    return i < 0 ? nullptr : &params_[i];
}

SetResult ParamRegistry::set(const char* name, float value) {
    const int i = index_of(name);
    if (i < 0) return SetResult::UnknownName;
    Param& p = params_[i];
    if (!std::isfinite(value)) return SetResult::BadValue;
    if (value < p.min || value > p.max) return SetResult::OutOfRange;
    if (p.type == ParamType::Float) {
        *static_cast<float*>(p.value) = value;
    } else {
        *static_cast<int32_t*>(p.value) = static_cast<int32_t>(lroundf(value));
    }
    ++generation_;
    return SetResult::Ok;
}

SetResult ParamRegistry::set_from_text(const char* name, const char* text) {
    if (text == nullptr || *text == '\0') return SetResult::BadValue;
    char* end = nullptr;
    const float value = strtof(text, &end);
    while (end && (*end == ' ' || *end == '\r' || *end == '\n' || *end == '\t')) ++end;
    if (end == text || (end && *end != '\0')) return SetResult::BadValue;
    return set(name, value);
}

SetResult ParamRegistry::apply_line(const char* line) {
    while (*line == ' ' || *line == '\t') ++line;
    if (*line == '#' || *line == '\0' || *line == '\r' || *line == '\n') return SetResult::Ok;
    const char* eq = strchr(line, '=');
    if (eq == nullptr) return SetResult::BadValue;
    char name[Param::kMaxName + 1];
    size_t n = static_cast<size_t>(eq - line);
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t')) --n;
    if (n == 0 || n > Param::kMaxName) return SetResult::UnknownName;
    memcpy(name, line, n);
    name[n] = '\0';
    const char* value = eq + 1;
    while (*value == ' ' || *value == '\t') ++value;
    return set_from_text(name, value);
}

size_t ParamRegistry::format_line(const Param& p, char* out, size_t size) const {
    int n;
    if (p.type == ParamType::Float) {
        n = snprintf(out, size, "%s=%g\n", p.name, static_cast<double>(p.get()));
    } else {
        n = snprintf(out, size, "%s=%ld\n", p.name,
                     static_cast<long>(*static_cast<const int32_t*>(p.value)));
    }
    return (n < 0 || static_cast<size_t>(n) >= size) ? 0 : static_cast<size_t>(n);
}

}  // namespace ap
