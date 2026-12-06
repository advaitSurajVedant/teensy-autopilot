// Firmware identity, printed in "#hello" and saved in every bench report.
// tools/pio_build_info.py defines AP_BUILD_VERSION from `git describe`.
#pragma once

#ifndef AP_BUILD_VERSION
#define AP_BUILD_VERSION "dev"
#endif

namespace ap {
constexpr const char* kBuildVersion = AP_BUILD_VERSION " " __DATE__ " " __TIME__;
}
