#include <cstdio>

#include "test_framework.h"

int main() {
    int failed_cases = 0;
    for (const auto& c : test::registry()) {
        const int before = test::failures();
        c.fn();
        const bool ok = test::failures() == before;
        if (!ok) ++failed_cases;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", c.name);
    }
    std::printf("\n%zu tests, %d failed\n", test::registry().size(), failed_cases);
    return failed_cases == 0 ? 0 : 1;
}
