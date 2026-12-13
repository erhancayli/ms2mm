// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
#include <cstdio>

#include "testing.hpp"

namespace ms2mm_test {

int g_checks = 0;
static int g_failures = 0;
static const char* g_current = "";

std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

void report_failure(const char* file, int line, const char* expr, const char* detail) {
    ++g_failures;
    std::printf("  FAIL [%s] %s:%d: %s %s\n", g_current, file, line, expr, detail);
}

}  // namespace ms2mm_test

int main() {
    using namespace ms2mm_test;
    int failed_cases = 0;
    for (const Case& c : registry()) {
        g_current = c.name;
        const int before = g_failures;
        c.fn();
        const bool ok = g_failures == before;
        if (!ok) {
            ++failed_cases;
        }
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", c.name);
    }
    std::printf("\n%zu test cases, %d checks, %d failed cases\n", registry().size(), g_checks,
                failed_cases);
    return failed_cases == 0 ? 0 : 1;
}
