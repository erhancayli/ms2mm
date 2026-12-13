// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: a deliberately tiny test harness (no third-party test framework).
#pragma once

#include <cmath>
#include <cstdio>
#include <vector>

namespace ms2mm_test {

struct Case {
    const char* name;
    void (*fn)();
};

std::vector<Case>& registry();
void report_failure(const char* file, int line, const char* expr, const char* detail);
extern int g_checks;

struct Registrar {
    Registrar(const char* name, void (*fn)()) { registry().push_back(Case{name, fn}); }
};

}  // namespace ms2mm_test

#define MS2MM_JOIN2(a, b) a##b
#define MS2MM_JOIN(a, b) MS2MM_JOIN2(a, b)

#define TEST_CASE(name)                                                          \
    static void name();                                                          \
    static const ::ms2mm_test::Registrar MS2MM_JOIN(registrar_, name)(#name, &name); \
    static void name()

#define CHECK(expr)                                                               \
    do {                                                                          \
        ++::ms2mm_test::g_checks;                                                 \
        if (!(expr)) {                                                            \
            ::ms2mm_test::report_failure(__FILE__, __LINE__, #expr, "");          \
        }                                                                         \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                         \
    do {                                                                          \
        ++::ms2mm_test::g_checks;                                                 \
        const double a_ = (actual);                                               \
        const double e_ = (expected);                                             \
        const double t_ = (tol);                                                  \
        if (!(std::fabs(a_ - e_) <= t_)) {                                        \
            char buf_[200];                                                       \
            std::snprintf(buf_, sizeof buf_, "got %.12g, expected %.12g (tol %.3g)", a_, e_, t_); \
            ::ms2mm_test::report_failure(__FILE__, __LINE__, #actual, buf_);      \
        }                                                                         \
    } while (0)
