#pragma once

// Tiny zero-dependency test framework. One test executable, no CTest libs.
//
//   TEST(some_name) {
//       CHECK(1 + 1 == 2);
//       CHECK_NEAR(0.1 + 0.2, 0.3, 1e-9);
//   }
//
// A failing CHECK prints file:line and aborts the current test (early return),
// so later checks in the same test aren't cascading misleads. The runner
// reports one PASS/FAIL per test and exits non-zero on any failure.

#include <cmath>
#include <cstdio>
#include <vector>

namespace testfw {

struct Test {
    const char* name;
    void (*fn)();
};

inline std::vector<Test>& tests()
{
    static std::vector<Test> t;
    return t;
}

struct Registrar {
    Registrar(const char* name, void (*fn)()) { tests().push_back({name, fn}); }
};

inline int failures = 0;

inline bool report(bool ok, const char* expr, const char* file, int line)
{
    if (!ok) {
        std::printf("    FAIL %s:%d  (%s)\n", file, line, expr);
        ++failures;
    }
    return ok;
}

inline void report_near(double a, double b, double eps,
                        const char* a_expr, const char* b_expr,
                        const char* file, int line)
{
    if (std::fabs(a - b) > eps) {
        std::printf("    FAIL %s:%d  |%s - %s| = |%g - %g| > %g\n",
                    file, line, a_expr, b_expr, a, b, eps);
        ++failures;
    }
}

inline int run_all()
{
    for (const Test& t : tests()) {
        const int before = failures;
        std::printf("[ RUN  ] %s\n", t.name);
        t.fn();
        if (failures == before)
            std::printf("[  OK  ] %s\n", t.name);
        else
            std::printf("[ FAIL ] %s\n", t.name);
    }
    std::printf("\n%zu test(s), %d failure(s)\n", tests().size(), failures);
    return failures == 0 ? 0 : 1;
}

} // namespace testfw

#define TEST(name) \
    static void tf_test_##name(); \
    static ::testfw::Registrar tf_reg_##name(#name, &tf_test_##name); \
    static void tf_test_##name()

#define CHECK(cond) \
    do { if (!::testfw::report((cond), #cond, __FILE__, __LINE__)) return; } while (0)

#define CHECK_NEAR(a, b, eps) \
    do { ::testfw::report_near((a), (b), (eps), #a, #b, __FILE__, __LINE__); } while (0)
