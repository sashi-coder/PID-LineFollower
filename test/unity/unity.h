/**
 * Minimal Unity stub for local host compilation verification.
 * The real Unity framework is downloaded by PlatformIO at test time.
 */
#ifndef UNITY_H
#define UNITY_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

static int _unity_failures = 0;
static int _unity_tests    = 0;
static const char *_current_test = "";

static inline void UnityBegin(const char *f) { (void)f; _unity_failures = 0; _unity_tests = 0; }
static inline int  UnityEnd(void) {
    printf("\n%d Tests %d Failures 0 Ignored\n", _unity_tests, _unity_failures);
    if (_unity_failures) { printf("FAIL\n"); return 1; }
    printf("OK\n");
    return 0;
}

#define UNITY_BEGIN()  UnityBegin(__FILE__)
#define UNITY_END()    UnityEnd()

#define RUN_TEST(fn) do { \
    _current_test = #fn; \
    _unity_tests++; \
    printf("  %s ...", #fn); \
    fn(); \
    printf(" PASS\n"); \
} while(0)

#define TEST_PASS() do { } while(0)

#define TEST_FAIL_MESSAGE(msg) do { \
    printf(" FAIL: %s\n", msg); \
    _unity_failures++; \
    return; \
} while(0)

#define TEST_ASSERT_TRUE_MESSAGE(cond, msg) do { \
    if (!(cond)) TEST_FAIL_MESSAGE(msg); \
} while(0)

#define TEST_ASSERT_FALSE_MESSAGE(cond, msg) do { \
    if ((cond)) TEST_FAIL_MESSAGE(msg); \
} while(0)

#define TEST_ASSERT_TRUE(cond)  TEST_ASSERT_TRUE_MESSAGE(cond,  "Expected TRUE")
#define TEST_ASSERT_FALSE(cond) TEST_ASSERT_FALSE_MESSAGE(cond, "Expected FALSE")

#define TEST_ASSERT_EQUAL_INT_MESSAGE(exp, act, msg) do { \
    if ((exp) != (act)) { \
        printf(" FAIL: %s (expected %d, got %d)\n", msg, (int)(exp), (int)(act)); \
        _unity_failures++; return; \
    } \
} while(0)

#define TEST_ASSERT_EQUAL_INT(exp, act) \
    TEST_ASSERT_EQUAL_INT_MESSAGE(exp, act, "Values not equal")

#define TEST_ASSERT_FLOAT_WITHIN(delta, exp, act) do { \
    float _d = (float)(act) - (float)(exp); \
    if (_d < 0) _d = -_d; \
    if (_d > (float)(delta)) { \
        printf(" FAIL: float not within delta (exp=%f act=%f delta=%f)\n", \
               (double)(exp), (double)(act), (double)(delta)); \
        _unity_failures++; return; \
    } \
} while(0)

#ifdef __cplusplus
}
#endif
#endif /* UNITY_H */
