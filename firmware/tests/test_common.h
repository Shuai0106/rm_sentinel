/**
  ******************************************************************************
  * @file    test_common.h
  * @brief   极简单测框架（无外部依赖，PC 上直接跑）
  *
  * @note    先用它跑起来；后面接 Unity + CMock 时，把 CHECK_* 换成 TEST_ASSERT_*
  *          即可，测试用例本身不用改。
  ******************************************************************************
  */
#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <stdio.h>

static int g_test_fail = 0;
static int g_test_count = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        g_test_count++;                                                      \
        if (!(cond)) {                                                       \
            printf("  FAIL  %s:%d  %s\n", __FILE__, __LINE__, #cond);        \
            g_test_fail++;                                                   \
        }                                                                    \
    } while (0)

#define CHECK_EQ_HEX(actual, expect)                                         \
    do {                                                                     \
        unsigned long _a = (unsigned long)(actual);                          \
        unsigned long _e = (unsigned long)(expect);                          \
        g_test_count++;                                                      \
        if (_a != _e) {                                                      \
            printf("  FAIL  %s:%d  actual=0x%lX expect=0x%lX\n",             \
                   __FILE__, __LINE__, _a, _e);                              \
            g_test_fail++;                                                   \
        }                                                                    \
    } while (0)

#define TEST_SUITE_REPORT(name)                                              \
    do {                                                                     \
        printf("[%s] %d checks, %d failed\n", (name), g_test_count, g_test_fail); \
        return (g_test_fail == 0) ? 0 : 1;                                   \
    } while (0)

#endif /* TEST_COMMON_H */
