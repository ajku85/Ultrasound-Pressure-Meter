/**
* @file test_ultrasonic_suite.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Deterministic testbench entry point for the ultrasonic meter modules.
 */

#ifndef TEST_ULTRASONIC_SUITE_H
#define TEST_ULTRASONIC_SUITE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Executes all deterministic testbench checks.
 *
 * @return True if every test case passes, false if any assertion fails.
 */
bool test_ultrasonic_run_all(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_ULTRASONIC_SUITE_H */