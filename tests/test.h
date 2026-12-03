/*
 * test.h - minimal assert-style checks for the host tests.
 *
 * CHECK(cond)              fails if cond is false
 * CHECK_NEAR(a, b, tol)    fails if |a - b| > tol
 * TEST_RESULT()            prints a summary; use as main()'s return value
 *
 * A failed check prints file:line and the expression, then carries on so one
 * run shows every failure.
 */

#ifndef TESTS_TEST_H_
#define TESTS_TEST_H_

#include <stdio.h>

static int test_checks = 0;
static int test_failures = 0;

#define CHECK(cond) do { \
	test_checks++; \
	if (!(cond)) { \
		test_failures++; \
		printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
	} \
} while (0)

#define CHECK_NEAR(a, b, tol) do { \
	double test_a_ = (double) (a), test_b_ = (double) (b); \
	double test_d_ = test_a_ - test_b_; \
	test_checks++; \
	if (test_d_ > (double) (tol) || -test_d_ > (double) (tol)) { \
		test_failures++; \
		printf("FAIL %s:%d: %s = %g, expected %g (+/- %g)\n", __FILE__, \
				__LINE__, #a, test_a_, test_b_, (double) (tol)); \
	} \
} while (0)

#define TEST_RESULT() ( \
	printf("%s: %d checks, %d failed\n", __FILE__, test_checks, test_failures), \
	test_failures ? 1 : 0)

#endif /* TESTS_TEST_H_ */
