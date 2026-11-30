// test_policy.c: check that mlp.h gives the same answers as Python.
// Runs on your PC, no ESP32 needed:
//     gcc -O2 -I../include test_policy.c -lm -o test_policy && ./test_policy
#include <stdio.h>
#include <math.h>
#include "mlp.h"
#include "policy_test_vectors.h"

int main(void) {
  float worst = 0;
  for (int i = 0; i < NN_N_TESTS; i++) {
    float out = mlp_policy(NN_TEST_OBS[i]);
    float d = fabsf(out - NN_TEST_OUT[i]);
    if (d > worst) worst = d;
    printf("%2d  C %+.6f  Python %+.6f\n", i, out, NN_TEST_OUT[i]);
  }
  printf("largest difference %.2e  %s\n", worst, worst < 1e-5f ? "PASS" : "FAIL");
  return worst < 1e-5f ? 0 : 1;
}
