// test_policy.c: check that mlp.h gives the same answers as Python.
// Runs on your PC, no ESP32 needed:
// (it lives outside the sketch folder so the Arduino IDE does not try to build it)
//     cd firmware/test_policy
//     gcc -O2 -I../cartpole_fw test_policy.c -lm -o test_policy && ./test_policy
// It checks the balancing network, and the swing-up network too once
// "export_policy.py --swing" has written swing_test_vectors.h.
#include <stdio.h>
#include <math.h>
#include "mlp.h"
#include "policy_test_vectors.h"
#if __has_include("swing_test_vectors.h")
#include "swing_test_vectors.h"
#endif

static float check(const char* name, int n, const float* obs, int n_obs, const float* want,
                   float (*f)(const float*)) {
  float worst = 0;
  printf("%s network:\n", name);
  for (int i = 0; i < n; i++) {
    float out = f(obs + i * n_obs);
    float d = fabsf(out - want[i]);
    if (d > worst) worst = d;
    printf("%2d  C %+.6f  Python %+.6f\n", i, out, want[i]);
  }
  printf("largest difference %.2e  %s\n\n", worst, worst < 1e-5f ? "PASS" : "FAIL");
  return worst;
}

int main(void) {
  float worst = check("balancing", NN_N_TESTS, &NN_TEST_OBS[0][0], NN_OBS, NN_TEST_OUT, mlp_policy);
#ifdef SW_N_TESTS
  float w2 = check("swing-up", SW_N_TESTS, &SW_TEST_OBS[0][0], SW_OBS, SW_TEST_OUT, mlp_swing);
  if (w2 > worst) worst = w2;
#endif
  return worst < 1e-5f ? 0 : 1;
}
