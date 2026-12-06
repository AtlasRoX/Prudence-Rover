/* The C network must give what PyTorch gave for the same input. */
#include <math.h>
#include <stdio.h>

#include "mlp.h"
#include "mlp_testvec.h"

int main(void)
{
    float out[AF_NOUT];
    mlp_run(MLP_TEST_IN, out);
    float worst = 0;
    for (int i = 0; i < AF_NOUT; i++)
        worst = fmaxf(worst, fabsf(out[i] - MLP_TEST_OUT[i]));
    if (worst > 1e-4f) {
        printf("FAIL mlp: C differs from PyTorch by %.6f m\n", worst);
        return 1;
    }
    printf("mlp: C matches PyTorch (max diff %.2e m)\n", worst);
    return 0;
}
