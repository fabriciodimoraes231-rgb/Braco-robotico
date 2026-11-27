/* Testes da lógica de juntas no PC:  gcc -std=c11 -Wall -Wextra -I../main ../main/joints.c ../main/calib.c test_joints.c -lm -o test_joints && ./test_joints */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "joints.h"

#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))
#define DEG(x) ((x) * 0.01745329252f)

int main(void)
{
    joints_t j;
    joints_init(&j, ARM_CALIBRATION);

    /* posição inicial = home de cada junta */
    for (int i = 0; i < ARM_NUM_JOINTS; i++) assert(NEAR(j.current[i], ARM_CALIBRATION[i].home, 1e-6f));

    /* centro: 0 rad -> center_us */
    assert(NEAR(joints_to_us(&ARM_CALIBRATION[J_BASE], 0.0f), 1500.0f, 0.01f));
    /* 90° no SG90 -> ~1000 us de excursão */
    assert(NEAR(joints_to_us(&ARM_CALIBRATION[J_BASE], DEG(90)), 1500.0f + 1000.0f, 1.0f));
    assert(NEAR(joints_to_us(&ARM_CALIBRATION[J_BASE], DEG(-90)), 500.0f, 1.0f));
    /* limite do ombro (±50°) é respeitado antes da conversão */
    assert(NEAR(joints_to_us(&ARM_CALIBRATION[J_SHOULDER], DEG(80)), 1500.0f + 636.6f * DEG(50), 0.5f));
    /* garra: 15 mm -> 1,5 rad no pinhão -> +955 us */
    assert(NEAR(joints_to_us(&ARM_CALIBRATION[J_GRIPPER], 0.015f), 1000.0f + 954.9f, 1.0f));
    assert(NEAR(joints_to_us(&ARM_CALIBRATION[J_GRIPPER], -0.01f), 1000.0f, 0.01f));

    /* set_target: limita e rejeita NaN */
    assert(joints_set_target(&j, J_ELBOW, DEG(200)));
    assert(NEAR(j.target[J_ELBOW], DEG(90), 1e-5f));
    assert(!joints_set_target(&j, J_ELBOW, NAN));
    assert(!joints_set_target(&j, 7, 0.1f));
    assert(NEAR(j.target[J_ELBOW], DEG(90), 1e-5f));

    /* rampa: cotovelo a 75°/s leva ~1,2 s para ir de 0 a 90° a 50 Hz */
    int steps = 0;
    while (!NEAR(j.current[J_ELBOW], j.target[J_ELBOW], 1e-5f) && steps < 1000) {
        float before = j.current[J_ELBOW];
        joints_step(&j, 0.02f);
        assert(j.current[J_ELBOW] - before <= DEG(75) * 0.02f + 1e-6f);   /* nunca passa da velocidade */
        assert(j.current[J_ELBOW] <= j.target[J_ELBOW] + 1e-6f);           /* nunca ultrapassa o alvo */
        steps++;
    }
    assert(steps == 60);
    printf("cotovelo 0 -> 90 graus em %d passos (%.2f s)\n", steps, steps * 0.02f);

    /* settled */
    for (int k = 0; k < 500; k++) joints_step(&j, 0.02f);
    assert(joints_settled(&j, 1e-4f));
    joints_step(&j, 0.0f);   /* dt zero não faz nada */

    printf("todos os testes passaram\n");
    return 0;
}
