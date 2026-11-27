/*
 * calib.c — tabela de calibração dos servos.
 *
 * Valores INICIAIS, ainda não calibrados. Antes de montar os horns, rode a
 * ferramenta de calibração (ros2 run braco_control calibrate) e anote para
 * cada servo:
 *   - center_us: pulso em que a junta fica na posição zero (braço reto para cima);
 *   - o sinal de us_per_unit: se a junta gira ao contrário do URDF, troque o sinal;
 *   - min_us / max_us: os batentes reais do seu servo (SG90 costuma ir de ~500 a ~2400 µs).
 *
 * SG90: ~2000 µs para 180° → ~636,6 µs/rad.
 * Garra: pinhão com raio primitivo de 10 mm → 1 mm de abertura = 0,1 rad
 *        → 636,6 µs/rad ÷ 0,010 m = 63 662 µs/m.
 */
#include "joints.h"

#define SG90_US_PER_RAD 636.6f
#define PINION_RADIUS_M 0.010f
#define DEG(x) ((x) * 0.01745329252f)

const joint_cal_t ARM_CALIBRATION[ARM_NUM_JOINTS] = {
    [J_BASE] = {
        .name = "base_joint", .channel = 0,
        .center_us = 1500.0f, .us_per_unit = SG90_US_PER_RAD,
        .min_pos = DEG(-90), .max_pos = DEG(90), .max_vel = DEG(90),
        .min_us = 500.0f, .max_us = 2500.0f, .home = 0.0f,
    },
    [J_SHOULDER] = {
        .name = "shoulder_joint", .channel = 1,
        .center_us = 1500.0f, .us_per_unit = SG90_US_PER_RAD,
        /* limitado a ±50°: com o braço esticado, o SG90 do ombro passa do torque nominal
           perto da horizontal (~1,9 kg·cm). Aumente só com MG92B ou mola de compensação. */
        .min_pos = DEG(-50), .max_pos = DEG(50), .max_vel = DEG(60),
        .min_us = 500.0f, .max_us = 2500.0f, .home = 0.0f,
    },
    [J_ELBOW] = {
        .name = "elbow_joint", .channel = 2,
        .center_us = 1500.0f, .us_per_unit = SG90_US_PER_RAD,
        .min_pos = DEG(-90), .max_pos = DEG(90), .max_vel = DEG(75),
        .min_us = 500.0f, .max_us = 2500.0f, .home = 0.0f,
    },
    [J_WRIST_PITCH] = {
        .name = "wrist_pitch_joint", .channel = 3,
        .center_us = 1500.0f, .us_per_unit = SG90_US_PER_RAD,
        .min_pos = DEG(-90), .max_pos = DEG(90), .max_vel = DEG(90),
        .min_us = 500.0f, .max_us = 2500.0f, .home = 0.0f,
    },
    [J_WRIST_ROLL] = {
        .name = "wrist_roll_joint", .channel = 4,
        .center_us = 1500.0f, .us_per_unit = SG90_US_PER_RAD,
        .min_pos = DEG(-90), .max_pos = DEG(90), .max_vel = DEG(120),
        .min_us = 500.0f, .max_us = 2500.0f, .home = 0.0f,
    },
    [J_GRIPPER] = {
        .name = "gripper_joint", .channel = 5,
        /* pulso com a garra FECHADA (0 m); abrir aumenta o pulso */
        .center_us = 1000.0f, .us_per_unit = SG90_US_PER_RAD / PINION_RADIUS_M,
        .min_pos = 0.0f, .max_pos = 0.015f, .max_vel = 0.020f,
        .min_us = 500.0f, .max_us = 2500.0f, .home = 0.005f,
    },
};
