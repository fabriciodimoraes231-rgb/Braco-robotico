/*
 * joints.h — calibração, limites e rampa das juntas do braço.
 *
 * C puro, sem dependência do ESP-IDF: compila e é testado no PC
 * (firmware/test/test_joints.c).
 *
 * Unidades: juntas de rotação em rad, garra em metros (abertura de cada
 * dedo, 0 = fechada). Ângulo zero = braço reto para cima, igual ao CAD/URDF.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ARM_NUM_JOINTS 6

typedef enum {
    J_BASE = 0,
    J_SHOULDER,
    J_ELBOW,
    J_WRIST_PITCH,
    J_WRIST_ROLL,
    J_GRIPPER,
} joint_id_t;

typedef struct {
    const char *name;     /* nome da junta no URDF / joint_states */
    uint8_t channel;      /* canal do PCA9685 */
    float center_us;      /* pulso na posição 0 da junta */
    float us_per_unit;    /* µs por rad (ou por m na garra); o sinal define o sentido */
    float min_pos;        /* limite inferior (rad ou m) */
    float max_pos;        /* limite superior (rad ou m) */
    float max_vel;        /* velocidade máxima da rampa (rad/s ou m/s) */
    float min_us;         /* trava absoluta de pulso, protege o servo */
    float max_us;
    float home;           /* posição ao ligar */
} joint_cal_t;

typedef struct {
    const joint_cal_t *cal;
    float target[ARM_NUM_JOINTS];
    float current[ARM_NUM_JOINTS];
} joints_t;

/* Tabela de calibração (calib.c). Ajuste depois da calibração. */
extern const joint_cal_t ARM_CALIBRATION[ARM_NUM_JOINTS];

void  joints_init(joints_t *j, const joint_cal_t *cal);
float joints_clamp(const joint_cal_t *c, float pos);
/* Define o alvo de uma junta (aplica limites; ignora NaN/inf). Retorna false se ignorou. */
bool  joints_set_target(joints_t *j, int idx, float pos);
/* Avança 'current' em direção a 'target' respeitando max_vel. dt em segundos. */
void  joints_step(joints_t *j, float dt);
/* Converte posição da junta em largura de pulso (µs), já travada em [min_us, max_us]. */
float joints_to_us(const joint_cal_t *c, float pos);
/* Verdadeiro se todas as juntas chegaram ao alvo (tolerância tol). */
bool  joints_settled(const joints_t *j, float tol);
