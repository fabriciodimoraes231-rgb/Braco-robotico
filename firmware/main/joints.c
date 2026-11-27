#include "joints.h"

#include <math.h>
#include <stddef.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void joints_init(joints_t *j, const joint_cal_t *cal)
{
    j->cal = cal;
    for (int i = 0; i < ARM_NUM_JOINTS; i++) {
        float h = joints_clamp(&cal[i], cal[i].home);
        j->target[i] = h;
        j->current[i] = h;
    }
}

float joints_clamp(const joint_cal_t *c, float pos)
{
    return clampf(pos, c->min_pos, c->max_pos);
}

bool joints_set_target(joints_t *j, int idx, float pos)
{
    if (idx < 0 || idx >= ARM_NUM_JOINTS || !isfinite(pos)) {
        return false;
    }
    j->target[idx] = joints_clamp(&j->cal[idx], pos);
    return true;
}

void joints_step(joints_t *j, float dt)
{
    if (dt <= 0.0f) return;
    for (int i = 0; i < ARM_NUM_JOINTS; i++) {
        float diff = j->target[i] - j->current[i];
        float max_step = j->cal[i].max_vel * dt;
        j->current[i] += clampf(diff, -max_step, max_step);
    }
}

float joints_to_us(const joint_cal_t *c, float pos)
{
    float us = c->center_us + c->us_per_unit * joints_clamp(c, pos);
    return clampf(us, c->min_us, c->max_us);
}

bool joints_settled(const joints_t *j, float tol)
{
    for (int i = 0; i < ARM_NUM_JOINTS; i++) {
        if (fabsf(j->target[i] - j->current[i]) > tol) return false;
    }
    return true;
}
