#include "mbot_odometry.h"
#include <math.h>
#include <stdbool.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta) {
    // Update pose
    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
    *theta += wz * dt;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;
}

void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z,
                                float *x, float *y, float *theta)
{
    if (!x || !y || !theta || dt <= 0.0f) return;

    // Gyro bias (rad/s): the gyro reads this much while not turning (~0.004 rad/s = 0.22 deg/s
    // measured on a robot at rest, i.e. ~13 deg of heading drift per minute if not removed).
    // Learned while the robot is still, and subtracted from every reading.
    static float gyro_bias = 0.0f;
    // Loops in a row the wheels have said "not moving". The wheels also read ~0 for an
    // instant whenever a turn stops or reverses, while the robot is still rotating; learning
    // the bias then pulled it to +-0.6 deg/s and drifted the heading 40 deg in a 4-min run.
    // So only learn after the wheels have been still for 0.5 s.
    static int still_loops = 0;
    const bool wheels_still = fabsf(vx) < 0.005f && fabsf(wz) < 0.01f;
    still_loops = wheels_still ? still_loops + 1 : 0;
    // Also skip readings far from the current bias (a bump, or the robot being turned by hand).
    if (still_loops * dt >= 0.5f && fabsf(gyro_z - gyro_bias) < 0.05f) {
        gyro_bias += 0.01f * (gyro_z - gyro_bias);  // slow average, ~1 s at 100 Hz
    }
    const float w = gyro_z - gyro_bias;

    // Midpoint heading for more accurate position integration.
    float th = *theta + 0.5f * w * dt;
    float c = cosf(th), s = sinf(th);

    *x += (vx * c - vy * s) * dt;
    *y += (vx * s + vy * c) * dt;
    *theta += w * dt;

    // Normalize heading to (-pi, pi].
    while (*theta > PI)   *theta -= 2.0f * PI;
    while (*theta <= -PI) *theta += 2.0f * PI;
}