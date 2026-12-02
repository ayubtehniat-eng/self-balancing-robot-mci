/**
  ******************************************************************************
  * @file    tilt.c
  * @brief   Tilt angle estimation with a complementary filter.
  *
  * Neither sensor can give the angle on its own:
  *   the accelerometer measures the direction of gravity, so it is correct on
  *   average but jumps with every bump and vibration;
  *   the gyroscope measures how fast the robot is turning, so integrating it
  *   is smooth and instant but accumulates a drift that never goes away.
  *
  * The filter takes the gyroscope's change and nudges the running estimate
  * towards the accelerometer by a small fraction each step. Fast movement
  * comes from the gyroscope, the long-term average from the accelerometer.
  ******************************************************************************
  */
#include "tilt.h"
#include "config.h"
#include <math.h>

float Tilt_AccAngle(const IMU_t *imu)
{
    /* As the robot leans, gravity is shared between the forward axis and the
       up axis. The two readings are the sides of a right triangle whose
       angle is the lean, so atan2 recovers it. atan2 is used rather than a
       division so that a zero up-component and the sign of the lean are both
       handled correctly. */
    float fwd = ACC_FWD_SIGN * imu->acc_g[ACC_FWD_AXIS];
    float up  = ACC_UP_SIGN  * imu->acc_g[ACC_UP_AXIS];

    return atan2f(fwd, up) * RAD_TO_DEG;
}

void Tilt_Init(Tilt_t *tilt, const IMU_t *imu)
{
    tilt->acc_angle  = Tilt_AccAngle(imu);
    tilt->gyro_angle = tilt->acc_angle;
    tilt->angle      = tilt->acc_angle;
    tilt->rate       = 0.0f;
}

void Tilt_Update(Tilt_t *tilt, const IMU_t *imu, float dt)
{
    /* Angular rate about the axis the robot tips around */
    tilt->rate = GYRO_SIGN * imu->gyro_dps[GYRO_AXIS];

    tilt->acc_angle   = Tilt_AccAngle(imu);
    tilt->gyro_angle += tilt->rate * dt;      /* kept only for comparison */

    /* Gyro prediction first: where the angle is now if only the gyro is
       trusted. */
    float predicted = tilt->angle + tilt->rate * dt;

    /* Reject shaken accelerometer readings. When the motors run, vibration
       and wheel jolts add their own acceleration on top of gravity, and the
       angle from it can swing by tens of degrees (up to +/-170 was measured
       on the floor). A reading is skipped for this step (gyro only) when the
       total acceleration is far from 1 g, because then it is not measuring
       gravity alone.

       Only the size of the acceleration is checked, never how far the reading
       is from the current estimate: that check let the estimate lock onto a
       wrong angle after a fall (it kept rejecting the correct readings), and
       the motors kept driving with the robot on its back. */
    float ax = imu->acc_g[0], ay = imu->acc_g[1], az = imu->acc_g[2];
    float g  = sqrtf(ax * ax + ay * ay + az * az);

    if (fabsf(g - 1.0f) > ACC_G_TOL)
    {
        tilt->angle = predicted;                 /* gyro only this step */
    }
    else
    {
        /* angle = 0.98 * (angle + rate * dt) + 0.02 * acc_angle
           The gyro share keeps it smooth and instant; the small accelerometer
           share cancels the gyro's drift over about half a second. */
        tilt->angle = FILTER_ALPHA * predicted
                      + (1.0f - FILTER_ALPHA) * tilt->acc_angle;
    }

    /* Safety re-sync: if the robot is nearly still but the estimate and the
       accelerometer disagree by a lot for 0.3 s, the estimate is wrong (the
       gyro saturated in a fall, say). Jump straight to the accelerometer. */
    static uint16_t disagree = 0;
    if (fabsf(tilt->rate) < ACC_RESYNC_RATE &&
        fabsf(tilt->acc_angle - tilt->angle) > ACC_RESYNC_DEG)
    {
        if (++disagree >= ACC_RESYNC_LOOPS)
        {
            tilt->angle = tilt->acc_angle;
            disagree = 0;
        }
    }
    else
    {
        disagree = 0;
    }
}
