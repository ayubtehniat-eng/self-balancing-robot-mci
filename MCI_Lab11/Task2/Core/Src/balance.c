/**
  ******************************************************************************
  * @file    balance.c
  * @brief   The balance controller.
  *
  * Everything that must happen at a fixed rate lives in Balance_Step(), which
  * the timer ISR calls every DT seconds. A hardware timer drives it so the
  * interval is exact: the filter integrates rate * dt and the controller
  * divides by dt, so any jitter in the interval corrupts both.
  ******************************************************************************
  */
#include "balance.h"
#include "config.h"
#include "imu.h"
#include "tilt.h"
#include "pid.h"
#include "motor.h"
#include "uart_print.h"
#include "qtr.h"
#include <math.h>

static IMU_t  imu;
static Tilt_t tilt;
static PID_t  pid;

static volatile float setpoint = 0.0f;  /* balance angle; keys can change it live */

/* Driving command: written by the main loop (keyboard), read by the ISR.
   The ramped copies are only touched inside the ISR. */
static volatile float drive_lean_target = 0.0f;
static volatile float drive_turn_target = 0.0f;
static volatile float drive_push_pct = DRIVE_PUSH_PCT;
static float drive_lean = 0.0f;
static float drive_turn = 0.0f;

/* Speed loop (SPEED_LOOP 1). The target is written by the main loop; the rest
   is only touched inside the ISR. */
static volatile float speed_target = 0.0f;  /* percent, + = forward        */
static float speed_ramped = 0.0f;           /* target, eased in            */
static float speed_est    = 0.0f;           /* averaged motor command      */
static float speed_int    = 0.0f;           /* sum of speed error * dt     */
static float speed_lean   = 0.0f;           /* lean the speed loop asks for*/
static volatile uint8_t speed_mode = SPEED_MODE_DEFAULT;
static float speed_prev = 0.0f;     /* previous measured speed, for D      */
static float speed_dlpf = 0.0f;     /* filtered speed derivative           */
static float last_output  = 0.0f;           /* previous motor command      */
static volatile float s_speed = 0.0f;       /* for printing                */
static volatile float s_lean  = 0.0f;

/* Written by the ISR, read by the main loop, so they must be volatile */
static volatile float   s_acc_angle  = 0.0f;
static volatile float   s_gyro_angle = 0.0f;
static volatile float   s_angle      = 0.0f;
static volatile float   s_rate       = 0.0f;
static volatile float   s_output     = 0.0f;
static volatile uint8_t s_armed      = 0;
static volatile uint8_t s_print_flag = 0;
static volatile float   s_bal        = 0.0f;  /* average angle while standing */

/* Measure the balance angle by averaging the filtered angle while the robot
   is held upright. Averaging removes the accelerometer's noise, so the stored
   value is the true resting angle rather than one noisy sample. The balance
   point is rarely 0 degrees, because the battery and board are not centred
   over the wheel axle. */
static float measure_setpoint(void)
{
    float sum = 0.0f;

    /* Let the filter converge first. Averaging immediately would include the
       transient and drag the result away from the resting angle. */
    for (int n = 0; n < SETPOINT_SETTLE; n++)
    {
        IMU_Read(&imu);
        Tilt_Update(&tilt, &imu, DT);
        HAL_Delay(SETPOINT_DELAY_MS);
    }

    for (int n = 0; n < SETPOINT_SAMPLES; n++)
    {
        IMU_Read(&imu);
        Tilt_Update(&tilt, &imu, DT);
        sum += tilt.angle;
        HAL_Delay(SETPOINT_DELAY_MS);
    }

    return sum / SETPOINT_SAMPLES;
}

void Balance_Init(I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi,
                  TIM_HandleTypeDef *htim_right, TIM_HandleTypeDef *htim_left)
{
    uprintf("\r\nLab 11 Task 2: tilt angle + PID motor control\r\n");

    if (IMU_Init(hi2c, hspi) != HAL_OK)
    {
        uprintf("Sensor ID check failed\r\n");
    }

    uprintf("Calibrating gyro: keep the robot STILL (lying down is fine)...\r\n");
    IMU_Calibrate(&imu);

    IMU_Read(&imu);
    Tilt_Init(&tilt, &imu);

#if USE_FIXED_SETPOINT
    /* The balance point was measured once and stored in config.h, so there
       is nothing to measure and the hold does not matter. */
    setpoint = SETPOINT_FIXED_DEG;
    (void)measure_setpoint;
    uprintf("Setpoint = %.2f deg (fixed in config.h)\r\n", setpoint);
#else
    uprintf("Measuring the balance angle, keep holding...\r\n");
    setpoint = measure_setpoint();
    uprintf("Setpoint = %.2f deg (measured from the hold)\r\n", setpoint);
#endif
    s_bal = setpoint;

#if QTR_ENABLED
    Qtr_Init();
    uprintf("QTR-8A on ADC3: PB1 PB0 PB13 PD10 PD11 PD12 PD13 PD14\r\n");
#endif
    PID_Init(&pid, PID_KP, PID_KI, PID_KD);
    Motor_Init(htim_right, htim_left);

    uprintf("PID: Kp=%.2f Ki=%.2f Kd=%.2f, dt=%.3f s, loop=%u Hz\r\n",
            pid.kp, pid.ki, pid.kd, (float)DT, (unsigned)LOOP_HZ);
    uprintf("Ready. Stand the robot up and let go; it arms by itself.\r\n");
}

/* Light a board LED while the controller is armed, so the robot can be read
   from across the room without looking at the terminal. */
static void arm_led(uint8_t on)
{
#if ARM_LED_ENABLED
    HAL_GPIO_WritePin(GPIOE, LD6_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    (void)on;
#endif
}

/* Move value towards target by at most step, so commands ease in */
static float ramp_towards(float value, float target, float step)
{
    if (value < target - step) return value + step;
    if (value > target + step) return value - step;
    return target;
}

/* Send the balance output to the wheels, with the turn split across them */
static void drive_motors(float output, float turn)
{
    /* Motor deadband: tiny corrections are not sent to the motors, so they
       do not buzz back and forth around zero. Larger ones pass unchanged. */
    if (fabsf(output) < MOTOR_DEADBAND_PCT && fabsf(turn) < 0.1f)
    {
        output = 0.0f;
    }
#if MOTORS_ENABLED
    Motor_SetSigned(MOTOR_RIGHT, output + turn);
    Motor_SetSigned(MOTOR_LEFT,  output - turn);
#else
    (void)output; (void)turn;
#endif
}

void Balance_SetDrive(float lean_deg, float turn_pct)
{
    drive_lean_target = lean_deg;
    drive_turn_target = turn_pct;
}

void  Balance_SetPush(float pct) { drive_push_pct = pct; }
float Balance_GetPush(void)      { return drive_push_pct; }

void Balance_SetSpeed(float speed_pct)
{
    speed_target = speed_pct;
}

/* ---------------- Live tuning (called from the main loop) ---------------- */
void Balance_SetSetpoint(float deg)   { setpoint = deg; }
float Balance_GetSetpoint(void)       { return setpoint; }
float Balance_GetAngle(void)          { return s_angle; }
float Balance_GetBal(void)            { return s_bal; }
float Balance_GetKp(void)             { return pid.kp; }
float Balance_GetKd(void)             { return pid.kd; }
void  Balance_SetGains(float kp, float kd)
{
    if (kp < 0.0f) kp = 0.0f;
    if (kd < 0.0f) kd = 0.0f;
    pid.kp = kp;
    pid.kd = kd;
}

/* Clear the speed loop, e.g. after a fall, so it restarts from rest */
static void speed_loop_reset(void)
{
    speed_target = 0.0f;
    speed_ramped = 0.0f;
    speed_est    = 0.0f;
    speed_int    = 0.0f;
    speed_lean   = 0.0f;
    last_output  = 0.0f;
    speed_prev   = 0.0f;
    speed_dlpf   = 0.0f;
}

/* Speed loop mode, switchable live (key v):
     0 = no speed loop: driving is a fixed lean (open loop)
     1 = PI  speed loop: the loop picks the lean to hold the target speed
     2 = PID speed loop: same plus a D term on the measured speed          */

void    Balance_SetSpeedMode(uint8_t m) { speed_mode = (m > 2U) ? 0U : m; speed_int = 0.0f; }
uint8_t Balance_GetSpeedMode(void)      { return speed_mode; }

/* Measured speed, no encoders: the motor command averaged over
   SPEED_FILTER_S. The quick balancing corrections cancel out; the steady
   part is what moves the robot. Sign: measured on this robot, driving
   towards a forward (+) lean needs a NEGATIVE motor command, so forward
   speed = -average command. Updated every step in every mode. */
static float speed_measure(void)
{
    speed_est += (last_output - speed_est) * (DT / SPEED_FILTER_S);
    return -speed_est;
}

/* The speed loop: compare measured speed with the target and decide how far
   to lean. Runs every DT but reacts over about a second, much slower than
   the balance loop, so the two do not fight.
       lean = feedforward + Kp*e + Ki*integral(e) - Kd*d(speed)/dt
   The D term acts on the measured speed (not the error), so a change of
   target does not kick it. */
static float speed_loop_step(float v)
{
    speed_ramped = ramp_towards(speed_ramped, speed_target, SPEED_RAMP * DT);
    float err = speed_ramped - v;

    speed_int += err * DT;
    const float int_max = SPEED_LEAN_MAX / SPEED_KI;
    if (speed_int >  int_max) speed_int =  int_max;
    if (speed_int < -int_max) speed_int = -int_max;

    float dv = (v - speed_prev) / DT;
    speed_prev = v;
    speed_dlpf += (dv - speed_dlpf) * SPEED_D_LPF;

    /* At a steady speed the balance loop's average output is about
       -Kp x lean, so the lean for the target speed is known in advance. */
    float feedforward = speed_ramped / pid.kp;

    float lean = feedforward + SPEED_KP * err + SPEED_KI * speed_int;
    if (speed_mode == 2U) lean -= SPEED_KD * speed_dlpf;

    if (lean >  SPEED_LEAN_MAX) lean =  SPEED_LEAN_MAX;
    if (lean < -SPEED_LEAN_MAX) lean = -SPEED_LEAN_MAX;
    return lean;
}

void Balance_Step(void)
{
    static uint32_t print_count  = 0;

    /* 1. Read both sensors and update the tilt estimate. This happens in
          every mode, so the terminal always shows what the robot thinks. */
    IMU_Read(&imu);
    Tilt_Update(&tilt, &imu, DT);

    float error  = fabsf(tilt.angle - setpoint);
    float output = 0.0f;
    uint8_t driving = 0;

#if MOTOR_TEST_MODE == 2

    /* Dead-zone measurement: no controller, no friction compensation. The
       duty climbs one step per second, and the LED toggles each second so
       the steps can be counted without a terminal. */
    static uint32_t ramp_tick = 0;
    uint32_t seconds = ramp_tick / LOOP_HZ;
    ramp_tick++;

    output = (float)seconds * MOTOR_RAMP_STEP;
    if (output > MOTOR_RAMP_MAX) output = MOTOR_RAMP_MAX;

    Motor_SetRawBoth(output);
    driving = (uint8_t)(seconds % 2U);     /* LD6: off, on, off, on ...      */
    (void)error;

#elif MOTOR_TEST_MODE

    /* Hardware check: the controller is bypassed entirely. Drive both motors
       one way, then the other, regardless of what the sensors say. If the
       wheels do not turn here, the fault is wiring, power or the driver. */
    static uint32_t test_tick = 0;
    const uint32_t half_cycle = MOTOR_TEST_SECONDS * LOOP_HZ;

    output = ((test_tick / half_cycle) % 2U) ? -MOTOR_TEST_DUTY : MOTOR_TEST_DUTY;
    test_tick++;

    Motor_SetBoth(output);
    driving = 1;
    (void)error;

#elif ARMING_ENABLED

    /* Wait until the robot is standing up steadily before driving anything */
    static uint32_t steady_count = 0;
    static uint8_t  armed        = 0;
    const uint32_t arm_hold_loops = (ARM_HOLD_MS * LOOP_HZ) / 1000U;

    if (armed)
    {
        if (error > TILT_CUTOFF_DEG)
        {
            armed = 0; steady_count = 0;
            PID_Reset(&pid);
            Motor_Stop();
        }
        else
        {
            output = PID_Update(&pid, setpoint, tilt.angle, tilt.rate, DT);
            Motor_SetBoth(output);
        }
    }
    else
    {
        Motor_Stop();
        if (error < ARM_ANGLE_DEG && fabsf(tilt.rate) < ARM_RATE_DPS)
        {
            if (++steady_count >= arm_hold_loops)
            {
                PID_Reset(&pid);
                armed = 1; steady_count = 0;
            }
        }
        else
        {
            steady_count = 0;
        }
    }
    driving = armed;

#else

    /* Simple mode: the controller just runs. The only guard is the fall
       cutoff, which stops the wheels once the robot is on its side. */
    if (error > TILT_CUTOFF_DEG)
    {
        PID_Reset(&pid);
        Motor_Stop();

        /* After a fall, forget the driving command, so the robot does not
           shoot off the moment it is stood back up. */
        drive_lean_target = 0.0f;
        drive_turn_target = 0.0f;
        drive_lean = 0.0f;
        drive_turn = 0.0f;
        speed_loop_reset();
    }
    else
    {
        /* 2. Ease the driving command in, then shift the balance target by
              the lean. With the speed loop on, the speed loop chooses the
              lean so the robot holds a steady speed (or stands still). */
        /* Lean in gently, but take it back out faster (also when the target
           is on the other side of zero, i.e. braking). */
        float lean_rate = (fabsf(drive_lean_target) < fabsf(drive_lean) ||
                           drive_lean_target * drive_lean < 0.0f)
                          ? DRIVE_STOP_RAMP : DRIVE_LEAN_RAMP;
        drive_lean = ramp_towards(drive_lean, drive_lean_target,
                                  lean_rate * DT);
        drive_turn = ramp_towards(drive_turn, drive_turn_target,
                                  DRIVE_TURN_RAMP * DT);
        float target = setpoint + DRIVE_DIR_SIGN * drive_lean;
        float v_meas = speed_measure();
        if (speed_mode != 0U)
        {
            speed_lean = speed_loop_step(v_meas);
            target += speed_lean;
        }
        else
        {
            speed_lean = 0.0f;
            speed_int  = 0.0f;
        }

        /* 3. The controller uses the filtered angle as its feedback and the
              gyroscope rate for its derivative term. */
        /* Soft deadband on the angle error: the first ANGLE_DEADBAND_DEG of
           error is ignored by the P term, so tiny wobbles around the setpoint
           do not make the motors twitch. It is continuous (no jump at the
           edge), and the D term still sees the full gyro rate, so real
           movement is still damped. */
        float e  = tilt.angle - target;
        float eb = 0.0f;
        if (e >  ANGLE_DEADBAND_DEG) eb = e - ANGLE_DEADBAND_DEG;
        if (e < -ANGLE_DEADBAND_DEG) eb = e + ANGLE_DEADBAND_DEG;
        output = PID_Update(&pid, target, target + eb, tilt.rate, DT);
        last_output = output;

#if SETPOINT_AUTOTRIM
        /* Self-adjusting setpoint. Measured on this robot: when the setpoint
           is off, the motors push one way on average (-4.5 % at -4.9 deg,
           +4.1 % at -4.4 deg). So the average push says which way to move
           the setpoint, and by how much: nudge it slowly until the average
           push is zero. Only while upright and not at full power, so a fall
           or a hand catching it does not teach it the wrong thing. */
        {
            static float push_avg = 0.0f;
            push_avg += (output - push_avg) * (DT / TRIM_AVG_S);
            if (fabsf(tilt.angle - setpoint) < TRIM_MAX_ERR_DEG &&
                fabsf(output) < 95.0f &&
                drive_lean_target == 0.0f && drive_lean == 0.0f &&
                drive_turn_target == 0.0f && drive_turn == 0.0f)
            {
                float sp = setpoint - TRIM_RATE * push_avg * DT;
                if (sp > SETPOINT_FIXED_DEG + TRIM_LIMIT_DEG) sp = SETPOINT_FIXED_DEG + TRIM_LIMIT_DEG;
                if (sp < SETPOINT_FIXED_DEG - TRIM_LIMIT_DEG) sp = SETPOINT_FIXED_DEG - TRIM_LIMIT_DEG;
                setpoint = sp;
            }
        }
#endif

        /* 4. Same output to both wheels keeps it upright; the turn is added
              to one wheel and taken from the other. */
        /* Direct wheel push while driving: friction and the cables hold a
           gently leaning robot in place, so add a push to the wheels on top
           of the balance output, scaled with the eased-in lean so it starts
           and stops smoothly. Sign (measured): moving towards a forward (+)
           lean needs a NEGATIVE motor command. */
        float push = 0.0f;
        if (DRIVE_LEAN_DEG > 0.0f)
        {
            push = -drive_push_pct * (drive_lean / DRIVE_LEAN_DEG) * DRIVE_DIR_SIGN;
        }
        drive_motors(output + push, DRIVE_TURN_SIGN * drive_turn);
        driving = 1;

        /* Average angle while standing still. Over a few seconds the robot
           can only stay up by hovering around its true balance point, so
           this average IS that point, however well it was held at start-up.
           Not updated while driving, because then it leans on purpose. */
        if (drive_lean_target == 0.0f && drive_turn_target == 0.0f
            && drive_lean == 0.0f && drive_turn == 0.0f
            && speed_target == 0.0f && speed_ramped == 0.0f)
        {
            s_bal += (tilt.angle - s_bal) * (DT / BAL_AVG_SECONDS);
        }
    }

#endif

    /* Only simple mode drives; this keeps the other modes warning-free */
    (void)ramp_towards; (void)drive_motors; (void)drive_lean; (void)drive_turn;
    (void)speed_loop_step; (void)speed_loop_reset;
    s_speed = -speed_est;          /* forward speed, % */
    s_lean  = speed_lean;

    s_armed = driving;
    arm_led(driving);

    s_acc_angle  = tilt.acc_angle;
    s_gyro_angle = tilt.gyro_angle;
    s_angle      = tilt.angle;
    s_rate       = tilt.rate;
    s_output     = output;

#if PRINT_ENABLED
    if (++print_count >= PRINT_EVERY)
    {
        print_count  = 0;
        s_print_flag = 1;
    }
#else
    (void)print_count;
#endif
}

uint8_t Balance_IsArmed(void)
{
    return s_armed;
}

uint8_t Balance_PrintDue(void)
{
    if (s_print_flag)
    {
        s_print_flag = 0;
        return 1;
    }
    return 0;
}

void Balance_Print(void)
{
#if !PRINT_ENABLED
    return;      /* output switched off in config.h */
#else
    /* Copy the shared values with interrupts off, so the ISR cannot update
       them halfway through and leave us printing a mismatched set. */
    __disable_irq();
    float acc_angle  = s_acc_angle;
    float gyro_angle = s_gyro_angle;
    float angle      = s_angle;
    float rate       = s_rate;
    float output     = s_output;
    uint8_t armed    = s_armed;
    float bal        = s_bal;
    float speed      = s_speed;
    float lean       = s_lean;
    __enable_irq();

    /* Some output formats do not use every value; this keeps the compiler
       quiet without changing what is printed. */
    (void)acc_angle; (void)gyro_angle; (void)angle;
    (void)rate; (void)output; (void)armed; (void)bal; (void)speed; (void)lean;

#if AXIS_TEST
    uprintf("Acc %c=%6.2f g  Acc %c=%6.2f g  Gyro %c=%7.1f dps\r\n",
            IMU_AxisName(ACC_FWD_AXIS), ACC_FWD_SIGN * imu.acc_g[ACC_FWD_AXIS],
            IMU_AxisName(ACC_UP_AXIS),  ACC_UP_SIGN  * imu.acc_g[ACC_UP_AXIS],
            IMU_AxisName(GYRO_AXIS),    rate);
#elif PLOT_MODE == 1
    uprintf("%.2f,%.2f,%.2f\r\n", acc_angle, gyro_angle, angle);
#elif PLOT_MODE == 2
    uprintf("%.2f,%.2f,%.2f,%.2f,%u\r\n",
            acc_angle, gyro_angle, angle, output, (unsigned)armed);
#else
    uprintf("acc=%.2f gyro=%.2f filt=%.2f rate=%.1f pid=%.1f arm=%u bal=%.2f sp=%.2f kp=%.2f kd=%.3f hz=%lu spd=%.1f lean=%.2f mode=%u\r\n",
            acc_angle, gyro_angle, angle, rate, output, (unsigned)armed,
            bal, setpoint, pid.kp, pid.kd, (unsigned long)Motor_PwmHz(),
            speed, lean, (unsigned)speed_mode);
    (void)speed; (void)lean;
#if QTR_ENABLED
    static uint8_t qtr_div = 0;
    if (++qtr_div >= 2)
    {
        qtr_div = 0;
        uint16_t q[QTR_COUNT];
        Qtr_ReadAll(q);
        uprintf("q1=%u q2=%u q3=%u q4=%u q5=%u q6=%u q7=%u q8=%u\r\n",
                q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7]);
    }
#endif
#endif
#endif
}