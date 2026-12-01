/**
  ******************************************************************************
  * @file    config.h
  * @brief   Every tunable number for Lab 11 lives here, and nowhere else.
  *
  * Keeping the constants in one header means the control loop, the filter and
  * the motor driver can never disagree about dt, and tuning is a one-file edit.
  ******************************************************************************
  */
#ifndef CONFIG_H
#define CONFIG_H

/* ===================== Control loop timing =============================== */
/* TIM6 fires the control loop at this rate. DT is derived from it, so the
   filter and the PID can never be given different sampling intervals.        */
#define LOOP_HZ             100U
#define DT                  (1.0f / (float)LOOP_HZ)   /* 0.01 s              */
#define PRINT_EVERY         5U      /* print every 5th loop -> 20 Hz         */

/* ===================== Complementary filter ============================== */
#define FILTER_ALPHA        0.98f   /* weight given to the gyroscope         */
#define RAD_TO_DEG          57.2958f

/* ===================== Sensor axes =======================================
   The board was calibrated in Task 1 lying flat with its face UP. For Task 2
   it is mounted on the robot flipped 180 degrees, because the long pins are
   on the underside. A 180 degree flip about the X axis reverses two of the
   three axes and leaves the third alone:

       X  (forward)  unchanged    ->  ACC_FWD_SIGN  +1
       Y  (tilt axis) REVERSED    ->  GYRO_SIGN     -1
       Z  (up)        REVERSED    ->  ACC_UP_SIGN   -1

   The gyroscope sign matters more than it looks. The complementary filter
   adds rate * dt to its own estimate, so a reversed rate pushes the angle
   the wrong way and fights the accelerometer instead of leading it. The D
   term then becomes positive feedback rather than damping, which is why
   raising KD made the robot worse rather than steadier.

   To check on the robot: set PLOT_MODE 0, tilt it, and watch the acc and
   gyro columns. They must move the SAME direction. If they move opposite
   ways, flip GYRO_SIGN.                                                     */
#define GYRO_AXIS           1       /* 0 = X, 1 = Y, 2 = Z                   */
#define GYRO_SIGN          -1.0f    /* -1: tilt axis reversed by the flip     */
#define ACC_FWD_AXIS        0       /* gains gravity as the robot leans      */
#define ACC_FWD_SIGN        1.0f    /* +1: forward axis unaffected by the flip*/
#define ACC_UP_AXIS         2       /* reads about 1 g when upright          */
#define ACC_UP_SIGN        -1.0f    /* -1: up axis reversed by the flip       */

/* ===================== Start-up calibration ==============================
   Sensor offsets are measured by averaging while the robot is held still,
   then the balance angle is measured the same way.                          */
#define CAL_SAMPLES         200
#define CAL_DELAY_MS        5U
#define SETPOINT_SETTLE     100     /* 1 s for the filter to converge first  */
#define SETPOINT_SAMPLES    200     /* 2 s of averaging                      */
#define SETPOINT_DELAY_MS   10U

/* Start-up calibration mode. CAL_ACCEL 1 and USE_FIXED_SETPOINT 0 is the
   original behaviour that balanced: hold the robot upright and still during
   start-up, and that hold becomes the balance point.

   Optional, not yet confirmed on the robot: a fixed balance point, so the
   hold stops mattering. It needs CAL_ACCEL 0, and that only works if the
   accelerometer's up-axis sign is right (with CAL_ACCEL 0, an upright robot
   must print acc and filt near 0, not near +/-180). If it is:
     1. CAL_ACCEL 0, USE_FIXED_SETPOINT 0, flash, get it balancing.
     2. Let it stand 10 s or more without pressing the button, cables slack,
        and read the bal= value at the end of each terminal line.
     3. Put it in SETPOINT_FIXED_DEG, set USE_FIXED_SETPOINT 1, flash.

   bal= is printed in every mode: the robot's average angle while standing,
   which is its true balance point. In the original mode it also shows how
   far off the start-up hold was: bal= well away from the Setpoint printed at
   start-up means the hold was off and the robot will drift.               */
#define CAL_ACCEL           1       /* 1 = zero accel at start-up (as before)*/
#define USE_FIXED_SETPOINT  0       /* 1 = use SETPOINT_FIXED_DEG below      */
#define SETPOINT_FIXED_DEG  0.0f    /* the bal= value from step 2            */
#define BAL_AVG_SECONDS     5.0f    /* how many seconds bal= averages over   */


/* ===================== PID controller ====================================
   Output is a signed percentage of full motor power, -100 to +100.

   These values are derived from a working robot on the same kit. That code
   expressed its gains in raw PWM counts with full scale at 650 out of 999,
   so every gain there must be multiplied by 100/650 to mean the same thing
   here:  Kp 14 -> 2.15,  Kd 1.0 -> 0.154,  I limit 40 -> 6.2.
   Expressed as behaviour, Kp reaches full output at about 46 degrees of lean
   rather than 12, which is far gentler than it first looks.                 */
#define PID_KP              8.0f    /* full output at about 12 deg of lean   */
#define PID_KI              0.0f    /* angle loop is PD; the I lives in the speed loop below */
/* Keep Kd in proportion to Kp. The working robot's own note says to hold
   KD = KP / 14, and that ratio is unit-free so it carries straight across:
      Kp  6 -> Kd 0.43      Kp 10 -> Kd 0.71
      Kp  8 -> Kd 0.57      Kp 12 -> Kd 0.86
   Raising Kp alone makes the robot stiff and prone to overshoot, because the
   damping no longer matches the push. Move them together.                   */
#define PID_KD              0.57f   /* = PID_KP / 14                         */
/* Low-pass on the rate used by the D term. 1.0 means no filtering.
   Filtering was tried (0.3) to reduce the small jitter, but it weakened and
   delayed the damping, and the robot swung in big slow rocks until it fell.
   The unfiltered rate balances well, so it stays at 1.0. A little jitter is
   the price of strong, fast damping.                                         */
#define PID_D_LPF_ALPHA     1.0f
#define PID_INTEGRAL_LIMIT  6.0f    /* anti-windup clamp on the running sum  */
#define PID_OUTPUT_LIMIT    100.0f  /* the PWM cannot exceed 100 % duty      */
#define PID_I_DEADBAND      1.0f    /* within this error, bleed the sum away */
#define PID_I_DECAY         0.98f   /* 2 % per step: about a 0.5 s decay     */

/* ===================== Motors ============================================ */
#define MOTORS_ENABLED      1       /* 0 = run the controller with motors off */
/* The working robot never drives past 65 % duty. Capping it costs a little
   authority at extreme angles but stops the robot throwing itself across the
   bench on the first correction, which is most of what made ours violent.   */
#define MOTOR_MAX_DUTY      100.0f
/* Friction compensation: a motor does not turn at all below a certain duty,
   its dead zone. The floor is added on top of the demand rather than
   replacing it, which keeps the response continuous through zero.

   Each motor gets its own floor, because no two motors have the same
   friction. If one wheel starts later than the other, every small correction
   turns the robot and the weaker side lags behind. Measure both with
   MOTOR_TEST_MODE 2 (below) and put each motor's starting duty here.        */
#define MOTOR_MIN_DUTY_R    14.0f   /* right motor's starting duty, percent  */
#define MOTOR_MIN_DUTY_L    14.0f   /* left motor's starting duty, percent   */
/* The working robot has no slew limiting at all. 200 effectively disables it,
   because every unit of slew limiting is phase lag and phase lag is what
   makes a balancing loop oscillate.                                         */
#define MOTOR_SLEW_PER_STEP 200.0f
#define MOTOR_R_SIGN        1.0f    /* flip to -1.0f if a wheel runs backwards */
#define MOTOR_L_SIGN        1.0f

/* ===================== Motor test mode ===================================
   Set this to 1 to take the controller out of the picture completely. The
   sensors are still read and printed, but the motors are simply driven one
   way for a couple of seconds, then the other, over and over.

   This answers one question: do the motors work at all? If the wheels do not
   turn in this mode, the fault is wiring, power or the driver, and no gain
   value will ever help. Set it back to 0 once they do.                      */
#define MOTOR_TEST_MODE     0
#define MOTOR_TEST_DUTY     40.0f   /* percent duty used in the test         */
#define MOTOR_TEST_SECONDS  2U      /* seconds each way                      */

/* MOTOR_TEST_MODE 2 measures each motor's dead zone, with no terminal needed.
   Both motors are driven forward with NO friction compensation, and the duty
   climbs by MOTOR_RAMP_STEP every second, starting from 0 %. LED LD6 changes
   state once a second, so count the blinks (or film it on a phone):

       wheel starts on the 7th second  ->  7 x 2 % = 14 %  starting duty

   Hold the robot with both wheels in the air while it runs.                 */
#define MOTOR_RAMP_STEP     2.0f    /* percent added every second            */
#define MOTOR_RAMP_MAX      60.0f   /* stop climbing here                    */

/* ===================== Arming and safety =================================
   With ARMING_ENABLED 0 the controller simply runs: the motors respond to
   tilt from the moment start-up finishes. Simple, and what you want while
   getting the thing working.

   Set it to 1 and the motors stay off until the robot has been held within
   ARM_ANGLE_DEG of the balance point, turning slower than ARM_RATE_DPS, for
   ARM_HOLD_MS. That stops the wheels thrashing while the robot is carried to
   the floor, which is convenient later but gets in the way while debugging.

   TILT_CUTOFF_DEG applies either way: past that lean the robot is lying on
   its side, so the motors stop rather than skidding it across the floor.     */
#define ARMING_ENABLED      0
#define ARM_ANGLE_DEG       10.0f
#define ARM_RATE_DPS        40.0f
#define ARM_HOLD_MS         400U
#define TILT_CUTOFF_DEG     55.0f

/* A board LED mirrors the state, so the robot can be read from across the
   room with no terminal: lit means armed and driving.                        */
#define ARM_LED_ENABLED     1

/* ===================== Driving ===========================================
   The robot moves while balancing. Press the blue USER button to run the
   drive demo (forward, stop, backward, stop, left, right). With the USB
   module plugged in and REMOTE_UART_ENABLED 1 the keyboard works too:

       w  forward      s  backward      a  turn left      d  turn right
       space or x  stop (stand still, keep balancing)

   Forward and backward work by shifting the balance target a little. With
   Ki = 0 the robot settles upright again and the leftover output becomes a
   steady wheel speed, so a small lean gives a steady crawl, not a run-away.
   Turning adds power to one wheel and takes the same from the other, so the
   average, which is what keeps it upright, does not change.

   Changes are ramped in gently, because a sudden jump in the target would
   kick the P term and make the robot lurch.                                  */
#define DRIVE_LEAN_DEG      2.0f    /* target shift; bigger = faster          */
#define DRIVE_TURN_PCT      20.0f   /* wheel difference when turning          */
#define DRIVE_LEAN_RAMP     2.0f    /* deg/s: full lean reached in 1 s        */
#define DRIVE_TURN_RAMP     40.0f   /* %/s: full turn reached in ~0.6 s       */

/* Button demo: forward, stop, backward, stop. Each leg must be clearly
   longer than the ramp, or the robot spends the whole leg speeding up and
   barely moves.                                                             */
#define DEMO_MOVE_MS        3000U   /* each forward / backward leg            */
#define DEMO_PAUSE_MS       2000U   /* standing still between legs            */
#define DEMO_TURN_MS        2000U   /* unused by the demo (keyboard only)     */
#define DRIVE_DIR_SIGN      1.0f    /* flip to -1.0f if w drives it backwards */
#define DRIVE_TURN_SIGN     1.0f    /* flip to -1.0f if a turns it right      */

/* ===================== Speed loop (no encoders) ==========================
   The balance loop above keeps the robot upright. This slower loop sits on
   top and decides how far to lean, so the robot holds a steady speed instead
   of creeping, speeding up, or tipping over while it drives.

   Speed is estimated without encoders: a DC motor's speed settles in
   proportion to the power it is given, so the motor command averaged over
   about a second (SPEED_FILTER_S) is a measure of speed. Units are percent
   of motor power.

       lean = SPEED_KP * (target - speed) + SPEED_KI * (sum of that error)

   Too slow -> lean forward a little more. Too fast -> lean back. The I term
   removes what is left over, so the speed settles exactly on the target and
   stays there for as long as the robot drives. With a target of 0 the same
   loop stops the slow drift while standing, which also cancels most of a
   slightly-off start-up hold.

   Blue button: drive forward at SPEED_FWD_PCT. Press again: stop.
   Set SPEED_LOOP 0 to go back to the plain balance + lean demo.             */
#define SPEED_LOOP          1
#define SPEED_FWD_PCT       15.0f   /* forward speed, percent of motor power */
#define SPEED_RAMP          10.0f   /* percent per second: gentle start/stop */
#define SPEED_FILTER_S      1.0f    /* seconds of averaging for the estimate */
#define SPEED_KP            0.06f   /* degrees of lean per percent of error  */
#define SPEED_KI            0.03f   /* degrees per (percent x second)        */
#define SPEED_LEAN_MAX      4.0f    /* never lean more than this, degrees    */

/* ===================== Terminal output ===================================
   Set PRINT_ENABLED to 0 to switch all serial output off. Note that this does
   NOT speed up the control loop: printing happens in the main loop and the
   TIM6 interrupt preempts it, so the loop still runs every 10 ms either way.
   The lab also requires the angles to be transmitted in real time, so turn it
   back on before the demo.                                                   */
#define PRINT_ENABLED       1
/* 0 = readable text, 1 = CSV "acc,gyro,filtered", 2 = CSV plus the PID output */
#define PLOT_MODE           0
#define AXIS_TEST           0       /* 1 = print raw axes instead of angles   */

#endif /* CONFIG_H */