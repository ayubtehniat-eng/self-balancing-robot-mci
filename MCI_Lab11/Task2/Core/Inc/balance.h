/**
  ******************************************************************************
  * @file    balance.h
  * @brief   The balance controller: ties the IMU, the filter, the PID and the
  *          motors into one fixed-rate control loop.
  ******************************************************************************
  */
#ifndef BALANCE_H
#define BALANCE_H

#include "main.h"

/* Bring up the sensors, calibrate them, measure the balance angle and arm
   the motors. Call once, before the control timer is started. */
void Balance_Init(I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi,
                  TIM_HandleTypeDef *htim_right, TIM_HandleTypeDef *htim_left);

/* One control step: read, filter, control, drive. Called from the timer ISR
   every DT seconds, so it contains no printing and no delays. */
void Balance_Step(void);

/* Set the driving command. lean_deg shifts the balance target to move
   forward (+) or backward (-); turn_pct adds to one wheel and subtracts from
   the other. Both are ramped in smoothly by the control loop. Safe to call
   from the main loop. Passing 0, 0 stops and just balances. */
void Balance_SetDrive(float lean_deg, float turn_pct);

/* Extra wheel push while driving forward, in % at full lean (default
   DRIVE_PUSH_PCT). Line following sets its own, stronger value. */
void  Balance_SetPush(float pct);
float Balance_GetPush(void);

/* Set the speed the speed loop should hold, in percent of motor power:
   positive is forward, 0 is stand still. Ramped in by the control loop.
   Only used with SPEED_LOOP 1. Safe to call from the main loop. */
void Balance_SetSpeed(float speed_pct);

/* True while the controller is armed and driving the motors. It arms itself
   once the robot has been held close to upright and steady, and disarms when
   the robot falls past the cutoff. */
uint8_t Balance_IsArmed(void);

/* True when the ISR has produced a fresh set of values worth printing.
   Reading it clears the flag. */
uint8_t Balance_PrintDue(void);

/* Send the latest values to the terminal. Called from the main loop only. */
void Balance_Print(void);

/* Live tuning from the keyboard. Safe to call from the main loop. */
void  Balance_SetSetpoint(float deg);
float Balance_GetSetpoint(void);
float Balance_GetAngle(void);     /* filtered angle right now            */
float Balance_GetBal(void);       /* average angle while balancing       */
float Balance_GetKp(void);
float Balance_GetKd(void);
void  Balance_SetGains(float kp, float kd);

/* Speed loop mode, live: 0 = fixed lean, 1 = PI, 2 = PID */
void    Balance_SetSpeedMode(uint8_t m);
uint8_t Balance_GetSpeedMode(void);

#endif /* BALANCE_H */