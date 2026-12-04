/**
  ******************************************************************************
  * @file    linefollow.h
  * @brief   Line following with the QTR-8A, started by the blue USER button.
  *
  * Press the button while the robot balances: it searches for the line for
  * LINE_SEARCH_MS, then follows it. Every LINE_PERIOD_MS the 8 sensors are
  * read, the line position (-1 .. +1) gives the steering (PD), and a small
  * forward lean drives the robot. If the line is gone for LINE_LOST_MS it
  * brakes and goes back to plain balancing. Press again to stop.
  ******************************************************************************
  */
#ifndef LINEFOLLOW_H
#define LINEFOLLOW_H

#include "main.h"

void    Line_Init(void);   /* print the help line, LED off               */
void    Line_Poll(void);   /* call every main-loop pass; never blocks     */
uint8_t Line_IsOn(void);   /* 1 while following the line                  */

#endif /* LINEFOLLOW_H */
