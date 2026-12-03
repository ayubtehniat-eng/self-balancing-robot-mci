/**
  ******************************************************************************
  * @file    linefollow.h
  * @brief   Line following with the QTR-8A while balancing.
  *
  * Every LINE_PERIOD_MS the 8 sensors are read, each one is black or white
  * (QTR_BLACK_FROM), and the black ones give a line position from -1 (under
  * sensor 1) to +1 (under sensor 8). The robot drives forward with the normal
  * drive lean + push and turns in proportion to the position (PD), so the
  * line moves back under the middle. If no sensor sees black for
  * LINE_LOST_MS, driving stops and the robot just balances.
  *
  * Key f toggles line following on and off.
  ******************************************************************************
  */
#ifndef LINEFOLLOW_H
#define LINEFOLLOW_H

#include "main.h"

void    Line_Toggle(void);       /* f key */
uint8_t Line_IsOn(void);
void    Line_Stop(const char *why);
void    Line_AdjustPush(float delta);   /* n / N keys */

/* Call from the main loop; never waits */
void    Line_Poll(void);

#endif /* LINEFOLLOW_H */
