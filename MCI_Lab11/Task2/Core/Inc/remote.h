/**
  ******************************************************************************
  * @file    remote.h
  * @brief   Keyboard driving over the UART.
  *
  * Keys typed in a terminal (screen) on the laptop arrive on USART1 through
  * the USB-serial module and are turned into driving commands:
  *
  *     w forward    s backward    a left    d right    space / x stop
  *
  * Later the line sensor replaces the keyboard as the source of the turn.
  ******************************************************************************
  */
#ifndef REMOTE_H
#define REMOTE_H

#include "main.h"

/* Remember which UART the keys arrive on */
void Remote_Init(UART_HandleTypeDef *huart);

/* Check for a key and act on it. Call from the main loop; never waits. */
void Remote_Poll(void);

#endif /* REMOTE_H */
