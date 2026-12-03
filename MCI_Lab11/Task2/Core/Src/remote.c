/**
  ******************************************************************************
  * @file    remote.c
  * @brief   Driving commands: the blue USER button demo, and the keyboard.
  *
  * Everything here runs in the main loop and only calls Balance_SetDrive().
  * The balance loop itself stays in the timer interrupt and is untouched.
  ******************************************************************************
  */
#include "remote.h"
#include "balance.h"
#include "config.h"
#include "uart_print.h"
#include "motor.h"
#include "linefollow.h"

/* Defaults, used when config.h does not set these. That way this file can be
   dropped in on its own without touching config.h. */
#ifndef REMOTE_UART_ENABLED
#define REMOTE_UART_ENABLED 0       /* keyboard off: no USB module needed    */
#endif
#ifndef DRIVE_ENABLED
#define DRIVE_ENABLED       1
#endif
#ifndef DEMO_MOVE_MS
#define DEMO_MOVE_MS        2000U   /* each forward / backward leg           */
#endif
#ifndef DEMO_PAUSE_MS
#define DEMO_PAUSE_MS       2000U   /* standing still between legs           */
#endif
#ifndef DEMO_TURN_MS
#define DEMO_TURN_MS        1500U   /* each turn                             */
#endif

static UART_HandleTypeDef *uart = NULL;

/* ----------------------------- Button demo -------------------------------- */

typedef struct
{
    float       lean;      /* balance target shift, degrees */
    float       turn;      /* wheel difference, percent     */
    uint32_t    ms;        /* how long this step lasts      */
    const char *name;
} DemoStep_t;

/* Motion test: one press = forward, stop, backward, stop, then it just
   keeps balancing. */
static const DemoStep_t demo[] =
{
    { +DRIVE_LEAN_DEG, 0.0f, DEMO_MOVE_MS,  "forward"  },
    { 0.0f,            0.0f, DEMO_PAUSE_MS, "stop"     },
    { -DRIVE_LEAN_DEG, 0.0f, DEMO_MOVE_MS,  "backward" },
    { 0.0f,            0.0f, DEMO_PAUSE_MS, "stop"     },
};
#define DEMO_STEPS  (sizeof(demo) / sizeof(demo[0]))

static uint8_t  demo_running = 0;
static uint32_t demo_index   = 0;
static uint32_t demo_start   = 0;     /* HAL_GetTick() when the step began */

static void demo_led(uint8_t on)
{
    /* LD3 (red) is lit while the routine runs, so a press is easy to see */
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void demo_stop(const char *why)
{
    demo_running = 0;
    Balance_SetDrive(0.0f, 0.0f);
    Balance_SetSpeed(0.0f);
    demo_led(0);
    uprintf("Demo %s\r\n", why);
}

static void demo_begin_step(void)
{
    demo_start = HAL_GetTick();
    if (Balance_GetSpeedMode() == 0U)
    {
        Balance_SetDrive(demo[demo_index].lean, demo[demo_index].turn);
    }
    else
    {
        float dir = (demo[demo_index].lean > 0.0f) ? 1.0f : (demo[demo_index].lean < 0.0f) ? -1.0f : 0.0f;
        Balance_SetDrive(0.0f, demo[demo_index].turn);
        Balance_SetSpeed(dir * SPEED_FWD_PCT);
    }
    uprintf("> %s\r\n", demo[demo_index].name);
}

/* True once per press. The button reads 1 while held; a press only counts
   after it has been released for a while, which also ignores contact bounce. */
static uint8_t button_pressed(void)
{
    static uint8_t  was_down = 0;
    static uint32_t last_change = 0;

    uint8_t down = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET);
    uint32_t now = HAL_GetTick();

    if (down != was_down && (now - last_change) > 50U)
    {
        was_down = down;
        last_change = now;
        return down;           /* report the press, not the release */
    }
    return 0;
}

#if SPEED_LOOP
/* Speed-loop version: one press drives forward at a steady speed for as long
   as it is left running; the next press stops it (it then stands balancing).
   If the robot falls, driving is cancelled. */
static void demo_poll(void)
{
    (void)demo_stop; (void)demo_begin_step;   /* used only by the timed demo */

    if (button_pressed())
    {
        if (demo_running)
        {
            demo_running = 0;
            Balance_SetSpeed(0.0f);
            demo_led(0);
            uprintf("> stop\r\n");
        }
        else
        {
            demo_running = 1;
            Balance_SetSpeed(DRIVE_DIR_SIGN * SPEED_FWD_PCT);
            demo_led(1);
            uprintf("> forward\r\n");
        }
    }

    if (demo_running && !Balance_IsArmed())
    {
        demo_running = 0;
        Balance_SetSpeed(0.0f);
        demo_led(0);
        uprintf("Drive stopped: robot fell\r\n");
    }
}
#else
static void demo_poll(void)
{
    if (button_pressed())
    {
        if (demo_running)
        {
            demo_stop("stopped by button");
        }
        else
        {
            demo_running = 1;
            demo_index = 0;
            demo_led(1);
            uprintf("Demo start\r\n");
            demo_begin_step();
        }
    }

    if (!demo_running)
    {
        return;
    }

    /* If the robot has fallen, abandon the routine, so it does not drive off
       the moment it is stood back up. */
    if (!Balance_IsArmed())
    {
        demo_stop("stopped: robot fell");
        return;
    }

    if (HAL_GetTick() - demo_start >= demo[demo_index].ms)
    {
        demo_index++;
        if (demo_index >= DEMO_STEPS)
        {
            demo_stop("finished");
        }
        else
        {
            demo_begin_step();
        }
    }
}
#endif /* SPEED_LOOP */

/* ------------------------------- Keyboard --------------------------------- */

static void keyboard_poll(void)
{
#if REMOTE_UART_ENABLED
    if (uart == NULL)
    {
        return;
    }

    /* If bytes arrived faster than we read them, the UART sets an overrun
       flag and stops receiving until it is cleared. */
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_ORE))
    {
        __HAL_UART_CLEAR_OREFLAG(uart);
    }

    if (!__HAL_UART_GET_FLAG(uart, UART_FLAG_RXNE))
    {
        return;
    }

    /* A byte with a framing or noise error is noise (for example from a
       loose or unplugged adapter), not a key: read it and drop it. */
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_FE) || __HAL_UART_GET_FLAG(uart, UART_FLAG_NE))
    {
        (void)uart->Instance->RDR;
        __HAL_UART_CLEAR_FEFLAG(uart);
        __HAL_UART_CLEAR_NEFLAG(uart);
        return;
    }

    char key = (char)(uart->Instance->RDR & 0xFFU);

    float sp = Balance_GetSetpoint();
    float kp = Balance_GetKp();
    float kd = Balance_GetKd();

    switch (key)
    {
        /* ---- speed loop mode: v cycles fixed lean -> PI -> PID ---- */
        case 'v': case 'V':
        {
            uint8_t m = (uint8_t)((Balance_GetSpeedMode() + 1U) % 3U);
            Balance_SetDrive(0.0f, 0.0f);
            Balance_SetSpeed(0.0f);
            Balance_SetSpeedMode(m);
            uprintf("> speed mode %u (%s)\r\n", (unsigned)m, m == 0U ? "fixed lean" : m == 1U ? "PI" : "PID");
            return;
        }
        /* ---- line following on/off ---- */
        case 'f': case 'F': Line_Toggle(); return;
        case 'n': Line_AdjustPush(-2.0f); return;
        case 'N': Line_AdjustPush(+2.0f); return;
        /* ---- live PWM frequency: 1..6 ---- */
        case '1': Motor_SetPwmPrescaler(47); uprintf("> pwm %lu Hz\r\n", (unsigned long)Motor_PwmHz()); return;
        case '2': Motor_SetPwmPrescaler(23); uprintf("> pwm %lu Hz\r\n", (unsigned long)Motor_PwmHz()); return;
        case '3': Motor_SetPwmPrescaler(9);  uprintf("> pwm %lu Hz\r\n", (unsigned long)Motor_PwmHz()); return;
        case '4': Motor_SetPwmPrescaler(4);  uprintf("> pwm %lu Hz\r\n", (unsigned long)Motor_PwmHz()); return;
        case '5': Motor_SetPwmPrescaler(2);  uprintf("> pwm %lu Hz\r\n", (unsigned long)Motor_PwmHz()); return;
        case '6': Motor_SetPwmPrescaler(1);  uprintf("> pwm %lu Hz\r\n", (unsigned long)Motor_PwmHz()); return;
        /* ---- live tuning ---- */
        case ']': Balance_SetSetpoint(sp + 0.1f); break;
        case '[': Balance_SetSetpoint(sp - 0.1f); break;
        case '}': Balance_SetSetpoint(sp + 0.5f); break;
        case '{': Balance_SetSetpoint(sp - 0.5f); break;
        case 'h': Balance_SetSetpoint(Balance_GetAngle()); break;
        case 'b': Balance_SetSetpoint(Balance_GetBal());   break;
        case 'P': Balance_SetGains(kp + 0.5f,  kd);         break;
        case 'p': Balance_SetGains(kp - 0.5f,  kd);         break;
        case 'D': Balance_SetGains(kp, kd + 0.02f);         break;
        case 'd': Balance_SetGains(kp, kd - 0.02f);         break;
        case '?':
            uprintf("# paste into config.h:\r\n");
            uprintf("#define SETPOINT_FIXED_DEG  %.2ff\r\n", Balance_GetSetpoint());
            uprintf("#define PID_KP              %.2ff\r\n", Balance_GetKp());
            uprintf("#define PID_KD              %.3ff\r\n", Balance_GetKd());
            return;
        default: break;
    }
    if (key == ']' || key == '[' || key == '}' || key == '{' || key == 'h' ||
        key == 'b' || key == 'P' || key == 'p' || key == 'D' || key == 'd')
    {
        uprintf("> sp=%.2f kp=%.2f kd=%.3f\r\n",
                Balance_GetSetpoint(), Balance_GetKp(), Balance_GetKd());
        return;
    }

#if DRIVE_ENABLED
    switch (key)
    {
        case 'w': case 'W':
            Line_Stop("drive key");
            if (Balance_GetSpeedMode() == 0U) Balance_SetDrive(+DRIVE_LEAN_DEG, 0.0f);
            else { Balance_SetDrive(0.0f, 0.0f); Balance_SetSpeed(+DRIVE_DIR_SIGN * SPEED_FWD_PCT); }
            uprintf("> forward\r\n");  break;
        case 's': case 'S':
            Line_Stop("drive key");
            if (Balance_GetSpeedMode() == 0U) Balance_SetDrive(-DRIVE_LEAN_DEG, 0.0f);
            else { Balance_SetDrive(0.0f, 0.0f); Balance_SetSpeed(-DRIVE_DIR_SIGN * SPEED_FWD_PCT); }
            uprintf("> backward\r\n"); break;
        case 'a': case 'A':
            Balance_SetDrive(0.0f, +DRIVE_TURN_PCT);  uprintf("> left\r\n");     break;
        case 'r': case 'R':
            Balance_SetDrive(0.0f, -DRIVE_TURN_PCT);  uprintf("> right\r\n");    break;
        case ' ': case 'x': case 'X':
            Line_Stop("drive key");
            Balance_SetDrive(0.0f, 0.0f);
            Balance_SetSpeed(0.0f);                   uprintf("> stop\r\n");     break;
        default:
            break;    /* any other key is ignored */
    }
#endif /* DRIVE_ENABLED */
#endif /* REMOTE_UART_ENABLED */
}

/* -------------------------------- Public ---------------------------------- */

void Remote_Init(UART_HandleTypeDef *huart)
{
    uart = huart;
    demo_led(0);

    /* Pull-up on the receive pin (PC5, USART1 RX). Without it the pin floats
       when the USB-serial adapter is unplugged, and noise on it is read as
       random key presses (stop, setpoint, gains). Done here rather than in
       the CubeMX code so a regenerate cannot undo it. */
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3UL << (5U * 2U))) | (1UL << (5U * 2U));
#if !DRIVE_ENABLED
    uprintf("Balancing only. Keys: ] [ } { setpoint, h hold-angle, b bal, P p Kp, D d Kd, ? print\r\n");
#elif SPEED_LOOP
    uprintf("Blue button: drive forward. Press again: stop.\r\n");
#else
    uprintf("Blue USER button: forward %u ms, stop, backward %u ms, stop\r\n", (unsigned)DEMO_MOVE_MS, (unsigned)DEMO_MOVE_MS);
#endif
#if REMOTE_UART_ENABLED && DRIVE_ENABLED
    uprintf("Keys: w fwd, s back, a left, r right, space stop\r\n");
#endif
}

void Remote_Poll(void)
{
    Line_Poll();
#if DRIVE_ENABLED
    demo_poll();
#else
    (void)demo_poll;
#endif
    keyboard_poll();
}