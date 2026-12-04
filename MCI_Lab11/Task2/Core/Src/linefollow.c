/**
  ******************************************************************************
  * @file    linefollow.c
  * @brief   Line following with the QTR-8A, started by the blue USER button.
  *
  * The robot always balances (balance.c, timer interrupt). This file only
  * runs in the main loop and only talks to the balance loop through
  * Balance_SetDrive() / Balance_SetPush(), so balancing works the same with
  * or without it.
  *
  *   IDLE    --button-->  SEARCH  (3 s, balancing in place, red LED blinks)
  *   SEARCH  --3 s, line under the sensor-->  FOLLOW  (red LED on)
  *   SEARCH  --3 s, no line-->                IDLE
  *   FOLLOW  --button / line lost / fell-->   IDLE   (line lost: brake first)
  ******************************************************************************
  */
#include "linefollow.h"
#include "balance.h"
#include "config.h"
#include "qtr.h"
#include "uart_print.h"

typedef enum { LINE_IDLE = 0, LINE_SEARCH, LINE_FOLLOW } LineState_t;

static LineState_t state = LINE_IDLE;
static uint32_t last_tick    = 0;     /* last sensor read                 */
static uint32_t search_start = 0;     /* when the button was pressed      */
static uint32_t lost_since   = 0;     /* first cycle without the line     */
static uint32_t brake_until  = 0;     /* line lost: leaning back until    */
static uint32_t last_print   = 0;
static float    pos_prev = 0.0f;
static float    s_pos    = 0.0f;
static uint8_t  s_nblack = 0;
static float    s_turn   = 0.0f;

/* ------------------------------ Helpers ---------------------------------- */

static void red_led(uint8_t on)
{
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* True once per press. The button reads 1 while held; a change only counts
   if the last one was more than 50 ms ago, which ignores contact bounce. */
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
        return down;            /* report the press, not the release */
    }
    return 0;
}

/* Read the 8 sensors. Returns how many see black; *pos is -1 (line under
   sensor 1) .. +1 (under sensor 8). */
static uint8_t line_position(float *pos)
{
    uint16_t q[QTR_COUNT];
    Qtr_ReadAll(q);

    float sum = 0.0f;
    uint8_t n = 0;
    for (int i = 0; i < QTR_COUNT; i++)
    {
        if (Qtr_IsBlack(q[i]))
        {
            sum += (float)i - 3.5f;   /* sensor 1 = -3.5 ... sensor 8 = +3.5 */
            n++;
        }
    }
    *pos = (n > 0U) ? (sum / (float)n) / 3.5f : 0.0f;
    return n;
}

/* Back to plain balancing: no lean, no turn, LED off */
static void go_idle(const char *why)
{
    state = LINE_IDLE;
    lost_since = 0;
    Balance_SetDrive(0.0f, 0.0f);
    Balance_SetPush(DRIVE_PUSH_PCT);   /* the brake uses the normal push */
    red_led(0);
    uprintf("> line follow OFF (%s)\r\n", why);
}

/* ------------------------------- Public ---------------------------------- */

void Line_Init(void)
{
    red_led(0);
    uprintf("Blue button: search for the line %lu ms, then follow it. "
            "Press again to stop.\r\n", (unsigned long)LINE_SEARCH_MS);
}

uint8_t Line_IsOn(void) { return state == LINE_FOLLOW; }

void Line_Poll(void)
{
    uint32_t now = HAL_GetTick();

    /* ---- Button: start the search, or stop whatever is running ---- */
    if (button_pressed())
    {
        if (state == LINE_IDLE && brake_until == 0U)
        {
            if (Balance_IsArmed())
            {
                state = LINE_SEARCH;
                search_start = now;
                uprintf("> searching for the line (%lu ms)\r\n",
                        (unsigned long)LINE_SEARCH_MS);
            }
            else
            {
                uprintf("> stand the robot up first\r\n");
            }
        }
        else if (state != LINE_IDLE)
        {
            go_idle("button");
        }
    }

    /* ---- Sensors at LINE_PERIOD_MS (50 Hz) ---- */
    if (now - last_tick < LINE_PERIOD_MS) return;
    float dt = (float)(now - last_tick) / 1000.0f;
    last_tick = now;

    float pos;
    uint8_t n = line_position(&pos);
    s_nblack = n;

    /* No black at all, or all 8 black (lifted, or over a wide dark area),
       counts as "no line". */
    uint8_t seen = (n > 0U) && (n < QTR_COUNT);

    /* Steering: PD on the line position. Worked out every cycle so the
       dashboard shows which way it would turn (positive = right: a line on
       the S8/right side gives + position and + turn, and it follows). */
    float turn = 0.0f;
    if (seen)
    {
        s_pos = pos;
        float d = (dt > 0.0f) ? (pos - pos_prev) / dt : 0.0f;
        pos_prev = pos;
        turn = LINE_TURN_SIGN * (LINE_KP * pos + LINE_KD * d);
        if (turn >  LINE_TURN_MAX) turn =  LINE_TURN_MAX;
        if (turn < -LINE_TURN_MAX) turn = -LINE_TURN_MAX;
    }
    s_turn = turn;

    /* ---- End of the brake after "line lost" ---- */
    if (brake_until != 0U && (int32_t)(now - brake_until) >= 0)
    {
        brake_until = 0;
        Balance_SetDrive(0.0f, 0.0f);
        uprintf("> brake done, balancing\r\n");
    }

    /* A fall (or being picked up) always cancels line following */
    if (state != LINE_IDLE && !Balance_IsArmed())
    {
        go_idle("robot not upright");
    }

    switch (state)
    {
    case LINE_SEARCH:
        /* Balance in place and look. Blink the red LED 5x per second. */
        red_led(((now - search_start) / 100U) % 2U);
        if (now - search_start >= LINE_SEARCH_MS)
        {
            if (seen)
            {
                state = LINE_FOLLOW;
                lost_since = 0;
                pos_prev = pos;
                Balance_SetPush(LINE_PUSH_PCT);
                red_led(1);
                uprintf("> line found, following (push %.0f%%)\r\n", LINE_PUSH_PCT);
            }
            else
            {
                go_idle("no line found");
            }
        }
        break;

    case LINE_FOLLOW:
        if (!seen)
        {
            /* Keep the last command for LINE_LOST_MS (short gaps, crossings),
               then lean back briefly to brake and stop. */
            if (lost_since == 0U) lost_since = now;
            if (now - lost_since >= LINE_LOST_MS)
            {
                go_idle("line lost");
                Balance_SetDrive(-LINE_BRAKE_DEG, 0.0f);
                brake_until = now + LINE_BRAKE_MS;
                if (brake_until == 0U) brake_until = 1U;
            }
        }
        else
        {
            lost_since = 0;
            /* Slow down when the line is off-centre, so there is time to
               turn: full lean when centred, (1 - LINE_TURN_SLOW) at the edge. */
            float off = (pos < 0.0f) ? -pos : pos;
            Balance_SetDrive(LINE_LEAN_DEG * (1.0f - LINE_TURN_SLOW * off), turn);
        }
        break;

    case LINE_IDLE:
    default:
        break;
    }

    /* ---- Status line for the dashboard, 5 per second ---- */
    if (now - last_print >= 200U)
    {
        last_print = now;
        uint32_t wait = 0;
        if (state == LINE_SEARCH && now - search_start < LINE_SEARCH_MS)
            wait = LINE_SEARCH_MS - (now - search_start);
        uprintf("lf=%u lp=%.2f nb=%u turn=%.1f lpush=%.0f lwait=%lu lblk=0\r\n",
                (unsigned)(state == LINE_FOLLOW), s_pos, (unsigned)s_nblack,
                s_turn, LINE_PUSH_PCT, (unsigned long)wait);
    }
}
