/**
  ******************************************************************************
  * @file    linefollow.c
  * @brief   Line following with the QTR-8A while balancing (see linefollow.h).
  ******************************************************************************
  */
#include "linefollow.h"
#include "balance.h"
#include "config.h"
#include "qtr.h"
#include "uart_print.h"

static uint8_t  on        = 0;
static uint32_t last_tick = 0;
static uint32_t lost_since = 0;
static float    pos_prev  = 0.0f;
static float    s_pos     = 0.0f;
static uint8_t  s_nblack  = 0;
static float    s_turn    = 0.0f;
static uint32_t last_print = 0;
static float    line_push  = LINE_PUSH_PCT;
static uint32_t seen_since = 0;   /* auto start: when the line was first seen */
static uint8_t  auto_block = 0;   /* 1 after a manual stop, until picked up  */
static uint32_t brake_until = 0;  /* line lost: leaning back until this tick */

uint8_t Line_IsOn(void) { return on; }

void Line_Stop(const char *why)
{
    /* A stop by key (f, w, s, space) blocks the auto start, so the robot
       does not drive off again 3 s later. Picking it up or a fall clears
       that (see Line_Poll). */
    auto_block = 1;
    seen_since = 0;
    brake_until = 0;
    if (on)
    {
        on = 0;
        Balance_SetDrive(0.0f, 0.0f);
        Balance_SetPush(DRIVE_PUSH_PCT);   /* w / s keep their own push */
        uprintf("> line follow OFF (%s)\r\n", why);
    }
}

void Line_Toggle(void)
{
    if (on) { Line_Stop("key"); return; }
    on = 1;
    lost_since = 0;
    pos_prev = s_pos;
    Balance_SetPush(line_push);
    uprintf("> line follow ON (push %.0f%%)\r\n", line_push);
}

void Line_AdjustPush(float delta)
{
    line_push += delta;
    if (line_push < 0.0f)          line_push = 0.0f;
    if (line_push > LINE_PUSH_MAX) line_push = LINE_PUSH_MAX;
    if (on) Balance_SetPush(line_push);
    uprintf("> line push %.0f%%\r\n", line_push);
}

/* Read the sensors and work out where the line is.
   Returns the number of sensors that see black; *pos is -1..+1. */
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

void Line_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (now - last_tick < LINE_PERIOD_MS) return;
    float dt = (float)(now - last_tick) / 1000.0f;
    last_tick = now;

    float pos;
    uint8_t n = line_position(&pos);
    s_nblack = n;

    /* No black at all, or every sensor black (lifted up / too far from the
       floor), counts as "no line". */
    uint8_t seen = (n > 0U) && (n < QTR_COUNT);

    /* Work out the steering every cycle, even with line following off, so
       the dashboard can show which way it WOULD turn (positive = left, the
       same as the 'a' key). */
    float turn = 0.0f;
    if (seen)
    {
        s_pos = pos;
        float d = (dt > 0.0f) ? (pos - pos_prev) / dt : 0.0f;
        pos_prev = pos;
        turn = LINE_TURN_SIGN * (LINE_KP * pos + LINE_KD * d);
        if (turn >  LINE_TURN_MAX) turn =  LINE_TURN_MAX;
        if (turn < -LINE_TURN_MAX) turn = -LINE_TURN_MAX;
        s_turn = turn;
    }
    else if (!on)
    {
        s_turn = 0.0f;
    }

    /* End of the brake after "line lost": back to plain balancing */
    if (brake_until != 0U && (int32_t)(now - brake_until) >= 0)
    {
        brake_until = 0;
        Balance_SetDrive(0.0f, 0.0f);
        uprintf("> brake done, balancing\r\n");
    }

    /* Auto start (no USART needed): standing upright with the line under
       the sensor for LINE_AUTO_WAIT_MS starts line following. */
    if (!Balance_IsArmed()) auto_block = 0;   /* picked up / fell: re-enable */
#if LINE_AUTO_START
    uint8_t centred = seen && (pos <= LINE_START_CENTRE) && (pos >= -LINE_START_CENTRE);
    if (!on && !auto_block && brake_until == 0U && Balance_IsArmed() && centred)
    {
        if (seen_since == 0U) seen_since = now;
        if (now - seen_since >= LINE_AUTO_WAIT_MS)
        {
            uprintf("> auto start: line seen for %lu ms\r\n",
                    (unsigned long)LINE_AUTO_WAIT_MS);
            Line_Toggle();
        }
    }
    else if (!on)
    {
        seen_since = 0;
    }
#endif

    if (on)
    {
        if (!Balance_IsArmed())
        {
            Line_Stop("robot not upright");
            auto_block = 0;
        }
        else if (!seen)
        {
            if (lost_since == 0U) lost_since = now;
            if (now - lost_since >= LINE_LOST_MS)
            {
                Line_Stop("line lost");
                auto_block = 0;   /* put it back on the line: restarts in 3 s */
                /* Brake: lean back briefly so it stops instead of rolling
                   on, then plain balancing (below). */
                Balance_SetDrive(-LINE_BRAKE_DEG, 0.0f);
                brake_until = now + LINE_BRAKE_MS;
                if (brake_until == 0U) brake_until = 1U;
            }
            /* until then keep the last command */
        }
        else
        {
            lost_since = 0;
            /* Slow down when the line is off-centre, so it has time to turn:
               full lean when centred, (1 - LINE_TURN_SLOW) of it at the edge. */
            float off = (pos < 0.0f) ? -pos : pos;
            Balance_SetDrive(LINE_LEAN_DEG * (1.0f - LINE_TURN_SLOW * off), turn);
        }
    }

    if (now - last_print >= 200U)
    {
        last_print = now;
        uint32_t wait = 0;
        if (!on && seen_since != 0U && now - seen_since < LINE_AUTO_WAIT_MS)
            wait = LINE_AUTO_WAIT_MS - (now - seen_since);
        uprintf("lf=%u lp=%.2f nb=%u turn=%.1f lpush=%.0f lwait=%lu lblk=%u\r\n",
                (unsigned)on, s_pos, (unsigned)s_nblack, s_turn, line_push,
                (unsigned long)wait, (unsigned)auto_block);
    }
}
