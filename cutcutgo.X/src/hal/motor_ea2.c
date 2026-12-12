/*
 * motor_ea2.c - motor HAL for the Cricut Explore Air 2 (PIC24FJ128GB106, board HLM-84-102).
 *
 * Tool holders (pen = T0 = HAL_MOTOR_TOOL1, blade = T1 = HAL_MOTOR_TOOL2): steppers on two
 * Allegro A4985 drivers, driven like the Explore 3's clamps (hal/motor_maker3.c m3_clamp_*):
 * a 10 kHz timer (Timer3) follows each holder's target with a trapezoid ramp, start 800 steps/s,
 * top 2500 steps/s, 150000 steps/s^2 (slow flat stepping grinds). Pins found on the bench:
 *   pen:   STEP RF5 (pin 32)  DIR RD11 (pin 45)  ENABLE RD1 (pin 49)  home sensor RB14 (pin 29)
 *   blade: STEP RF4 (pin 31)  DIR RD10 (pin 44)  ENABLE RD6 (pin 54)  home sensor RC15 (pin 40)
 * ENABLE low = on, DIR high = down. The home sensors read high in a narrow band at the top (the
 * pen's is about 3.0 V there and 0.2 V below, so it is read through the ADC, AN14).
 * Positions are in steps, 0 = home (top), positive = down.
 *
 * X and Y: DC motors on the A4954 with encoders counted by U101, driven by the Explore 3's position
 * servo (see the X/Y section below). Without counts from U101 they do not move.
 */
#include "hal/motor.h"

#ifdef BOARD_EA2

#include <xc.h>
#include <stdio.h>
#include "../grbl/grbl/grbl.h"
#include "hal/ea2_u101.h"
#include "hal/timer.h"

static const char EA2_EOL[] = { 13, 10, 0 };   /* CR LF */

hal_motor_driver_t HAL_MOTOR_X;
hal_motor_driver_t HAL_MOTOR_Y;
hal_motor_driver_t HAL_MOTOR_TOOL1;
hal_motor_driver_t HAL_MOTOR_TOOL2;
hal_motor_driver_t HAL_MOTOR_ACCESSORY;

extern void APP_ServiceSerialOnly(void);

/* ---------------------------------------------------------------- tool steppers */
#define EA2_TOOL_ISR_HZ      10000L
#define EA2_TOOL_MAX_STEPS   170       /* soft limit below home: ~8.5 mm, as the Explore 3 (its pen draws at Z-4.5) */
#define EA2_TOOL_IDLE_OFF_MS 2000UL    /* driver off after this long idle at the top */
#define EA2_PEN              0
#define EA2_BLADE            1

static const int32_t  g_tool_vstart = 800;      /* steps/s */
static const int32_t  g_tool_vmax   = 2500;     /* steps/s */
static const int32_t  g_tool_accel  = 150000;   /* steps/s^2 */
static const uint32_t g_tool_home_sps[2] = { 40U, 20U };   /* homing speed (Explore 3 values) */

typedef struct
{
    volatile int32_t pos;       /* steps, 0 = home, + = down */
    volatile int32_t target;
    int32_t v;                  /* steps/s */
    int32_t acc;                /* phase accumulator, EA2_TOOL_ISR_HZ = one step */
    int8_t  dir;                /* DIR pin: +1 down, -1 up */
    bool    high;               /* STEP is high this tick */
    bool    enabled;
    uint32_t idle_ticks;
} ea2_tool_t;

static ea2_tool_t g_tool[2];
static volatile bool g_tool_homed = false;
static volatile bool g_tool_busy = false;       /* homing: the tick leaves the holders alone */
static uint32_t g_tool_home_steps[2];
static bool     g_blade_hold = false;           /* blade won't stay up by itself: keep its motor on */
static uint8_t  g_blade_seat = 0;               /* steps it was raised past the sensor edge */

static void tool_step_write(int c, bool high)
{
    if (c == EA2_PEN) { LATFbits.LATF5 = high; } else { LATFbits.LATF4 = high; }
}

static void tool_dir_write(int c, int8_t dir)
{
    if (c == EA2_PEN) { LATDbits.LATD11 = (dir > 0); } else { LATDbits.LATD10 = (dir > 0); }
    g_tool[c].dir = dir;
}

static void tool_enable(int c, bool on)
{
    if (c == EA2_PEN) { LATDbits.LATD1 = !on; } else { LATDbits.LATD6 = !on; }
    g_tool[c].enabled = on;
}

/* Carriage scan light: it lights while both home-sensor lines (RB14 pen, RC15 blade) are low, i.e.
 * when neither holder is at its top. RB14 is only needed while the pen homes, so the rest of the time
 * it is held high, which keeps the light off wherever the holders are (the bootloader does the same). */
static void pen_sense(bool on)
{
    if (on) { TRISBbits.TRISB14 = 1; }                      /* input: sensor readable */
    else    { LATBbits.LATB14 = 1; TRISBbits.TRISB14 = 0; } /* held high: light off */
}

static bool tool_at_top(int c)
{
    if (c == EA2_BLADE) { return PORTCbits.RC15 != 0; }
    {
        /* pen: AN14, one conversion (the pin goes back to digital afterwards) */
        uint16_t n, v;
        AD1PCFGLbits.PCFG14 = 0;
        AD1CON1 = 0x00E0; AD1CON2 = 0; AD1CON3 = 0x1F02; AD1CSSL = 0; AD1CHS = 14;
        AD1CON1bits.ADON = 1;
        AD1CON1bits.DONE = 0; AD1CON1bits.SAMP = 1;
        for (n = 0; (n < 20000u) && !AD1CON1bits.DONE; n++) { }
        v = ADC1BUF0;
        AD1CON1bits.ADON = 0;
        AD1PCFGLbits.PCFG14 = 1;
        return v > 512u;
    }
}

/* Timer2 runs free at Fcy (16 counts per us) for the USB clock trim: borrow it for delays. */
static void tool_delay_us(uint32_t us)
{
    while (us > 0U)
    {
        uint16_t chunk = (us > 2000U) ? 2000U : (uint16_t)us;
        uint16_t t0 = TMR2;
        while ((uint16_t)(TMR2 - t0) < (uint16_t)(chunk * 16U)) { ea2_u101_yield(); }   /* USB keeps answering (enumeration during power-on homing) */
        us -= chunk;
    }
}

static void tool_init(void)
{
    int c;
    LATDbits.LATD1 = 1; LATDbits.LATD6 = 1;                 /* both drivers off */
    TRISDbits.TRISD1 = 0; TRISDbits.TRISD6 = 0;
    LATFbits.LATF4 = 0; LATFbits.LATF5 = 0;
    TRISFbits.TRISF4 = 0; TRISFbits.TRISF5 = 0;
    LATDbits.LATD10 = 0; LATDbits.LATD11 = 0;
    TRISDbits.TRISD10 = 0; TRISDbits.TRISD11 = 0;
    pen_sense(false); TRISCbits.TRISC15 = 1;                /* scan light off; blade home sensor: input */
    for (c = 0; c < 2; c++)
    {
        g_tool[c].pos = 0; g_tool[c].target = 0; g_tool[c].v = 0; g_tool[c].acc = 0;
        g_tool[c].high = false; g_tool[c].enabled = false; g_tool[c].idle_ticks = 0;
        tool_dir_write(c, -1);
    }
    /* Timer3: 10 kHz, priority 2 (above the 1 ms system tick) */
    T3CON = 0; TMR3 = 0; PR3 = (uint16_t)((EA2_FCY / EA2_TOOL_ISR_HZ) - 1UL);
    IPC2bits.T3IP = 2; IFS0bits.T3IF = 0; IEC0bits.T3IE = 1;
    T3CON = 0x8000;
}

/* One Grbl Z step for holder c: +1 = down. Ignored until homed; kept inside 0..max. */
static void tool_step(int c, int dir)
{
    int32_t t;
    if (!g_tool_homed) { return; }
    t = g_tool[c].target + dir;
    if (t < 0) { t = 0; }
    if (t > EA2_TOOL_MAX_STEPS) { t = EA2_TOOL_MAX_STEPS; }
    g_tool[c].target = t;
}

static void tool_tick_one(int c)
{
    ea2_tool_t *k = &g_tool[c];
    int32_t d, ad, dv;
    int8_t sgn;

    if (k->high) { tool_step_write(c, false); k->high = false; return; }

    d = k->target - k->pos;
    if ((d == 0) && (k->v == 0))
    {
        k->acc = 0;
        if (k->enabled && (k->pos == 0) && !((c == EA2_BLADE) && g_blade_hold) &&
            (++k->idle_ticks >= (EA2_TOOL_IDLE_OFF_MS * (uint32_t)(EA2_TOOL_ISR_HZ / 1000L))))
        {
            tool_enable(c, false);              /* resting at the top: nothing to hold */
        }
        return;
    }
    k->idle_ticks = 0;
    if (!k->enabled) { tool_enable(c, true); return; }      /* wakes; steps from the next tick */

    sgn = (d > 0) ? 1 : ((d < 0) ? -1 : k->dir);
    ad = (d < 0) ? -d : d;
    dv = g_tool_accel / EA2_TOOL_ISR_HZ;
    if (dv < 1) { dv = 1; }

    if (sgn != k->dir)
    {
        if (k->v > g_tool_vstart) { k->v -= dv; }
        else { k->v = 0; k->acc = 0; tool_dir_write(c, sgn); return; }
    }
    else if (ad == 0)
    {
        if (k->v > g_tool_vstart) { k->v -= dv; } else { k->v = 0; k->acc = 0; return; }
    }
    else if ((k->v * k->v) >= (2L * g_tool_accel * ad))
    {
        k->v -= dv;
        if (k->v < g_tool_vstart) { k->v = g_tool_vstart; }
    }
    else
    {
        if (k->v < g_tool_vstart) { k->v = g_tool_vstart; }
        else if (k->v < g_tool_vmax) { k->v += dv; if (k->v > g_tool_vmax) { k->v = g_tool_vmax; } }
    }

    k->acc += k->v;
    if (k->acc >= EA2_TOOL_ISR_HZ)
    {
        k->acc -= EA2_TOOL_ISR_HZ;
        tool_step_write(c, true);
        k->high = true;
        k->pos += k->dir;
    }
}

void __attribute__((interrupt, auto_psv)) _T3Interrupt(void)
{
    IFS0bits.T3IF = 0;
    if (!g_tool_busy)
    {
        tool_tick_one(EA2_PEN);
        tool_tick_one(EA2_BLADE);
    }
}

static void tool_stop(void)
{
    g_tool[0].target = g_tool[0].pos;
    g_tool[1].target = g_tool[1].pos;
}

/* Blocking single step for homing, at 'sps' steps/s. */
static void tool_step_blocking(int c, int8_t dir, uint32_t sps)
{
    if (g_tool[c].dir != dir) { tool_dir_write(c, dir); tool_delay_us(2000U); }
    tool_step_write(c, true);
    tool_delay_us(1000U);
    tool_step_write(c, false);
    tool_delay_us((1000000UL / sps) - 1000UL);
    APP_ServiceSerialOnly();
}

/* Home one holder: off the sensor if it is already there, then slowly up to it. */
static bool tool_home_one(int c)
{
    uint32_t n;

    tool_enable(c, true);
    tool_delay_us(10000U);
    if (tool_at_top(c))
    {
        for (n = 0U; (n < 80U) && tool_at_top(c); n++) { tool_step_blocking(c, 1, g_tool_home_sps[c]); }
        if (tool_at_top(c)) { return false; }
        for (n = 0U; n < 10U; n++) { tool_step_blocking(c, 1, g_tool_home_sps[c]); }
    }
    for (n = 0U; (n < 240U) && !tool_at_top(c); n++) { tool_step_blocking(c, -1, g_tool_home_sps[c]); }
    g_tool_home_steps[c] = n;
    if (!tool_at_top(c)) { return false; }
    g_tool[c].pos = 0; g_tool[c].target = 0; g_tool[c].v = 0; g_tool[c].acc = 0;
    g_tool[c].idle_ticks = 0;
    return true;
}

/* Blade: stopping at the sensor's edge isn't enough. With its driver off it sagged back below the
 * edge (user, 2026-12-12). Raise it 4 steps at a time until it still reads "top" with the driver off;
 * if it never does, the driver stays on at the top. The seated position is Z = 0. */
static void blade_seat(void)
{
    uint8_t i;
    uint32_t t0;
    g_blade_hold = true;
    g_blade_seat = 0;
    while (g_blade_seat < 20U)
    {
        for (i = 0U; i < 4U; i++) { tool_step_blocking(EA2_BLADE, -1, g_tool_home_sps[EA2_BLADE]); }
        g_blade_seat += 4U;
        tool_enable(EA2_BLADE, false);
        t0 = timer_get_ms();
        while ((timer_get_ms() - t0) < 300U) { APP_ServiceSerialOnly(); }
        if (tool_at_top(EA2_BLADE)) { g_blade_hold = false; break; }
        tool_enable(EA2_BLADE, true);
        tool_delay_us(10000U);
    }
    g_tool[EA2_BLADE].pos = 0; g_tool[EA2_BLADE].target = 0;
}

static bool tool_home(void)
{
    bool ok;
    g_tool_busy = true;
    g_tool_homed = false;
    /* Blade first: with it at the top (RC15 high) the scan light stays off while RB14 reads the pen. */
    ok = tool_home_one(EA2_BLADE);
    if (ok)
    {
        blade_seat();
        pen_sense(true);
        tool_delay_us(2000U);
        ok = tool_home_one(EA2_PEN);
        pen_sense(false);
    }
    g_tool_homed = ok;
    g_tool_busy = false;
    return ok;
}

/* ---------------------------------------------------------------- X/Y DC motors
 * Allegro A4954, IN1/IN2 per motor: 0 0 coast, 1 1 brake, one high = drive. Measured (xyfind):
 *   X: RD3 = carriage right (U101 X count up), RD2 = left
 *   Y: RD5 = rollers feed in (U101 Y count up), RD4 = feed out
 * Directions as the Explore 3: X CW = right (towards home), Y CW = feed out. rel_pos counts up when
 * driven CW, so rel_pos X = +count, Y = -count. Encoders x4, 8 counts per Grbl step (Explore 3).
 * PWM: OC1-OC4 on RD2/RD3/RD4/RD5 (PPS RP23/RP22/RP25/RP20), 20 kHz. Drive/brake: the pin for the
 * wanted direction stays high, the other is high for the braking part of each period.
 * Servo: the Explore 3's 1 kHz PI loop (m3_servo_one), on counts read from U101 every tick. */
#define XY_PWM_PERIOD   800U            /* Fcy 16 MHz / 20 kHz */
#define XY_FULL         6000L           /* servo output for 100 % (Explore 3 scale) */
#define XY_CAP          4800L           /* 80 %: the Explore 3's X/Y cap (CCG_X/Y_DUTY_LIMIT_PCT) */
/* Gains: the Explore 3 (Kp 60, Ki 1) samples every 1 ms; here a U101 reading arrives every 3.5-9 ms
 * and the motor covers 100+ counts per reading at 25 %, so Kp 60 rocked +-300 counts (trace
 * 2026-12-11). Kp 4: about a third of the error corrected per reading at 8 ms. */
/* 2026-12-12: readings every 1 ms over the I2C3 module, ~1 ms old. Kp 30 without damping followed
 * within 8 counts but rocked +-35 at ~50 Hz when starting/stopping. Kp 15 + damping on the error's
 * change over 4 readings (as the Maker 1 servo does) was the best worst case in a simulation
 * fitted to that trace; the Explore 3's 60 was unstable there. */
#define XY_KP           15L
#define XY_KI_DIV       30L             /* integral = sum(e) * Kp / 30 = sum(e) / 2 */
#define XY_KD           120L            /* per count/ms of error change */
#define XY_KD_WIN       4               /* readings (~ms); power of two */
/* Feed-forward (trace 2): the motor doesn't move below ~10 % (600) and then runs ~13 counts/s per
 * unit (1900 counts/s at 750). So u_ff = sign * XY_FRIC + v_target / XY_KV. */
#define XY_FRIC         450L
#define XY_KV           13L
#define XY_HOLD         6L              /* brake when within this many counts (a step is 8) */
#define XY_X            0
#define XY_Y            1

static volatile uint16_t *const g_oc_r[4] = { &OC1R, &OC2R, &OC3R, &OC4R };
static const uint8_t g_oc_cw[2]  = { 1U, 2U };      /* X: RD3 (OC2), Y: RD4 (OC3) */
static const uint8_t g_oc_ccw[2] = { 0U, 3U };      /* X: RD2 (OC1), Y: RD5 (OC4) */
static const int32_t g_xy_ferr[2] = { 500, 800 };   /* following-error limit: X ~5 mm, Y ~3.4 mm */
static int32_t  g_xy_int[2];
static int32_t  g_xy_thp[2], g_xy_vt[2];   /* target at the previous reading, target speed (counts/s) */
static uint32_t g_xy_tp[2];
static int32_t  g_xy_eh[2][XY_KD_WIN];      /* last errors, for the damping term */
static uint8_t  g_xy_ehi[2];
static int32_t  g_xy_eold;                  /* error XY_KD_WIN readings ago, this pass */
static uint32_t g_xy_last[2];
static bool     g_xy_active[2];
static volatile bool g_xy_ready = false;            /* U101 answered: servo usable */
static volatile bool g_xy_hold = false;             /* homing: the tick leaves the motors alone */

static void oc_set(uint8_t n, uint16_t cnt)
{
    *g_oc_r[n] = (cnt >= XY_PWM_PERIOD) ? (uint16_t)(XY_PWM_PERIOD + 1U) : cnt;   /* > RS: stays high */
}

/* u: -XY_FULL..XY_FULL, + = CW; 0 = brake */
static void xy_out(int i, int32_t u)
{
    uint32_t a = (uint32_t)((u < 0) ? -u : u);
    uint16_t brk;
    if (a > (uint32_t)XY_FULL) { a = (uint32_t)XY_FULL; }
    brk = (uint16_t)(XY_PWM_PERIOD - ((a * 8739UL) >> 16));       /* a * 800 / 6000 */
    if (u >= 0) { oc_set(g_oc_cw[i], XY_PWM_PERIOD); oc_set(g_oc_ccw[i], brk); }
    else        { oc_set(g_oc_ccw[i], XY_PWM_PERIOD); oc_set(g_oc_cw[i], brk); }
}

static uint16_t g_xy_stale;
static void xy_coast(int i)
{
    oc_set(g_oc_cw[i], 0U); oc_set(g_oc_ccw[i], 0U);
    g_xy_int[i] = 0;
    g_xy_active[i] = false;
}

static void xy_init(void)
{
    LATD &= (uint16_t)~0x003Cu; TRISD &= (uint16_t)~0x003Cu;      /* RD2-RD5 low: coast */
    OC1CON1 = 0; OC2CON1 = 0; OC3CON1 = 0; OC4CON1 = 0;
    OC1R = 0; OC2R = 0; OC3R = 0; OC4R = 0;
    OC1RS = XY_PWM_PERIOD - 1U; OC2RS = XY_PWM_PERIOD - 1U; OC3RS = XY_PWM_PERIOD - 1U; OC4RS = XY_PWM_PERIOD - 1U;
    OC1CON2 = 0x001F; OC2CON2 = 0x001F; OC3CON2 = 0x001F; OC4CON2 = 0x001F;   /* own period (OCxRS) */
    OC1CON1 = 0x1C06; OC2CON1 = 0x1C06; OC3CON1 = 0x1C06; OC4CON1 = 0x1C06;   /* Fcy, edge PWM */
    __builtin_write_OSCCONL(OSCCON & 0xBF);                        /* unlock PPS */
    RPOR11bits.RP23R = 18;      /* OC1 -> RD2 */
    RPOR11bits.RP22R = 19;      /* OC2 -> RD3 */
    RPOR12bits.RP25R = 20;      /* OC3 -> RD4 */
    RPOR10bits.RP20R = 21;      /* OC4 -> RD5 */
    __builtin_write_OSCCONL(OSCCON | 0x40);                        /* lock */
    xy_coast(XY_X); xy_coast(XY_Y);
    HAL_MOTOR_X.grbl_axis = X_AXIS;
    HAL_MOTOR_Y.grbl_axis = Y_AXIS;
}

static int32_t xy_pos(int i)                /* rel_pos read safely outside the tick */
{
    hal_motor_driver_t *m = (i == XY_X) ? &HAL_MOTOR_X : &HAL_MOTOR_Y;
    int32_t a, b;
    do { a = m->rel_pos; b = m->rel_pos; } while (a != b);
    return a;
}

static void xy_servo_one(int i)
{
    hal_motor_driver_t *m = (i == XY_X) ? &HAL_MOTOR_X : &HAL_MOTOR_Y;
    uint32_t since = timer_get_ms() - g_xy_last[i];
    int32_t e, ae, u;

    if (!g_xy_active[i]) { return; }
    if (since > 400U) { xy_coast(i); return; }
    e = m->rel_pos_th - m->rel_pos;
    ae = (e < 0) ? -e : e;
    if (ae > g_xy_ferr[i])
    {
        xy_coast(i);
        m->rel_pos_th = m->rel_pos;
        limits_set_state((uint8_t)m->grbl_axis, true);
        return;
    }
    {
        uint8_t h = g_xy_ehi[i];            /* slot h holds the error XY_KD_WIN readings ago */
        g_xy_eold = g_xy_eh[i][h];
        g_xy_eh[i][h] = e;
        g_xy_ehi[i] = (uint8_t)((h + 1U) & (XY_KD_WIN - 1U));
    }
    if ((since > 20U) && (ae <= XY_HOLD)) { xy_out(i, 0); g_xy_int[i] = 0; return; }   /* hold: brake */
    {
        uint32_t now = timer_get_ms(), dt = now - g_xy_tp[i];
        int32_t th = m->rel_pos_th, ff;
        if (dt > 0U)
        {
            /* Gains were tuned while the 1 ms tick really took 2 ms (2026-12-12): a reading every 2 ms
             * is kept, and this speed stays in those units, twice the real counts/s. */
            int32_t vn = (th - g_xy_thp[i]) * 1000L;
            if (dt != 2U) { vn = (vn * 2L) / (int32_t)dt; }
            g_xy_vt[i] += (vn - g_xy_vt[i]) / 16;      /* a step is 8 counts: smooth over ~16 ms */
            g_xy_thp[i] = th; g_xy_tp[i] = now;
        }
        ff = (g_xy_vt[i] * 79L) >> 10;      /* / XY_KV (13) */
        /* Friction push follows the commanded speed only, fading in over 0-400 counts/s: switching
         * it on the error's sign kicked the rollers back and forth at standstill. */
        if (g_xy_vt[i] > 400)       { ff += XY_FRIC; }
        else if (g_xy_vt[i] < -400) { ff -= XY_FRIC; }
        else                        { ff += (g_xy_vt[i] * 9L) / 8; }     /* XY_FRIC * vt / 400 */
        u = XY_KP * e + g_xy_int[i] / 2 + ff;             /* XY_KP / XY_KI_DIV = 1/2 */
        u += (XY_KD * (e - g_xy_eold)) / XY_KD_WIN;
    }
    if (u > XY_CAP)       { u = XY_CAP; }
    else if (u < -XY_CAP) { u = -XY_CAP; }
    else
    {
        int32_t lim = (XY_CAP * XY_KI_DIV) / XY_KP;
        g_xy_int[i] += e;
        if (g_xy_int[i] > lim)  { g_xy_int[i] = lim; }
        if (g_xy_int[i] < -lim) { g_xy_int[i] = -lim; }
    }
    xy_out(i, u);
}

/* One Grbl step: move the target 8 counts and let the servo follow (called from the 1 ms tick). */
static int xy_step(hal_motor_driver_t *m, int i, hal_motor_direction_t d)
{
    if (!g_xy_active[i])
    {
        int32_t e = m->rel_pos_th - m->rel_pos;     /* moved by hand: don't lunge back */
        if ((e > 300) || (e < -300)) { m->rel_pos_th = m->rel_pos; }
        g_xy_int[i] = 0;
        {
            uint8_t k;                      /* no damping kick from an old error */
            for (k = 0; k < XY_KD_WIN; k++) { g_xy_eh[i][k] = m->rel_pos_th - m->rel_pos; }
            g_xy_ehi[i] = 0;
        }
        g_xy_thp[i] = m->rel_pos_th; g_xy_vt[i] = 0; g_xy_tp[i] = timer_get_ms();
        g_xy_active[i] = true;
    }
    ea2_u101_fast = true;
    g_xy_stale = 0;
    m->rel_pos_th += 8 * (int32_t)d;
    m->direction = d;
    m->state = HAL_MOTOR_IDLE;
    g_xy_last[i] = timer_get_ms();
    return 0;
}

/* Homing drive at a fixed power: stops on distance, stall (no count change) or timeout. */
#define XY_HOME_DISTANCE  0
#define XY_HOME_STALL     1
#define XY_HOME_TIMEOUT   2
#define XY_HOME_ABORT     3
static int32_t g_xy_home_moved;
static int xy_home_drive(int i, bool cw, int32_t pct, int32_t max_counts, uint32_t still_ms, uint32_t timeout_ms)
{
    int32_t start = xy_pos(i), last = start, p;
    uint32_t t0 = timer_get_ms(), tlast = t0, now;
    int r;

    xy_out(i, (cw ? 1L : -1L) * pct * (XY_FULL / 100L));
    for (;;)
    {
        APP_ServiceSerialOnly();
        if (sys_rt_exec_state & EXEC_RESET) { r = XY_HOME_ABORT; break; }
        now = timer_get_ms();
        p = xy_pos(i);
        if (p != last) { last = p; tlast = now; }
        g_xy_home_moved = (last > start) ? (last - start) : (start - last);
        if (g_xy_home_moved >= max_counts)  { r = XY_HOME_DISTANCE; break; }
        if ((now - tlast) >= still_ms)      { r = XY_HOME_STALL; break; }
        if ((now - t0) >= timeout_ms)       { r = XY_HOME_TIMEOUT; break; }
    }
    xy_out(i, 0);
    {
        uint32_t tb = timer_get_ms();
        while ((timer_get_ms() - tb) < 100U) { APP_ServiceSerialOnly(); }
    }
    xy_coast(i);
    return r;
}

/* X home: right to the end stop at 35 %, then 2 mm back. */
static bool xy_home_x(void)
{
    int r;
    int32_t moved;
    g_xy_hold = true;
    xy_coast(XY_X);
    r = xy_home_drive(XY_X, true, 35, 40000, 150U, 30000U);
    moved = g_xy_home_moved;
    if ((r == XY_HOME_STALL) && (moved >= 40))
    {
        r = xy_home_drive(XY_X, false, 25, 188, 300U, 3000U);       /* back off 2 mm (94 counts/mm) */
        if (r == XY_HOME_DISTANCE) { r = XY_HOME_STALL; }           /* ok */
        else { r = XY_HOME_TIMEOUT; }
    }
    else if (r == XY_HOME_STALL) { r = XY_HOME_TIMEOUT; }           /* never moved */
    HAL_MOTOR_X.rel_pos_th = xy_pos(XY_X);
    g_xy_hold = false;
    return r == XY_HOME_STALL;
}

/* ---------------------------------------------------------------- HAL API */
void hal_motor_driver_init(void) { tool_init(); xy_init(); }
void hal_motor_driver_deinit(void)
{
    xy_coast(XY_X); xy_coast(XY_Y);
    tool_stop();
    tool_enable(EA2_PEN, false);
    tool_enable(EA2_BLADE, false);
}
void hal_motor_set_step_period(hal_motor_driver_t *motor, uint32_t period_ms) { (void)motor; (void)period_ms; }
void hal_motor_step_late(hal_motor_driver_t *motor) { (void)motor; }
/* 1 ms timer interrupt: takes the newest U101 counts (read in the main loop) and runs the X/Y
 * servo once per new reading. No reading for 20 ms while a motor is driven: coast it. */
static bool xy_tick_body(void)         /* true: a new reading was used */
{
    int32_t x, y;
    ea2_u101_fast = g_xy_hold || g_xy_active[XY_X] || g_xy_active[XY_Y];
    if (!ea2_u101_counts(&x, &y))
    {
        if (g_xy_ready && !g_xy_hold && (++g_xy_stale >= 20U))
        {
            if (g_xy_active[XY_X]) { xy_coast(XY_X); }
            if (g_xy_active[XY_Y]) { xy_coast(XY_Y); }
        }
        return false;
    }
    g_xy_stale = 0;
    {
        HAL_MOTOR_X.rel_pos = x;            /* count up = right = CW */
        HAL_MOTOR_Y.rel_pos = -y;           /* count up = feed in = CCW */
        if (!g_xy_ready)
        {
            HAL_MOTOR_X.rel_pos_th = HAL_MOTOR_X.rel_pos;
            HAL_MOTOR_Y.rel_pos_th = HAL_MOTOR_Y.rel_pos;
            g_xy_ready = true;
        }
    }
    if (!g_xy_ready || g_xy_hold) { return true; }
    xy_servo_one(XY_X);
    xy_servo_one(XY_Y);
    return true;
}

/* 1 ms timer interrupt: newest counts -> servo, then start the next U101 read (it completes in the
 * background, ready for the next tick). */
void hal_motor_servo_tick(void)
{
    /* A reading takes ~0.9 ms: started on the tick after the servo ran, it is fresh for the next one. */
    if (!xy_tick_body()) { ea2_u101_kick(); }
}
bool hal_motor_servo_active(void) { return g_xy_ready; }
void hal_motor_abort_all(void) { xy_coast(XY_X); xy_coast(XY_Y); tool_stop(); }
bool hal_motor_mat_present(void) { return true; }
bool hal_motor_tool_home(int32_t x_steps, int32_t z_steps) { (void)x_steps; (void)z_steps; return true; }
void hal_motor_gear_steer(float deg, bool in_material, float lift_mm) { (void)deg; (void)in_material; (void)lift_mm; }

bool hal_motor_home(uint8_t mask)
{
    bool ok = true;
    if (mask & (1U << Z_AXIS))
    {
        char hb[112];
        ok = tool_home();
        settings.steps_per_mm[Z_AXIS] = DEFAULT_A_STEPS_PER_MM;
        settings.max_rate[Z_AXIS] = EXPLORE3_Z_RATE_A;
        settings.acceleration[Z_AXIS] = EXPLORE3_Z_ACCEL_A;
        snprintf(hb, sizeof(hb), "[MSG:Clamp home %s, steps up A=%lu B=%lu]", ok ? "ok" : "FAILED",
                 (unsigned long)g_tool_home_steps[EA2_PEN], (unsigned long)g_tool_home_steps[EA2_BLADE]);
        printString(hb); printString(EA2_EOL);
    }
    if (ok && (mask & (1U << X_AXIS)))
    {
        if (!g_xy_ready)
        {
            printString("[MSG:X home skipped: no encoder counts from U101]"); printString(EA2_EOL);
        }
        else
        {
            ok = xy_home_x();
            printString(ok ? "[MSG:X home ok]" : "[MSG:X home FAILED]"); printString(EA2_EOL);
        }
    }
    return ok;
}

int hal_motor_init(hal_motor_driver_t *motor, hal_motor_mode_t mode)
{
    motor->mode = mode;
    motor->state = HAL_MOTOR_IDLE;
    motor->direction = HAL_MOTOR_STOP;
    motor->current_steps = 0;
    motor->command_steps = 0;
    return 0;
}

int hal_motor_deinit(hal_motor_driver_t *motor)
{
    motor->state = HAL_MOTOR_IDLE;
    return 0;
}

int hal_motor_set_mode(hal_motor_driver_t *motor, hal_motor_mode_t mode)
{
    motor->mode = mode;
    return 0;
}

int hal_motor_set_speed(hal_motor_driver_t *motor, uint32_t speed)
{
    motor->speed = (int)speed;
    return 0;
}

int hal_motor_set_direction(hal_motor_driver_t *motor, hal_motor_direction_t direction)
{
    motor->direction = direction;
    return 0;
}

int hal_motor_step(hal_motor_driver_t *motor, int steps, hal_motor_direction_t direction)
{
    (void)steps;
    /* Tool holders: steppers. CW = Z down. */
    if ((motor == &HAL_MOTOR_TOOL1) || (motor == &HAL_MOTOR_TOOL2))
    {
        tool_step((motor == &HAL_MOTOR_TOOL1) ? EA2_PEN : EA2_BLADE, (direction == HAL_MOTOR_DIR_CW) ? 1 : -1);
        motor->direction = direction;
        motor->state = HAL_MOTOR_IDLE;
        return 0;
    }
    /* X, Y: servo (U101 counts) */
    if (g_xy_ready && ((motor == &HAL_MOTOR_X) || (motor == &HAL_MOTOR_Y)))
    {
        return xy_step(motor, (motor == &HAL_MOTOR_X) ? XY_X : XY_Y, direction);
    }
    /* no encoder counts: nothing moves, reported as finished (same bookkeeping as motor.c) */
    motor->command_steps = 8;
    motor->rel_pos_th += 8 * direction;
    motor->rel_pos = motor->rel_pos_th;
    motor->current_steps = motor->command_steps;
    motor->error_steps = 0;
    motor->direction = HAL_MOTOR_STOP;
    motor->state = HAL_MOTOR_IDLE;
    return 0;
}

void hal_motor_wait(hal_motor_driver_t *motor)
{
    (void)motor;    /* moves complete immediately (tool moves run in the background) */
}

hal_motor_state_t hal_motor_get_state(hal_motor_driver_t *motor)
{
    return motor->state;
}

/* Manual moves (mat warm-up) wait for >500 encoder steps: report them. */
int hal_motor_get_current_steps(hal_motor_driver_t *motor)
{
    if (motor->manual && (motor->direction != HAL_MOTOR_STOP))
    {
        motor->current_steps += 501;
    }
    return motor->current_steps;
}

void hal_motor_stop(hal_motor_driver_t *motor)
{
    if ((motor == &HAL_MOTOR_TOOL1) || (motor == &HAL_MOTOR_TOOL2)) { tool_stop(); }
    if (motor == &HAL_MOTOR_X) { xy_coast(XY_X); }
    if (motor == &HAL_MOTOR_Y) { xy_coast(XY_Y); }
    motor->direction = HAL_MOTOR_STOP;
    motor->state = HAL_MOTOR_IDLE;
}

int hal_motor_set_free(hal_motor_driver_t *motor)
{
    motor->free = true;
    return 0;
}

void hal_motor_set_manual(hal_motor_driver_t *motor, bool manual_mode)
{
    motor->manual = manual_mode;
}

void hal_motor_update_callback(void) {}
void hal_motor_safety_checks(void) {}

/* ---------------------------------------------------------------- Registration marks (print then cut)
 * #YE axis from to [1]: as on the Maker 3 / Explore 3 (sender guide, section 8). axis 0 = X, 1 = Y; from / to
 * in tenths of a mm, pen coordinates. The sensor passes from -> to at 5 mm/s with the scan light on, then the
 * axis returns to where Grbl has it. Reply: [MARK X found edge1 edge2 centre white dark], [MARK X none white
 * dark], [MARK refused], [MARK refused range] or [MARK X error n]; no "ok". A 4th argument 1 also prints the
 * readings as [YP pos v v ...] (position of the first in 1/100 mm, pen coordinates; 8 per line).
 * #YZ: [YZ dark light]: the sensor with the scan light off and on, nothing moves.
 * Light: on while RB14 and RC15 are both held low. Sensor: AN15 (RB15), about 10 over white and 995 over
 * black; reported as 1023 - reading, so white is the high one as on the other machines. */
#define EA2_REG_DX_MM   22.99f          /* sensor from pen: 2 mm pen bars scanned both ways 2026-12-12 */
#define EA2_REG_DY_MM   (-0.74f)
#define EA2_REG_N       480
#define EA2_REG_SCAN    5.0f            /* mm/s */
#define EA2_REG_MOVE    25.0f
#define EA2_REG_ACC     100.0f          /* mm/s^2 */

static void reg_light(bool on)
{
    if (on) { LATBbits.LATB14 = 0; TRISBbits.TRISB14 = 0; LATCbits.LATC15 = 0; TRISCbits.TRISC15 = 0; }
    else    { pen_sense(false); TRISCbits.TRISC15 = 1; }
}

static uint16_t reg_read(void)              /* one conversion, about 10 us; white high */
{
    uint16_t n;
    AD1CON1bits.DONE = 0; AD1CON1bits.SAMP = 1;
    for (n = 0; (n < 2000u) && !AD1CON1bits.DONE; n++) { }
    return (uint16_t)(1023u - (ADC1BUF0 & 0x3FFu));
}

static void reg_adc(bool on)
{
    TRISBbits.TRISB15 = 1;
    if (on)
    {
        AD1PCFGLbits.PCFG15 = 0;
        AD1CON1 = 0x00E0; AD1CON2 = 0; AD1CON3 = 0x0F02; AD1CSSL = 0; AD1CHS = 15;
        AD1CON1bits.ADON = 1;
    }
    else { AD1CON1bits.ADON = 0; AD1PCFGLbits.PCFG15 = 1; }
}

static bool reg_wait(uint32_t ms)           /* false: reset asked */
{
    uint32_t t = timer_get_ms();
    while ((timer_get_ms() - t) < ms) { APP_ServiceSerialOnly(); if (sys_rt_exec_state & EXEC_RESET) { return false; } }
    return true;
}

/* Readings of one pass, averaged over short stretches: position (counts from the start) and reading. */
static int16_t  g_reg_p[EA2_REG_N], g_reg_v[EA2_REG_N];
static int16_t  g_reg_n, g_reg_bin;
static int32_t  g_reg_p0, g_reg_psum, g_reg_next;
static uint32_t g_reg_vsum;
static uint16_t g_reg_cnt;
static void reg_sample(int i)
{
    int32_t p = xy_pos(i) - g_reg_p0, ap = (p < 0) ? -p : p;
    uint16_t v = reg_read();
    if ((ap >= g_reg_next) && (g_reg_cnt > 0U))
    {
        if (g_reg_n < EA2_REG_N)
        {
            g_reg_p[g_reg_n] = (int16_t)(g_reg_psum / (int32_t)g_reg_cnt);
            g_reg_v[g_reg_n] = (int16_t)(g_reg_vsum / g_reg_cnt);
            g_reg_n++;
        }
        g_reg_psum = 0; g_reg_vsum = 0U; g_reg_cnt = 0U;
        while (g_reg_next <= ap) { g_reg_next += g_reg_bin; }
    }
    if (g_reg_cnt < 2000U) { g_reg_psum += p; g_reg_vsum += v; g_reg_cnt++; }
}

/* Move one axis by whole steps outside Grbl (its position is not changed): + = machine coordinate up.
 * 0 ok, 1 reset asked, 2 the axis did not follow. */
static int reg_move(int i, int32_t steps, float mm_s, bool sample)
{
    hal_motor_driver_t *m = (i == XY_X) ? &HAL_MOTOR_X : &HAL_MOTOR_Y;
    const float spm = settings.steps_per_mm[(i == XY_X) ? X_AXIS : Y_AXIS];
    hal_motor_direction_t d = (steps > 0) ? HAL_MOTOR_DIR_CCW : HAL_MOTOR_DIR_CW;
    int32_t left = (steps < 0) ? -steps : steps, e;
    const float total = (float)left, vmax = mm_s * spm / 1000.0f, a = EA2_REG_ACC * spm / 1.0e6f;   /* steps, ms */
    float s = 0.0f, v = 0.0f;
    const int32_t all = left;
    uint32_t t = timer_get_ms();

    while (left > 0)
    {
        uint32_t now = timer_get_ms();
        APP_ServiceSerialOnly();
        if (sys_rt_exec_state & EXEC_RESET) { return 1; }
        while (t != now)
        {
            t++;
            if ((v * v) >= (2.0f * a * (total - s))) { v -= a; } else if (v < vmax) { v += a; }
            if (v < a) { v = a; }
            if (v > vmax) { v = vmax; }
            s += v;
        }
        while ((left > 0) && (s >= (float)(all - left + 1)))
        {
            IEC0bits.T1IE = 0; Nop(); Nop();
            (void)xy_step(m, i, d);
            IEC0bits.T1IE = 1;
            left--;
        }
        if (!g_xy_active[i] && (left < all)) { return 2; }   /* the servo gave up (following error) */
        if (sample) { reg_sample(i); }
    }
    t = timer_get_ms();                         /* settle (the servo holds for 400 ms after the last step) */
    while ((timer_get_ms() - t) < 250U)
    {
        APP_ServiceSerialOnly();
        if (sys_rt_exec_state & EXEC_RESET) { return 1; }
        if (sample) { reg_sample(i); }
    }
    e = m->rel_pos_th - xy_pos(i);
    return ((e > 40) || (e < -40)) ? 2 : 0;
}

static void reg_fmt(char *b, size_t n, float mm)      /* 2 decimals, no float printf */
{
    int32_t h = (int32_t)(mm * 100.0f + ((mm < 0.0f) ? -0.5f : 0.5f));
    uint32_t u = (uint32_t)((h < 0) ? -h : h);
    snprintf(b, n, "%s%lu.%02lu", (h < 0) ? "-" : "", (unsigned long)(u / 100U), (unsigned long)(u % 100U));
}

void hal_motor_y_cmd(const char *line)
{
    char out[96], e1[14] = "-", e2[14] = "-", cc[14] = "-";
    uint32_t a[4] = { 0, 0, 0, 0 };
    uint8_t n = 0;
    const char *p = line + 3;
    int i, r;
    float off, spm, cur, from, to, at0 = 0.0f, edge1 = 0.0f, edge2 = 0.0f;
    int32_t s1, s2;
    int16_t k, white = 0, dark = 1023, thr;
    bool have1 = false, have2 = false;
    char ax;

    while (*p && (n < 4U))
    {
        while (*p == ' ') { p++; }
        if ((*p < '0') || (*p > '9')) { break; }
        while ((*p >= '0') && (*p <= '9')) { a[n] = a[n] * 10U + (uint32_t)(*p - '0'); p++; }
        n++;
    }
    if ((line[2] == 'Z') || (line[2] == 'z'))
    {
        uint32_t v0 = 0U, v1 = 0U;
        if ((sys.state != STATE_IDLE) || plan_get_current_block()) { printString("[YZ refused]"); printString(EA2_EOL); return; }
        reg_adc(true);
        (void)reg_wait(50U); for (k = 0; k < 64; k++) { v0 += reg_read(); }
        reg_light(true);
        (void)reg_wait(100U); for (k = 0; k < 64; k++) { v1 += reg_read(); }
        reg_light(false); reg_adc(false);
        snprintf(out, sizeof(out), "[YZ %lu %lu]", (unsigned long)(v0 / 64U), (unsigned long)(v1 / 64U));
        printString(out); printString(EA2_EOL);
        return;
    }
    if ((line[2] != 'E') && (line[2] != 'e'))
    {
        printString("[Y? Explore Air 2: #YE axis from to [1] | #YZ]"); printString(EA2_EOL);
        return;
    }
    if ((n < 3U) || (a[0] > 1U) || (sys.state != STATE_IDLE) || plan_get_current_block() || !g_xy_ready)
    {
        printString("[MARK refused]"); printString(EA2_EOL);
        return;
    }
    i = (a[0] == 0U) ? XY_X : XY_Y; ax = (i == XY_X) ? 'X' : 'Y';
    off = (i == XY_X) ? EA2_REG_DX_MM : EA2_REG_DY_MM;
    k = (i == XY_X) ? X_AXIS : Y_AXIS;
    spm = settings.steps_per_mm[k];
    cur = (float)(sys_position[k] + st_carriage_offset_steps((uint8_t)k)) / spm;      /* carriage */
    from = ((float)a[1] / 10.0f) + off; to = ((float)a[2] / 10.0f) + off;
    if ((a[1] == a[2]) || (fabsf(to - from) > 60.05f) ||
        ((i == XY_X) && ((from < 0.0f) || (to < 0.0f) || (from > 325.0f) || (to > 325.0f))) || (from < -5.0f) || (to < -5.0f))
    {
        printString("[MARK refused range]"); printString(EA2_EOL);
        return;
    }
    s1 = (int32_t)floorf((from - cur) * spm + 0.5f);
    s2 = (int32_t)floorf((to - from) * spm + 0.5f);
    {
        hal_motor_driver_t *m = (i == XY_X) ? &HAL_MOTOR_X : &HAL_MOTOR_Y;
        r = (s1 != 0) ? reg_move(i, s1, EA2_REG_MOVE, false) : 0;
        if (r == 0)
        {
            /* reference: the commanded place, so a standing error of a few counts is measured, not added */
            g_reg_p0 = m->rel_pos_th;
            at0 = cur + (float)s1 / spm;
            g_reg_bin = (int16_t)((((s2 < 0) ? -s2 : s2) * 8) / (EA2_REG_N - 10)) + 1;
            if (g_reg_bin < 10) { g_reg_bin = 10; }
            g_reg_n = 0; g_reg_psum = 0; g_reg_vsum = 0U; g_reg_cnt = 0U; g_reg_next = g_reg_bin;
            reg_adc(true); reg_light(true);
            r = reg_wait(100U) ? reg_move(i, s2, EA2_REG_SCAN, true) : 1;
            reg_light(false); reg_adc(false);
            if (r == 0) { r = reg_move(i, -(s1 + s2), EA2_REG_MOVE, false); }
        }
    }
    if (r == 1) { return; }                             /* Ctrl-X: Grbl resets and says so */
    if (r != 0)
    {
        snprintf(out, sizeof(out), "[MARK %c error %d]", ax, r);
        printString(out); printString(EA2_EOL);
        mc_reset();
        return;
    }
    /* machine coordinate up = counts down, on both axes */
#define REG_AT(j) (at0 - ((float)g_reg_p[j] / (8.0f * spm)) - off)
    if ((n >= 4U) && (a[3] == 1U))
    {
        for (k = 0; k < g_reg_n; k++)
        {
            if ((k & 7) == 0)
            {
                snprintf(out, sizeof(out), "[YP %ld", (long)(REG_AT(k) * 100.0f)); printString(out);
            }
            snprintf(out, sizeof(out), " %d", g_reg_v[k]); printString(out);
            if (((k & 7) == 7) || (k == g_reg_n - 1)) { printString("]"); printString(EA2_EOL); (void)reg_wait(5U); }
        }
    }
    for (k = 0; k < g_reg_n; k++)
    {
        if (g_reg_v[k] > white) { white = g_reg_v[k]; }
        if (g_reg_v[k] < dark)  { dark = g_reg_v[k]; }
    }
    if ((g_reg_n < 10) || (white < 50) || (((int32_t)(white - dark) * 10) < ((int32_t)white * 3)))
    {
        snprintf(out, sizeof(out), "[MARK %c none %d %d]", ax, white, dark);
        printString(out); printString(EA2_EOL);
        return;
    }
    thr = (int16_t)((white + dark) / 2);
    for (k = 1; k < g_reg_n; k++)
    {
        const int16_t v0 = g_reg_v[k - 1], v1 = g_reg_v[k];
        if ((!have1 && (v0 >= thr) && (v1 < thr)) || (have1 && !have2 && (v0 < thr) && (v1 >= thr)))
        {
            const float x0 = REG_AT(k - 1), x1 = REG_AT(k);
            const float at = x0 + ((float)(thr - v0) / (float)(v1 - v0)) * (x1 - x0);
            if (!have1) { edge1 = at; have1 = true; } else { edge2 = at; have2 = true; }
        }
    }
    if (have1) { reg_fmt(e1, sizeof(e1), edge1); }
    if (have2) { reg_fmt(e2, sizeof(e2), edge2); reg_fmt(cc, sizeof(cc), (edge1 + edge2) / 2.0f); }
    snprintf(out, sizeof(out), "[MARK %c found %s %s %s %d %d]", ax, e1, e2, cc, white, dark);
    printString(out); printString(EA2_EOL);
}

#endif /* BOARD_EA2 */
