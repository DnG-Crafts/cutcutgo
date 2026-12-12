/*
 * ea2_u101.c - Cricut Explore Air 2: U101 encoder/LED co-processor on the PIC24's I2C3 module
 * (RE6 = SCL3, RE7 = SDA3). See ea2_u101.h. Protocol (cutcutgo-bl: explore_air2/u101/u101.c):
 *   read: A5, raw pins, Y count (int32 LE), X count (int32 LE), Y errors, X errors (10 used)
 *   write 01: zero the counts;  write 03 <mask>: lights
 *
 * The transfer runs in the background: ea2_u101_kick() (1 ms timer interrupt) starts it and the
 * MI2C3 interrupt steps through start / address / bytes / ACKs / stop, so a reading is never more
 * than ~1 ms old and the main loop and USB are not held up (the old bit-banged read took 3.4 ms in
 * the main loop, giving the servo a reading only every 7-9 ms). U101's MSSP stretches the clock
 * while it handles each byte; the hardware master waits for that by itself.
 * 200 kHz; a stuck transfer resets the module, and repeated failures drop the bus to 100 kHz.
 */
#ifdef BOARD_EA2

#include <xc.h>
#include "hal/ea2_u101.h"

#define U101_ADDR   0x30u
#define NREAD       12u         /* marker, raw pins, Y and X counts, Y and X missed-transition counters */
#define BRG_FAST    61u         /* 250 kHz (Fcy 16 MHz: 16e6/250e3 - 16e6/10e6 - 1): 12 bytes in under 1 ms */
#define BRG_100K    157u

enum { ST_IDLE, ST_START, ST_ADDR, ST_RX, ST_ACK, ST_W1, ST_W2, ST_STOP_RD, ST_STOP_WR, ST_STOP_FAIL };

static volatile uint8_t g_led_req = EA2_LED_WHITE;
static volatile uint8_t g_led_sent = 0xFFu;            /* nothing sent yet */
static volatile bool g_present = false;
static volatile int32_t g_cx[2], g_cy[2];               /* double buffer: the reader takes [g_cidx] */
static volatile uint8_t g_cidx = 0;
static volatile uint16_t g_cseq = 0;
static volatile uint8_t g_st = ST_IDLE;
static volatile uint8_t g_rd;                           /* 1: read, 0: light write */
static volatile uint8_t g_n;
static uint8_t g_b[NREAD];
static volatile uint8_t g_wmask;
static uint8_t g_busy_ticks, g_idle_ticks;
static uint8_t g_fail_run = 0;                         /* failed transfers in a row */
static uint16_t g_brg = BRG_FAST;
volatile bool ea2_u101_fast = false;

/* U101 polls the encoder pins and stops polling while it answers I2C. When both lines of an encoder
 * change in that gap it can't tell the direction: it skips the two counts and adds one to a "missed"
 * counter. Y lost about 11 mm in 100 at 25 mm/s that way (2026-12-12). Put them back here, in the
 * direction the counts are moving. Index 0 = Y (encoder 1), 1 = X (encoder 2). */
static int32_t g_raw_last[2], g_fix[2];
static uint8_t g_miss_last[2];
static int8_t  g_dir[2];
static bool    g_raw_seen = false;

static int32_t fix_count(uint8_t k, int32_t raw, uint8_t miss)
{
    int32_t d = raw - g_raw_last[k];
    uint8_t m = (uint8_t)(miss - g_miss_last[k]);
    if (d > 0) { g_dir[k] = 1; } else if (d < 0) { g_dir[k] = -1; }
    if (g_raw_seen && (m != 0u))
    {
        if (g_dir[k] > 0) { g_fix[k] += 2L * m; } else if (g_dir[k] < 0) { g_fix[k] -= 2L * m; }
    }
    g_raw_last[k] = raw; g_miss_last[k] = miss;
    return raw + g_fix[k];
}

static void i2c_on(void)
{
    IEC5bits.MI2C3IE = 0;
    I2C3CON = 0;
    LATE &= (uint16_t)~0x00C0u; TRISE |= 0x00C0u;       /* the module drives the pins */
    I2C3BRG = g_brg;
    I2C3STAT = 0;
    IFS5bits.MI2C3IF = 0;
    IPC21bits.MI2C3P = 3;                               /* above Timer1 (1) and the holder timer (2) */
    g_st = ST_IDLE;
    I2C3CON = 0x8200u;                                  /* I2CEN, DISSLW */
    IEC5bits.MI2C3IE = 1;
}

void ea2_u101_init(void)
{
    LATE &= (uint16_t)~0x00C0u; TRISE |= 0x00C0u;           /* bus released (pulled up) */
    LATGbits.LATG7 = 1; TRISGbits.TRISG7 = 0;               /* U101 on */
    LATGbits.LATG8 = 1; TRISGbits.TRISG8 = 0;               /* encoder power on */
    g_led_sent = 0xFFu;
    i2c_on();
}

bool ea2_u101_present(void) { return g_present; }
void ea2_u101_leds_request(uint8_t mask) { g_led_req = mask; }
uint8_t ea2_u101_leds_requested(void) { return g_led_req; }
void ea2_u101_service(void) { }

bool ea2_u101_counts(int32_t *x, int32_t *y)
{
    static uint16_t seen;
    uint16_t s = g_cseq;
    uint8_t n = g_cidx;
    *x = g_cx[n]; *y = g_cy[n];
    if (s == seen) { return false; }
    seen = s;
    return true;
}

static volatile bool g_ever = false;                    /* U101 has answered since the start */

static void xfer_good(void)
{
    g_ever = true;
    g_present = true;
    g_fail_run = 0;
}

static void xfer_failed(void)
{
    g_present = false;
    /* The bootloader switches U101 off for a moment at every start, so it may still be starting up
     * (64 ms power-up timer): don't take that for a bad bus. */
    if (++g_fail_run >= (g_ever ? 20u : 250u)) { g_fail_run = 0; g_brg = BRG_100K; i2c_on(); }   /* slow down */
}

/* 1 ms timer interrupt: start the next transfer (a changed light request first, else a reading:
 * every tick while X/Y run, every 20 ms otherwise). */
void ea2_u101_kick(void)
{
    uint8_t want = g_led_req;
    if (g_st != ST_IDLE)
    {
        if (++g_busy_ticks >= 4u) { g_busy_ticks = 0; xfer_failed(); i2c_on(); }    /* stuck */
        return;
    }
    g_busy_ticks = 0;
    if (want != g_led_sent)
    {
        g_rd = 0; g_wmask = want;
    }
    else
    {
        if (!ea2_u101_fast && (++g_idle_ticks < 20u)) { return; }
        g_idle_ticks = 0;
        g_rd = 1;
    }
    g_st = ST_START;
    I2C3CONbits.SEN = 1;
}

void __attribute__((interrupt, auto_psv)) _MI2C3Interrupt(void)
{
    IFS5bits.MI2C3IF = 0;
    if (I2C3STATbits.BCL)                               /* bus collision: give up this transfer */
    {
        I2C3STATbits.BCL = 0;
        g_st = ST_IDLE;
        xfer_failed();
        return;
    }
    switch (g_st)
    {
    case ST_START:
        I2C3TRN = (uint16_t)((U101_ADDR << 1) | (g_rd ? 1u : 0u));
        g_st = ST_ADDR;
        break;
    case ST_ADDR:
        if (I2C3STATbits.ACKSTAT) { I2C3CONbits.PEN = 1; g_st = ST_STOP_FAIL; break; }
        if (g_rd) { g_n = 0; I2C3CONbits.RCEN = 1; g_st = ST_RX; }
        else      { I2C3TRN = 0x03u; g_st = ST_W1; }
        break;
    case ST_RX:
        g_b[g_n++] = (uint8_t)I2C3RCV;
        I2C3CONbits.ACKDT = (g_n >= NREAD) ? 1u : 0u;  /* NACK the last byte */
        I2C3CONbits.ACKEN = 1;
        g_st = ST_ACK;
        break;
    case ST_ACK:
        if (g_n < NREAD) { I2C3CONbits.RCEN = 1; g_st = ST_RX; }
        else             { I2C3CONbits.PEN = 1; g_st = ST_STOP_RD; }
        break;
    case ST_W1:
        if (I2C3STATbits.ACKSTAT) { I2C3CONbits.PEN = 1; g_st = ST_STOP_FAIL; break; }
        I2C3TRN = g_wmask;
        g_st = ST_W2;
        break;
    case ST_W2:
        I2C3CONbits.PEN = 1;
        g_st = I2C3STATbits.ACKSTAT ? ST_STOP_FAIL : ST_STOP_WR;
        break;
    case ST_STOP_RD:
        g_st = ST_IDLE;
        if (g_b[0] != 0xA5u) { xfer_failed(); break; }
        {
            uint8_t n = (uint8_t)(g_cidx ^ 1u);
            g_cy[n] = fix_count(0u, (int32_t)((uint32_t)g_b[2] | ((uint32_t)g_b[3] << 8) | ((uint32_t)g_b[4] << 16) | ((uint32_t)g_b[5] << 24)), g_b[10]);
            g_cx[n] = fix_count(1u, (int32_t)((uint32_t)g_b[6] | ((uint32_t)g_b[7] << 8) | ((uint32_t)g_b[8] << 16) | ((uint32_t)g_b[9] << 24)), g_b[11]);
            g_raw_seen = true;
            g_cidx = n;
            g_cseq++;
        }
        xfer_good();
        break;
    case ST_STOP_WR:
        g_st = ST_IDLE;
        g_led_sent = g_wmask;
        xfer_good();
        break;
    case ST_STOP_FAIL:
    default:
        g_st = ST_IDLE;
        xfer_failed();
        break;
    }
}

#endif /* BOARD_EA2 */
