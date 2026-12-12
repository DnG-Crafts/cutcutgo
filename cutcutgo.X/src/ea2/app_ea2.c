/*
 * CutcutGo for the Cricut Explore Air 2 (main board HLM-84-102, PIC24FJ128GB106).
 * Runs as an application of its bootloader (code from 0x2000, see cutcutgo-bl: explore_air2/).
 *
 * This file replaces the PIC32 builds' main.c / app.c (Harmony USB stack): its own small USB CDC
 * device (polled, no ping-pong), Grbl's main loop, and the power button.
 *
 * Clock: no crystal. The bootloader runs the 8 MHz FRC into the 96 MHz USB PLL (CPU 32 MHz,
 * Fcy 16 MHz) and trims OSCTUN against the host's 1 ms start-of-frame packets; this keeps trimming.
 */
#include <xc.h>
#include <stdint.h>
#include <string.h>
#include "grbl/grbl/grbl.h"
#include "hal/timer.h"
#include "hal/led.h"
#include "hal/button.h"
#include "hal/motor.h"
#include "hal/ea2_u101.h"
#include "hal/bluetooth.h"
#include "reset.h"

/* ---------- buffer descriptors ---------- */
#define BD_UOWN   0x8000u
#define BD_DTS    0x4000u
#define BD_DTSEN  0x0800u
#define BD_BSTALL 0x0400u
#define BD_PID(s) (((s) >> 10) & 0xFu)
#define PID_SETUP 0xDu

typedef struct { volatile uint16_t stat; volatile uint16_t adr; } bd_t;
static bd_t bdt[3][2] __attribute__((aligned(512)));   /* [endpoint][0 = OUT, 1 = IN] */

static uint8_t ep0_out[64], ep0_in[64], ep2_out[64], ep2_in[64];

/* ---------- descriptors ---------- */
static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
    0xD8, 0x04, 0x0A, 0x00, 0x00, 0x01, 1, 2, 0, 1
};
static const uint8_t cfg_desc[67] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,          /* interface 0: CDC control */
    5, 0x24, 0x00, 0x10, 0x01,                    /* header */
    5, 0x24, 0x01, 0x00, 0x01,                    /* call management */
    4, 0x24, 0x02, 0x02,                          /* ACM */
    5, 0x24, 0x06, 0x00, 0x01,                    /* union */
    7, 5, 0x81, 0x03, 16, 0, 16,                  /* EP1 IN interrupt (never used) */
    9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,           /* interface 1: CDC data */
    7, 5, 0x02, 0x02, 64, 0, 0,                   /* EP2 OUT bulk */
    7, 5, 0x82, 0x02, 64, 0, 0                    /* EP2 IN bulk */
};
static const uint8_t str0[4] = { 4, 3, 0x09, 0x04 };
static const char str1[] = "CutcutGo";
static const char str2[] = "Explore Air 2";

/* ---------- control transfer state ---------- */
static const uint8_t *ctl_ptr;
static uint16_t ctl_left;
static uint8_t  ctl_zlp;          /* a short (zero-length) packet must end the data stage */
static uint8_t  ctl_tog;          /* next EP0 IN data toggle */
static uint8_t  ctl_rx_line;      /* the next EP0 OUT is SET_LINE_CODING's data */
static uint8_t  pend_addr;        /* address to set after the status stage */
static uint8_t  configured;
static uint8_t  ep2_tog;
static uint8_t  line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };   /* 115200 8N1 */
static uint8_t  str_buf[64];
static uint8_t  rx_len;           /* bytes waiting in ep2_out for room in Grbl's buffer (0 = armed) */

static void ep0_out_arm(void)
{
    bdt[0][0].adr = (uint16_t)ep0_out;
    bdt[0][0].stat = BD_UOWN | 64u;
}

static void ep0_in_next(void)
{
    uint16_t n = (ctl_left > 64u) ? 64u : ctl_left;
    if ((n == 0u) && !ctl_zlp) { ctl_ptr = 0; return; }
    memcpy(ep0_in, ctl_ptr, n);
    ctl_ptr += n;
    ctl_left -= n;
    if (n < 64u) { ctl_zlp = 0; }
    bdt[0][1].adr = (uint16_t)ep0_in;
    bdt[0][1].stat = BD_UOWN | BD_DTSEN | (ctl_tog ? BD_DTS : 0u) | n;
    ctl_tog ^= 1u;
}

static void ep0_send(const uint8_t *p, uint16_t len, uint16_t wlen)
{
    if (len > wlen) { len = wlen; }
    ctl_ptr = p;
    ctl_left = len;
    ctl_zlp = (len < wlen) ? 1u : 0u;      /* only needed when the last packet is a full 64 */
    ctl_tog = 1u;
    ep0_in_next();
}

static void ep0_status_in(void)            /* zero-length DATA1 status for a no-data request */
{
    bdt[0][1].adr = (uint16_t)ep0_in;
    bdt[0][1].stat = BD_UOWN | BD_DTSEN | BD_DTS | 0u;
    ctl_ptr = 0;
}

static void ep0_stall(void)
{
    bdt[0][1].stat = BD_UOWN | BD_BSTALL;
}

static void ep2_out_arm(void)
{
    bdt[2][0].adr = (uint16_t)ep2_out;
    bdt[2][0].stat = BD_UOWN | 64u;
    rx_len = 0;
}

static void cdc_configure(void)
{
    U1EP1 = 0x0015;                        /* IN only, handshake, no control */
    U1EP2 = 0x001D;                        /* IN + OUT, handshake, no control */
    bdt[2][1].stat = 0;
    bdt[1][1].stat = 0;
    ep2_tog = 0;
    ep2_out_arm();
    configured = 1;
}

static uint8_t make_string(const char *s)
{
    uint8_t n = 0;
    str_buf[1] = 3;
    while (*s && (n < 31u)) { str_buf[2u + 2u * n] = (uint8_t)*s++; str_buf[3u + 2u * n] = 0; n++; }
    str_buf[0] = (uint8_t)(2u + 2u * n);
    return str_buf[0];
}

static void handle_setup(const uint8_t *s)
{
    uint8_t  rt = s[0], rq = s[1];
    uint16_t val = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
    uint16_t wlen = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
    static uint8_t two[2];

    ctl_rx_line = 0;
    if ((rt & 0x60u) == 0x00u)             /* standard */
    {
        switch (rq)
        {
        case 6:                            /* GET_DESCRIPTOR */
            switch (val >> 8)
            {
            case 1: ep0_send(dev_desc, sizeof dev_desc, wlen); return;
            case 2: ep0_send(cfg_desc, sizeof cfg_desc, wlen); return;
            case 3:
                if ((val & 0xFFu) == 0u) { ep0_send(str0, 4, wlen); return; }
                if ((val & 0xFFu) == 1u) { ep0_send(str_buf, make_string(str1), wlen); return; }
                if ((val & 0xFFu) == 2u) { ep0_send(str_buf, make_string(str2), wlen); return; }
                break;
            }
            break;
        case 5: pend_addr = (uint8_t)(val & 0x7Fu); ep0_status_in(); return;   /* SET_ADDRESS */
        case 9: if (val == 1u) { cdc_configure(); } else { configured = 0; } ep0_status_in(); return;
        case 8: two[0] = configured; ep0_send(two, 1, wlen); return;           /* GET_CONFIGURATION */
        case 0: two[0] = 0; two[1] = 0; ep0_send(two, 2, wlen); return;        /* GET_STATUS */
        case 1: case 3: case 11: ep0_status_in(); return;  /* CLEAR/SET_FEATURE, SET_INTERFACE */
        case 10: two[0] = 0; ep0_send(two, 1, wlen); return;                   /* GET_INTERFACE */
        }
    }
    else if ((rt & 0x60u) == 0x20u)        /* class (CDC) */
    {
        switch (rq)
        {
        case 0x20: ctl_rx_line = 1; return;                 /* SET_LINE_CODING: data follows */
        case 0x21: ep0_send(line_coding, 7, wlen); return;  /* GET_LINE_CODING */
        case 0x22: ep0_status_in(); return;                 /* SET_CONTROL_LINE_STATE */
        case 0x23: ep0_status_in(); return;                 /* SEND_BREAK */
        }
    }
    ep0_stall();
}

static void usb_reset(void)
{
    U1ADDR = 0;
    U1EP0 = 0x000D;                        /* control: handshake, TX, RX */
    U1EP1 = 0; U1EP2 = 0;
    memset((void *)bdt, 0, sizeof bdt);
    ep0_out_arm();
    configured = 0;
    pend_addr = 0;
    ctl_ptr = 0;
    rx_len = 0;
}

/* ---------- clock trim from start-of-frame (Timer2 free-running at Fcy) ---------- */
static uint16_t sof_last, sof_frm;
static uint32_t sof_sum;
static uint8_t  sof_n, sof_seen;
static int8_t   tun;                       /* OSCTUN, signed 6 bit */

static void sof_tick(void)
{
    uint16_t t = TMR2;
    int32_t err;
    uint16_t f = (uint16_t)(U1FRML | ((uint16_t)U1FRMH << 8)) & 0x7FFu;   /* frame number */
    /* Only a gap of exactly one frame is measured: while the CPU was busy (flash writes,
     * long loops) frames go by unseen and TMR2 may wrap, which would pull the trim off. */
    if (!sof_seen || (((uint16_t)(f - sof_frm) & 0x7FFu) != 1u))
    { sof_seen = 1; sof_last = t; sof_frm = f; return; }
    sof_frm = f;
    sof_sum += (uint16_t)(t - sof_last);
    sof_last = t;
    if (++sof_n < 64u) { return; }
    err = (int32_t)sof_sum - 1024000L;                   /* 64 ms at 16 MHz */
    if ((err > 1500) && (tun > -32)) { tun--; }          /* fast by > ~0.15 %: slow down */
    else if ((err < -1500) && (tun < 31)) { tun++; }
    OSCTUN = (uint16_t)tun & 0x3Fu;
    sof_sum = 0;
    sof_n = 0;
}

static void usb_poll(void)
{
    uint16_t ir = U1IR;

    if (ir & 0x0001u) { usb_reset(); U1IR = 0x0001u; return; }       /* bus reset */
    if (ir & 0x0002u) { U1EIR = 0xFFFFu; U1IR = 0x0002u; }           /* error */
    if (ir & 0x0004u) { sof_tick(); U1IR = 0x0004u; }                /* start of frame */
    if (ir & 0x0010u) { U1IR = 0x0010u; }                            /* idle */
    if (ir & 0x0020u) { U1IR = 0x0020u; }                            /* resume */
    if (ir & 0x0080u) { U1EP0bits.EPSTALL = 0; U1IR = 0x0080u; }     /* stall sent */

    while (U1IR & 0x0008u)                 /* transaction done */
    {
        uint16_t st = U1STAT;
        uint8_t ep = (uint8_t)((st >> 4) & 0xFu), in = (uint8_t)((st >> 3) & 1u);
        U1IR = 0x0008u;
        if (ep == 0u)
        {
            if (!in)
            {
                uint16_t bs = bdt[0][0].stat;
                if (BD_PID(bs) == PID_SETUP)
                {
                    uint8_t setup[8];
                    memcpy(setup, ep0_out, 8);
                    bdt[0][1].stat = 0;                        /* drop any IN still queued */
                    ep0_out_arm();
                    handle_setup(setup);
                    U1CONbits.PKTDIS = 0;
                }
                else
                {
                    if (ctl_rx_line)
                    {
                        memcpy(line_coding, ep0_out, 7);
                        ctl_rx_line = 0;
                        ep0_status_in();
                    }
                    ep0_out_arm();
                }
            }
            else
            {
                if (pend_addr) { U1ADDR = pend_addr; pend_addr = 0; }
                if (ctl_ptr) { ep0_in_next(); }
            }
        }
        else if ((ep == 2u) && !in)
        {
            uint8_t n = (uint8_t)(bdt[2][0].stat & 0x7Fu);
            if (n == 0u) { ep2_out_arm(); }
            else { rx_len = n; }       /* handed to Grbl by serial_service(); the endpoint NAKs meanwhile */
        }
    }
}

static void usb_init(void)
{
    T2CON = 0; PR2 = 0xFFFF; TMR2 = 0; T2CON = 0x8000;   /* Fcy, free-running, for the SOF trim */
    tun = (int8_t)(OSCTUN << 10) >> 10;                   /* keep the bootloader's trim */
    U1PWRCbits.USBPWR = 1;
    U1CNFG1 = 0; U1CNFG2 = 0; U1OTGCON = 0;
    U1BDTP1 = (uint16_t)((uint16_t)bdt >> 8);
    U1IR = 0xFFFF; U1EIR = 0xFFFF;
    usb_reset();
    U1CONbits.PKTDIS = 0;
    U1CONbits.USBEN = 1;
}

/* U101 reads take ~2.5 ms: they poll USB between bytes so no SETUP packet is missed. */
void ea2_u101_yield(void) { usb_poll(); }

/* ---------- serial: USB <-> Grbl's ring buffers ---------- */
static char y_line[32];
static volatile bool y_pending = false;

/* A "#Y" line from Bluetooth; one at a time, as on USB. */
void ea2_y_request(const char *line)
{
    if (y_pending) { return; }
    strncpy(y_line, line, sizeof(y_line) - 1u);
    y_line[sizeof(y_line) - 1u] = 0;
    y_pending = true;
}

static void serial_service(void)
{
    usb_poll();
    bt_tasks();
    if (!configured) { return; }

    /* Received packet: give it to Grbl once its buffer has room for all of it (flow control:
     * until then the OUT endpoint stays NAKing, so the PC simply waits). */
    /* "#Y..." at the start of a packet (registration mark scan, hal_motor_y_cmd()) is not for Grbl: kept for
     * the main loop. Ctrl-X etc. sent during a scan still get through below. */
    if ((rx_len >= 3u) && (ep2_out[0] == '#') && (ep2_out[1] == 'Y'))
    {
        bt_release_tx();                   /* replies go back to USB */
        if (!y_pending)
        {
            uint8_t k;
            for (k = 0; (k < rx_len) && (k < sizeof(y_line) - 1u) && (ep2_out[k] != 13) && (ep2_out[k] != 10); k++) { y_line[k] = (char)ep2_out[k]; }
            y_line[k] = 0;
            y_pending = (k >= 3u);
        }
        ep2_out_arm();
    }
    if (rx_len && (serial_get_rx_buffer_available() > rx_len))
    {
        bt_release_tx();
        (void)serial_on_receive(ep2_out, rx_len);
        ep2_out_arm();
    }

    /* Grbl's output: one packet at a time, < 64 bytes so no zero-length packet is ever needed. */
    if (!bt_owns_tx() && !(bdt[2][1].stat & BD_UOWN) && (serial_get_tx_buffer_count() > 0u))
    {
        uint16_t n = (uint16_t)serial_copy_pending_tx(ep2_in, 63);
        if (n)
        {
            bdt[2][1].adr = (uint16_t)ep2_in;
            bdt[2][1].stat = BD_UOWN | BD_DTSEN | (ep2_tog ? BD_DTS : 0u) | n;
            ep2_tog ^= 1u;
        }
    }
}

/* Set while Grbl waits in a blocking loop: only the serial link is serviced then. */
static volatile bool g_serial_only = false;

/* Called from Grbl's blocking loops: keep USB running without re-entering Grbl. */
void APP_ServiceSerialOnly(void)
{
    if (g_serial_only) { return; }
    g_serial_only = true;
    serial_service();
    ea2_u101_service();         /* encoder counts keep flowing while Grbl waits */
    g_serial_only = false;
}

int main(void)
{
    uint32_t power_since = 0;
    bool power_was_down = false;

    AD1PCFGL = 0xFFFF; AD1PCFGH = 0xFFFF;
    ea2_u101_init();            /* U101 (lights, encoders) and encoder power on */
    timer_init();
    led_init();                 /* RB14 (pen sensor / scan light): see pen_sense() in motor_ea2.c */
    button_init();
    hal_motor_driver_init();
    usb_init();
    bt_init();                  /* Bluetooth module on (RN-42) */
    led_set_power(false, true, false);   /* white: firmware running */

    GRBL_Init();

    for (;;)
    {
        if (sys.abort)
        {
            GRBL_Reset();       /* soft reset (Ctrl-X) or other system abort */
        }
        protocol_handler();

        /* Power held 4 s while idle: switch off (back to the bootloader, which waits for Power). */
        if (system_is_idle() && is_power_button_pressed())
        {
            uint32_t now = timer_get_ms();
            if (!power_was_down) { power_was_down = true; power_since = now; }
            else if ((now - power_since) >= 4000UL) { system_set_exec_state_flag(EXEC_SHUTDOWN); }
        }
        else
        {
            power_was_down = false;
        }

        serial_service();
        if (y_pending)
        {
            extern void hal_motor_y_cmd(const char *line);
            char l[sizeof(y_line)];
            memcpy(l, y_line, sizeof(l));
            hal_motor_y_cmd(l);
            y_pending = false;
        }
        ea2_u101_service();     /* lights, encoder counts */
    }
}
