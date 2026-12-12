/*
 * bluetooth_ea2.c - Bluetooth serial link of the Cricut Explore Air 2 (board HLM-84-102, PIC24FJ128GB106).
 *
 * The module is an RN-42 (Bluetooth Classic only, "CricutAIR2-xxxx"), not the RN4678 of the other machines, but
 * it is used the same way: a paired PC gets a "Standard Serial over Bluetooth" COM port and whatever is sent
 * there comes out of the module's UART, and the other way round. Windows asks for a PIN when pairing.
 * Wiring, found on the machine 2026-12-12:
 *
 *   RD0          module power (P-MOSFET Q800): low = on. Off in the bootloader (pulled up on the board).
 *   RB7 = RP7    U1RX  <- module TXD      115200 8N1
 *   RB6 = RP6    U1TX  -> module RXD
 *   RB8          CTS   -> module: high = the module holds its data back
 *   RB9          RTS   <- module: low = it can take more
 *   RE5          connected, high
 *
 * Received bytes: receive interrupt -> ring buffer -> bt_tasks() -> Grbl, like USB. Replies go to the link that
 * sent the last command. "#Y" lines are collected here and run from the main loop (app_ea2.c).
 */
#if defined(BOARD_EA2)

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include "grbl/grbl/grbl.h"
#include "hal/bluetooth.h"
#include "hal/timer.h"

#define BT_BRG         34U           /* Fcy 16 MHz / (4 * 35) = 114286 (-0.8 %) */
#define BT_RX_N        256U          /* receive ring (power of two: the 8-bit indexes wrap by themselves) */
#define BT_PAUSE_AT    160U          /* CTS high (pause the module) above this many waiting bytes */
#define BT_RESUME_AT   64U
#define BT_CTS         LATBbits.LATB8
#define BT_RTS         PORTBbits.RB9
#define BT_LINK        PORTEbits.RE5

static volatile uint8_t g_rx[BT_RX_N];
static volatile uint8_t g_head, g_tail;
static bool g_owns_tx = false;

static void rx_drain(void)           /* in the interrupt, or with it masked */
{
    while (U1STAbits.URXDA)
    {
        bool bad = U1STAbits.FERR;   /* belongs to the byte about to be read */
        uint8_t c = (uint8_t)U1RXREG, next = (uint8_t)(g_head + 1U);
        if (!bad && (next != g_tail)) { g_rx[g_head] = c; g_head = next; }
    }
    if (U1STAbits.OERR) { U1STAbits.OERR = 0; }
    if ((uint8_t)(g_head - g_tail) >= BT_PAUSE_AT) { BT_CTS = 1; }
}

void __attribute__((interrupt, auto_psv)) _U1RXInterrupt(void)
{
    IFS0bits.U1RXIF = 0;             /* before emptying the FIFO (see bluetooth.c) */
    rx_drain();
}

void bt_init(void)
{
    AD1PCFGL |= 0x03C0U;                                        /* RB6-RB9 digital */
    LATBbits.LATB8 = 0; TRISBbits.TRISB8 = 0;                   /* CTS low: the module may send */
    TRISBbits.TRISB7 = 1; TRISBbits.TRISB9 = 1; TRISEbits.TRISE5 = 1;
    LATDbits.LATD0 = 0; TRISDbits.TRISD0 = 0;                   /* module power on */

    LATBbits.LATB6 = 1; TRISBbits.TRISB6 = 0;
    __builtin_write_OSCCONL(OSCCON & 0xBF);                     /* unlock PPS */
    RPINR18bits.U1RXR = 7;                                      /* U1RX <- RP7 */
    RPOR3bits.RP6R = 3;                                         /* RP6 <- U1TX */
    __builtin_write_OSCCONL(OSCCON | 0x40);

    U1MODE = 0; U1STA = 0; U1BRG = BT_BRG;
    U1MODEbits.BRGH = 1;
    U1MODEbits.UARTEN = 1;
    U1STAbits.UTXEN = 1;
    IPC2bits.U1RXIP = 4;                                        /* above steps (1), holder (2), U101 (3): short */
    IFS0bits.U1RXIF = 0;
    IEC0bits.U1RXIE = 1;
}

bool bt_connected(void) { return BT_LINK != 0; }
bool bt_owns_tx(void) { return g_owns_tx; }

/* Output still queued for the other link is dropped: each link only sees replies to its own commands. */
static void drop_pending_tx(void)
{
    uint8_t c;
    while (serial_get_tx_buffer_count() > 0U) { if (serial_copy_pending_tx(&c, 1) != 1) { break; } }
}

void bt_release_tx(void)
{
    if (g_owns_tx) { drop_pending_tx(); }
    g_owns_tx = false;
}

static void tx_pump(void)
{
    uint8_t c;
    while (!U1STAbits.UTXBF && !BT_RTS && (serial_get_tx_buffer_count() > 0U))
    {
        if (serial_copy_pending_tx(&c, 1) != 1) { break; }
        U1TXREG = c;
    }
}

/* serial_write() found its buffer full: send some of it first (long replies such as "$$"). False: give up. */
bool bt_tx_wait(void)
{
    extern void ea2_u101_yield(void);                           /* polls USB */
    uint32_t n = serial_get_tx_buffer_count(), t0 = timer_get_ms();

    while (g_owns_tx && bt_connected() && ((timer_get_ms() - t0) < 100U))
    {
        tx_pump();
        if (serial_get_tx_buffer_count() < n) { return true; }
        ea2_u101_yield();
    }
    return false;
}

/* Lines: "#Y..." is a firmware command, everything else is for Grbl. Real-time characters always go straight to Grbl. */
enum { LS_START, LS_GRBL, LS_HASH, LS_YCMD };
static uint8_t g_ls = LS_START, g_ylen = 0;
static char g_yline[32];

static bool is_realtime(uint8_t c) { return (c == '?') || (c == '!') || (c == '~') || (c == 0x18U) || (c > 0x7FU); }
static bool is_eol(uint8_t c) { return (c == '\n') || (c == '\r'); }

void bt_tasks(void)
{
    uint8_t buf[32], out[sizeof(buf) + 1U];
    uint16_t n = 0, i, o = 0;
    uint32_t room;

    if (U1STAbits.OERR) { IEC0bits.U1RXIE = 0; rx_drain(); IEC0bits.U1RXIE = 1; }

    if (!bt_connected() && (g_tail == g_head))                  /* link dropped: replies go back to USB */
    {
        if (g_owns_tx) { bt_release_tx(); }
        g_ls = LS_START;
    }

    room = serial_get_rx_buffer_available();
    room = (room > 2U) ? (room - 2U) : 0U;
    while ((n < sizeof(buf)) && (n < room) && (g_tail != g_head)) { buf[n++] = g_rx[g_tail]; g_tail++; }
    if ((n > 0U) && !g_owns_tx) { drop_pending_tx(); g_owns_tx = true; }

    for (i = 0; i < n; i++)
    {
        const uint8_t c = buf[i];

        if (is_realtime(c)) { out[o++] = c; continue; }
        switch (g_ls)
        {
        case LS_START:
            if (c == '#') { g_ls = LS_HASH; break; }
            out[o++] = c;
            g_ls = is_eol(c) ? LS_START : LS_GRBL;
            break;
        case LS_GRBL:
            out[o++] = c;
            if (is_eol(c)) { g_ls = LS_START; }
            break;
        case LS_HASH:
            if ((c == 'Y') || (c == 'y')) { g_yline[0] = '#'; g_yline[1] = 'Y'; g_ylen = 2U; g_ls = LS_YCMD; break; }
            out[o++] = '#';                                     /* not "#Y": Grbl gets both */
            out[o++] = c;
            g_ls = is_eol(c) ? LS_START : LS_GRBL;
            break;
        default:                                                /* LS_YCMD */
            if (!is_eol(c)) { if (g_ylen < (sizeof(g_yline) - 1U)) { g_yline[g_ylen++] = (char)c; } break; }
            g_yline[g_ylen] = 0;
            g_ls = LS_START;
            ea2_y_request(g_yline);
            break;
        }
    }
    if (o > 0U) { (void)serial_on_receive(out, (int)o); }
    if ((uint8_t)(g_head - g_tail) <= BT_RESUME_AT) { BT_CTS = 0; }

    if (g_owns_tx) { tx_pump(); }
}

#endif /* BOARD_EA2 */
