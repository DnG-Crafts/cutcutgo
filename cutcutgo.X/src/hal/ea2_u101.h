/*
 * ea2_u101.h - Cricut Explore Air 2: U101 (PIC16LF1823 running cutcutgo-bl's explore_air2/u101/u101.c) and the board
 * power pins around it.
 *
 *   PIC24 RG7 (pin 5)   high = U101 runs (it is held off while low)
 *   PIC24 RG8 (pin 6)   high = encoder power (P100)
 *   PIC24 RD0 (pin 46)  not U101: power switch of the Bluetooth module (bluetooth_ea2.c)
 *   PIC24 RE6 (pin 2)   I2C SCL to U101 RC0, RE7 (pin 3) SDA to U101 RC1; U101 is slave 0x30
 *
 * U101 counts the X encoder (its "enc2", RA5/RA4) and the Y encoder ("enc1", RA2/RC2) and drives
 * the power ring (white RC3, red RC4; white wins) and the white Load LED (RC5).
 * The bus is the PIC24's I2C3 module (RE6 = SCL3, RE7 = SDA3), run in the background by its
 * interrupt; ea2_u101_kick() starts a transfer from the 1 ms timer interrupt.
 */
#ifndef EA2_U101_H
#define EA2_U101_H

#include <stdint.h>
#include <stdbool.h>

#define EA2_LED_WHITE   0x01u   /* power ring white */
#define EA2_LED_RED     0x02u   /* power ring red (only shows while white is off) */
#define EA2_LED_LOAD    0x04u   /* Load button white */

void ea2_u101_init(void);                   /* power pins on, bus released */
bool ea2_u101_present(void);                /* answered on the last transfer */

/* Lights: the request is remembered and sent by the next tick. */
void ea2_u101_leds_request(uint8_t mask);
uint8_t ea2_u101_leds_requested(void);
void ea2_u101_service(void);                /* kept for the main loop; does nothing now */
void ea2_u101_kick(void);                   /* 1 ms timer interrupt: start the next transfer */

/* Any context: latest counts (U101, x4). Returns true once per new reading (for one consumer). */
bool ea2_u101_counts(int32_t *x, int32_t *y);
extern volatile bool ea2_u101_fast;          /* set while X/Y run or home: read every 1 ms, else every 20 ms */
void ea2_u101_yield(void);                  /* app: polls USB (used in the holders' busy-wait delays) */

#endif /* EA2_U101_H */
