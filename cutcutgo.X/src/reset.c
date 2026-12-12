#include "reset.h"

#if defined(BOARD_EA2)
/* Explore Air 2: a reset goes back to the bootloader, which then waits for the Power button
 * (the machine is "off"). USB is detached first so the PC sees the port go away. */
__attribute__((__noreturn__)) void reset_soft(void)
{
    U1CON = 0;
    U1PWRC = 0;
    __asm__ volatile ("reset");
    while (1) { }
}
#else
__attribute__((__noreturn__)) void reset_soft(void)
{
    /* Software reset */
    SYSKEY = 0x00000000; //write invalid key to force lock
    SYSKEY = 0xAA996655; //write key1 to SYSKEY
    SYSKEY = 0x556699AA; //write key2 to SYSKEY

    /* set SWRST bit to arm reset */
    RSWRSTSET = 1;

    /* read RSWRST register to trigger reset */
    unsigned int dummy;
    dummy = RSWRST;
    dummy++;

    /* prevent any unwanted code execution until reset occurs*/
    while(1);
}
#endif /* BOARD_EA2 */
