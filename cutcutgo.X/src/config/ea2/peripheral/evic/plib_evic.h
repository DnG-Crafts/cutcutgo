/* Explore Air 2: Grbl's short critical sections. DISI holds off every interrupt below priority 7
 * (all of ours); inside an interrupt it changes nothing the main code relies on. */
#ifndef EA2_PLIB_EVIC_H
#define EA2_PLIB_EVIC_H
#include <xc.h>
#define EVIC_INT_Disable()  __builtin_disi(0x3FFF)
#define EVIC_INT_Enable()   (DISICNT = 0)
#endif
