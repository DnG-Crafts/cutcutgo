/*
 * Cricut Explore Air 2 (PIC24FJ128GB106): minimal stand-in for Harmony's plib_gpio.h so the
 * shared HAL code (led.c, button.c) builds. A pin is port * 16 + bit, port A = 0 (as Harmony).
 * GPIO_PIN_NONE is a pin that does nothing (an LED whose driver is not known yet).
 */
#ifndef EA2_PLIB_GPIO_H
#define EA2_PLIB_GPIO_H

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

typedef uint8_t GPIO_PIN;

#define GPIO_PIN_NONE   0xFFu
#define EA2_PIN(port, bit)  ((GPIO_PIN)((port) * 16u + (bit)))
#define GPIO_PIN_RB10   EA2_PIN(1, 10)
#define GPIO_PIN_RB11   EA2_PIN(1, 11)
#define GPIO_PIN_RB12   EA2_PIN(1, 12)
#define GPIO_PIN_RB13   EA2_PIN(1, 13)
#define GPIO_PIN_RC12   EA2_PIN(2, 12)
#define GPIO_PIN_RC14   EA2_PIN(2, 14)
#define GPIO_PIN_RF3    EA2_PIN(5, 3)
#define GPIO_PIN_RG7    EA2_PIN(6, 7)

/* TRISx, PORTx, LATx sit 0, 2 and 4 bytes apart; ports B..G repeat every 8 bytes from TRISB. */
static inline volatile uint16_t *ea2_gpio_reg(GPIO_PIN pin, uint16_t off)
{
    return (volatile uint16_t *)((uint16_t)&TRISB + (uint16_t)(((pin >> 4) - 1u) * 8u) + off);
}

/* Read-modify-writes of LATx/TRISx with interrupts held off (the 1 ms timer blinks LEDs too). */
static inline void ea2_gpio_rmw(GPIO_PIN pin, uint16_t off, uint8_t op)
{
    volatile uint16_t *r;
    uint16_t m, d;
    if (pin == GPIO_PIN_NONE) { return; }
    r = ea2_gpio_reg(pin, off);
    m = (uint16_t)(1u << (pin & 0x0Fu));
    d = DISICNT;
    __builtin_disi(0x3FFF);
    if (op == 0u) { *r &= (uint16_t)~m; } else if (op == 1u) { *r |= m; } else { *r ^= m; }
    DISICNT = d;
}

static inline void GPIO_PinOutputEnable(GPIO_PIN pin) { ea2_gpio_rmw(pin, 0u, 0u); }
static inline void GPIO_PinInputEnable(GPIO_PIN pin)  { ea2_gpio_rmw(pin, 0u, 1u); }
static inline void GPIO_PinClear(GPIO_PIN pin)        { ea2_gpio_rmw(pin, 4u, 0u); }
static inline void GPIO_PinSet(GPIO_PIN pin)          { ea2_gpio_rmw(pin, 4u, 1u); }
static inline void GPIO_PinToggle(GPIO_PIN pin)       { ea2_gpio_rmw(pin, 4u, 2u); }
static inline bool GPIO_PinRead(GPIO_PIN pin)
{
    if (pin == GPIO_PIN_NONE) { return false; }
    return ((*ea2_gpio_reg(pin, 2u) >> (pin & 0x0Fu)) & 1u) != 0u;
}

#endif
