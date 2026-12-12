#include "led.h"
#if defined(BOARD_EA2)
#include "hal/ea2_u101.h"
#endif

typedef enum {
    LED_SOLID,
    LED_BLINK
} led_mode_t;

typedef struct {
    uint8_t gpio;
    bool state;
    led_mode_t mode;
} led_t;

static led_t g_leds[LED_MAX_ID] = {
    {GPIO_LED_LOGO, 0, LED_SOLID},
    {GPIO_LED_PAUSE, 0, LED_SOLID},
    {GPIO_LED_UPDOWN, 0, LED_SOLID},
    {GPIO_LED_PWR_WHITE, 0, LED_SOLID},
    {GPIO_LED_PWR_RED, 0, LED_SOLID},
    {GPIO_LED_PWR_BLUE, 0, LED_SOLID}
};

static uint32_t g_led_elapsed_ms = 0;

void led_init(void)
{
    int i;
    
#if defined(BOARD_EA2)
    AD1PCFGL = 0xFFFF;   /* every pin digital (RB10/RB11 are analog at reset) */
    AD1PCFGH = 0xFFFF;
#elif defined(BOARD_MAKER3) && !defined(BOARD_MAKER1)   /* PIC32MK boards */
    /* Make every LED pin digital (ANSELxCLR; ports repeat every 0x100 bytes). */
    for (i=0; i<LED_MAX_ID; i++)
    {
        uint32_t port = ((uint32_t)g_leds[i].gpio) >> 4;
        *(volatile uint32_t *)((uint32_t)&ANSELA + (port * 0x100U) + 0x04U) = (1UL << (g_leds[i].gpio & 0x0FU));
    }
#else
    /* Force RE4 to digital I/O. */
    ANSELEbits.ANSE4 = 0;
#endif
    
    /* Initialize LEDs */
    for (i=0; i<LED_MAX_ID; i++)
    {
        GPIO_PinOutputEnable(g_leds[i].gpio);
        GPIO_PinClear(g_leds[i].gpio);
    }
}

static int led_map(int led_id) { return led_id; }

/* Explore Air 2: the power ring's white and red and the Load light are driven by U101. Their state is kept here and
 * handed to U101 by the main loop (ea2_u101_service), so this is safe from the timer interrupt. */
#if defined(BOARD_EA2)
static void ea2_ring_update(void)
{
    uint8_t m = (uint8_t)(ea2_u101_leds_requested() & (uint8_t)~(EA2_LED_WHITE | EA2_LED_RED | EA2_LED_LOAD));
    if (g_leds[LED_POWER_WHITE].state) { m |= EA2_LED_WHITE; }
    if (g_leds[LED_POWER_RED].state)   { m |= EA2_LED_RED; }
    if (g_leds[LED_UPDOWN].state)      { m |= EA2_LED_LOAD; }      /* lit = mat loaded */
    ea2_u101_leds_request(m);
}
#define EA2_RING(id) (((id) == LED_POWER_WHITE) || ((id) == LED_POWER_RED) || ((id) == LED_UPDOWN))
#endif

/* LED API */
void led_set(int led_id)
{
    led_id = led_map(led_id);
    if ((led_id >= 0) && (led_id < LED_MAX_ID))
    {
        GPIO_PinSet(g_leds[led_id].gpio);
        g_leds[led_id].state = true;
#if defined(BOARD_EA2)
        if (EA2_RING(led_id)) { ea2_ring_update(); }
#endif
    }
}

void led_clear(int led_id)
{
    led_id = led_map(led_id);
    if ((led_id >= 0) && (led_id < LED_MAX_ID))
    {
        GPIO_PinClear(g_leds[led_id].gpio);
        g_leds[led_id].state = false;
#if defined(BOARD_EA2)
        if (EA2_RING(led_id)) { ea2_ring_update(); }
#endif
    }
}

void led_toggle(int led_id)
{
    led_id = led_map(led_id);
    if ((led_id >= 0) && (led_id < LED_MAX_ID))
    {
        GPIO_PinToggle(g_leds[led_id].gpio);
        g_leds[led_id].state = !g_leds[led_id].state;
#if defined(BOARD_EA2)
        if (EA2_RING(led_id)) { ea2_ring_update(); }
#endif
    }
}

void led_blink_mode(int led_id)
{
    led_id = led_map(led_id);
    if ((led_id >= 0) && (led_id < LED_MAX_ID))
    {
        g_leds[led_id].mode = LED_BLINK;
    }
}

void led_normal_mode(int led_id)
{
    led_id = led_map(led_id);
    if ((led_id >= 0) && (led_id < LED_MAX_ID))
    {
        g_leds[led_id].mode = LED_SOLID;
    }
}

/**
 * Set front panel logo LED state.
 * @param enable    true to switch on, false to switch off
 */

void led_set_logo(bool enable)
{
    if (enable) {
        led_set(LED_LOGO);
    } else {
        led_clear(LED_LOGO);
    }
}


/**
 * Set front panel pause LED state.
 * @param enable    true to switch on, false to switch off
 */

void led_set_pause(bool enable)
{
    if (enable) {
        led_set(LED_PAUSE);
    } else {
        led_clear(LED_PAUSE);
    }
}


/**
 * Set front panel power LED state.
 * @param blue  true to switch on the power blue LED, false to switch off.
 * @param white true to switch on the power white LED, false to switch off.
 * @param red   true to switch on the power red LED, false to switch off.
 */

void led_set_power(bool blue, bool white, bool red)
{
#if defined(BOARD_EA2)
    if (blue) { white = false; }   /* one colour at a time on the ring */
#endif
    /* Red */
    if (red) {
        led_set(LED_POWER_RED);
    } else {
        led_clear(LED_POWER_RED);
    }

    /* White */
    if (white) {
        led_set(LED_POWER_WHITE);
    } else {
        led_clear(LED_POWER_WHITE);
    }

    /* Blue */
    if (blue) {
        led_set(LED_POWER_BLUE);
    } else {
        led_clear(LED_POWER_BLUE);
    }
}

/**
 * Set front panel up/down LED state.
 * @param enable    true to switch on, false to switch off
 */

void led_set_updown(bool enable)
{
    if (enable) {
        led_set(LED_UPDOWN);
    } else {
        led_clear(LED_UPDOWN);
    }
}


void led_handle_blink(void)
{
    int i;
    
    /* Increment our counter. */
    g_led_elapsed_ms++;
    
    /* If period is reached, then toggle LEDs. */
    if (g_led_elapsed_ms > LED_BLINK_PERIOD)
    {
        /* Reset our counter. */
        g_led_elapsed_ms = 0;
        
        /* Toggle LED in blink mode. */
        for (i=0; i<LED_MAX_ID; i++)
        {
            if (g_leds[i].mode == LED_BLINK)
            {
                led_toggle(i);
            }
        }
    }
}