#include "hal/timer.h"
#include "hal/led.h"
#include "hal/watchdog.h"
#include "definitions.h"
#include "interrupts.h"
#include "config.h"
#if defined(BOARD_EA2)
#include "hal/button.h"
#include "hal/motor.h"
#endif

volatile uint32_t g_ticks_count;

/* Timers. */
static timerslot_t g_timer_pool[TIMER_POOL_SIZE];

/**
 * @brief   Initialize system timers
 */

void timer_init(void)
{
    int i;
    
    /* Initialize our timers pool. */
    for (i=0; i<TIMER_POOL_SIZE; i++)
    {
        g_timer_pool[i].p_callback = NULL;
        g_timer_pool[i].p_data = NULL;
        g_timer_pool[i].interval = 0;
        g_timer_pool[i].state = TIMER_FREE;
        g_timer_pool[i].stop_ts = 0;
    }
    
#if defined(BOARD_EA2)
    /* Timer1 at 1 kHz: Fcy 16 MHz / 8 = 2 MHz, 2000 counts. Priority 1. */
    T1CON = 0;
    TMR1 = 0;
    PR1 = (uint16_t)((EA2_FCY / 8UL) / 1000UL - 1UL);
    g_ticks_count = 0;
    IPC0bits.T1IP = 1;
    IFS0bits.T1IF = 0;
    IEC0bits.T1IE = 1;
    T1CON = 0x8010;     /* on, 1:8 */
#else
    /* Setup Timer1 (main system timer) */
    T1CON   = 0x0;      // Disable timer 1 when setting it up
    TMR1    = 0;        // Set timer 1 counter to 0

    /* Set up the period. */
    PR1 = (SYS_FREQ / 2) / 1000;

    // Enable Timer1 interrupt
    IPC1SET = 0x00000005; /* Priority: 1, Sub-priority: 1 */
    IFS0 &= ~(1 << 4);
    IEC0 |= (1 << 4);

    /* Init our counter. */
    g_ticks_count = 0;

    // Turn on timer 1
    T1CONbits.TON = 1;
#endif
}

void timer_trigger(void)
{
    int i;
    
    for (i=0; i<TIMER_POOL_SIZE; i++)
    {
        if (g_timer_pool[i].state == TIMER_RUNNING)
        {
            g_timer_pool[i].stop_ts--;
            if (g_timer_pool[i].stop_ts == 0)
            {
                /* Timer is automatically stopped. */
                g_timer_pool[i].state = TIMER_STOPPED;
                
                /* Trigger the associated callback. */
                g_timer_pool[i].p_callback(g_timer_pool[i].p_data);
            }
        }
    }
}

#if defined(BOARD_EA2)
void __attribute__((interrupt, auto_psv)) _T1Interrupt(void)
{
    /* Cleared first: a tick that runs long is followed at once by the next one, not dropped. */
    IFS0bits.T1IF = 0;
    g_ticks_count++;
    timer_trigger();
    hal_motor_servo_tick();
    hal_button_pressed();       /* buttons are polled here (no change-notice interrupt) */
    led_handle_blink();
}
#else
void __ISR(_TIMER_1_VECTOR, ipl1SOFT) Timer1Handler (void) {

    /* Increment our counter. */
    g_ticks_count++;
    
    /* Check our timer slots. */
    timer_trigger();
    
#ifdef BOARD_MAKER3
    /* Motor position servo (1 kHz). */
    hal_motor_servo_tick();
#endif

    /* Run our watchdog. */
    //watchdog_callback();
    
    /* Blink LED if required. */
    led_handle_blink();
    
    /* Clear interrupt flag for Timer1 interrupt. */
    IFS0 &= ~(1 << 4);
} 
#endif /* BOARD_EA2 */


/**
 * @brief   Wait for an number of milliseconds (blocking)
 * 
 * @param   ms  Number of milliseconds to wait
 */
#if defined(BOARD_EA2)
/* 16-bit CPU: a 32-bit count is read in two halves, so read until two reads agree. */
static uint32_t ticks_read(void)
{
    uint32_t a, b;
    do { a = g_ticks_count; b = g_ticks_count; } while (a != b);
    return a;
}

void _delay_ms(uint32_t ms)
{
    uint32_t t0 = ticks_read();
    while ((ticks_read() - t0) < ms) { }
}
#else
void _delay_ms(uint32_t ms)
{
    g_ticks_count = 0;
    while(g_ticks_count < ms);
}
#endif

/**
 * @brief   Retrieve the current number of elapsed milliseconds since boot time
 * 
 * @return  Number of milliseconds elapsed since boot time.
 */

uint32_t timer_get_ms(void)
{
#if defined(BOARD_EA2)
    return ticks_read();
#else
    return g_ticks_count;
#endif
}



int timer_create_timer(uint32_t interval_ms, timerslot_cb_t *p_callback, void *p_data)
{
    int i;
    
    /* Search a free timer in our pool. */
    for (i=0; i<TIMER_POOL_SIZE; i++)
    {
        if (g_timer_pool[i].state == TIMER_FREE)
        {
            g_timer_pool[i].p_callback = p_callback;
            g_timer_pool[i].p_data = p_data;
            g_timer_pool[i].interval = interval_ms;
            g_timer_pool[i].state = TIMER_STOPPED;
            return i;
        }
    }
    
    /* No free timer available. */
    return -1;
}

int timer_set_interval(int timer_id, uint32_t interval)
{
    if ((timer_id >=0) && (timer_id < TIMER_POOL_SIZE))
    {
        g_timer_pool[timer_id].interval = interval;
        
        /* Success. */
        return 0;
    }
    else
    {
        /* Error. */
        return -1;
    }
}

int timer_start_timer(int timer_id)
{
    if ((timer_id >=0) && (timer_id < TIMER_POOL_SIZE))
    {
        if (g_timer_pool[timer_id].state == TIMER_STOPPED)
        {
            /* Compute the stop timestamp in ms. */
            g_timer_pool[timer_id].stop_ts = g_timer_pool[timer_id].interval;
            
            /* Start timer. */
            g_timer_pool[timer_id].state = TIMER_RUNNING;
            
            /* Success. */
            return 0;
        }
        else
        {
            /* Error, timer is already started. */
            return -1;
        }
    }
    else
    {
        /* Error. */
        return -1;   
    }
}

int timer_stop_timer(int timer_id)
{
    if ((timer_id >=0) && (timer_id < TIMER_POOL_SIZE))
    {
        if (g_timer_pool[timer_id].state == TIMER_RUNNING)
        {
            g_timer_pool[timer_id].state = TIMER_STOPPED;

            /* Success. */
            return 0;
        }
        else
        {
            /* Error. */
            return -1;
        }
    }
    else
    {
        /* Error. */
        return -1;
    }
}

int timer_destroy_timer(int timer_id)
{
    if ((timer_id >=0) && (timer_id < TIMER_POOL_SIZE))
    {
        g_timer_pool[timer_id].state = TIMER_FREE;

        /* Success. */
        return 0;
    }
    else
    {
        /* Error. */
        return -1;
    }   
}