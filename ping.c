/*
 * ping.c
 *
 *  Created on: Oct 28, 2026
 *      Author: gapelaez
 */

#include "timer.h"
#include <inc/tm4c123gh6pm.h>
#include "ping.h"
#include "lcd.h"

#define WAIT_TIME 8.0
#define cyc_per_sec 16000000.0
#define PING_TIMEOUT_MS 50 // means it was missed

volatile unsigned int after_rising = 0;
volatile int new_ping = 0;
volatile int ping_length = 0;
volatile unsigned int start_ping_time = 0;
volatile unsigned int end_ping_time = 0;

float distance_measured = 0;

void ping_int() {
    TIMER3_ICR_R |= 0x400;

    if (!after_rising) {
        start_ping_time = TIMER3_TBR_R | (TIMER3_TBPS_R << 16);
        after_rising = 1;
    } else {
        end_ping_time = TIMER3_TBR_R | (TIMER3_TBPS_R << 16);
        after_rising = 0;
        ping_length = (start_ping_time - end_ping_time) & 0xFFFFFF; // hanle wraparound
        TIMER3_IMR_R &= 0xBFF;
        new_ping = 1;
    }
}

void ping_init() {
    SYSCTL_RCGCGPIO_R |= 0x2;
    SYSCTL_RCGCTIMER_R |= 0x8;

    GPIO_PORTB_DEN_R |= 0x8;
    GPIO_PORTB_DIR_R |= 0x8;
    GPIO_PORTB_DATA_R &= 0xFFFFFFF7;  // Drive only PB3 low.
    GPIO_PORTB_AFSEL_R |= 0x8;
    GPIO_PORTB_PCTL_R |= 0x7000;

    TIMER3_CTL_R &= 0xEFF;
    TIMER3_CFG_R |= 0x4;
    TIMER3_TBMR_R |= 0x07;
    TIMER3_CTL_R |= 0xC00;
    TIMER3_TBILR_R = 0xFFFF;
    TIMER3_TBPR_R |= 0xFF;
    TIMER3_CTL_R |= 0x100;
    NVIC_EN1_R |= 0x10;
    IntRegister(INT_TIMER3B, ping_int);
}

void ping_calibrate() {
    ping_init();
    lcd_init();

    while (1) {
        float distance = ping_send();
        char str[50];
        sprintf(str, "distance: %.1f", distance);
        lcd_printf(str);
    }
}

float ping_distance(int cycles) {
    float millis = ((float)cycles / cyc_per_sec) * 1000.0;
    float dist = (millis * 340.0) / 20.0;

    return dist;
}

void ping_send_pulse() {
    GPIO_PORTB_DIR_R |= 0x8;
    GPIO_PORTB_DATA_R |= 0x8;
    timer_waitMicros(WAIT_TIME);
    GPIO_PORTB_DATA_R &= 0xFFFFFFF7;  // Drive only PB3 low.
    GPIO_PORTB_DIR_R &= 0xFFFFFFF7;   // Switch only PB3 to input.
}

float ping_send() {
    GPIO_PORTB_AFSEL_R &= 0xFFFFFFF7;  // Switch only PB3 to GPIO.
    TIMER3_IMR_R &= 0xBFF;
    ping_send_pulse();

    // Restore the timer input on PB3 for echo capture.
    GPIO_PORTB_AFSEL_R |= 0x8;
    TIMER3_ICR_R |= 0x400;
    TIMER3_IMR_R |= 0x400;

    unsigned int start = timer_getMillis();
    while (!new_ping) {
        if (timer_getMillis() - start > PING_TIMEOUT_MS) {
            // no echo: stop capturing and reset the edge state so the next ping starts clean
            TIMER3_IMR_R &= 0xBFF;
            after_rising = 0;
            return PING_NO_ECHO;
        }
    }

    new_ping = 0;
    return ping_distance(ping_length);
}