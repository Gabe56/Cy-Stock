#include "movement.h"
#include "open_interface.h"
#include <math.h>
#include <stdio.h>
#include "uart.h"
#include "ir.h"
#include "servo.h"
#include "ping.h"

State robot_state = {{0, 0}, 0.0};
int main() {
    scanning_init(&robot_state);
    // ping_calibrate();
    while(1) {
        char byte = uart_receive();
        if(byte == 'h') {
            int len = 0;
            Object objs[MAX_OBJECTS];
            scanning_clean_scan();
            scanning_plot_data();
            scanning_parse_objects(objs, &len);
            Shelf shelf = scanning_create_shelf_from_objects(objs, len);
            if(shelf.state == NONE) {
                lcd_printf("No shelf");
                continue;
            };
            lcd_printf("target x: %.1f, target y: %.1f", shelf.pos.x, shelf.pos.y);
        }
    }
}

