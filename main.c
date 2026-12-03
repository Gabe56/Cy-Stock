#include "scanning.h"
#include "geometry.h"
#include "uart.h"
#include "ir.h"
#include "servo.h"
#include "ping.h"
#include "movement.h"
#include "open_interface.h"
#include <stdio.h>

State robot_state = {{0, 0}, 0.0};
char str[50];

int main() {
    oi_t *sensor_data = oi_alloc();
    oi_init(sensor_data);
    scanning_init(&robot_state);

    while(1) {
        char byte = uart_receive();

        if(byte == 'w') {
            moveForward(sensor_data, 10, 100, 0);
        }

        else if(byte == 's') {
            moveForward(sensor_data, -10, -100, 0);
        }

        else if(byte == 'a') {
            turnDegrees(sensor_data, 90);
        }

        else if(byte == 'd') {
            turnDegrees(sensor_data, -90);
        }

        else if(byte == 'h') {
            int len = 0;
            Object objs[10];

            scanning_raw_scan();
            scanning_plot_data();
            scanning_parse_objects(objs, &len);

            Shelf shelf = scanning_create_shelf_from_objects(objs, len);

            if(shelf.state == NONE) {
                uart_sendStr("No shelf\n");
                continue;
            }
            sprintf(str, "%.1f,%.1f\n", shelf.robot_target_pos.x, shelf.robot_target_pos.y);
            uart_sendStr(str);
        }
    }
}
