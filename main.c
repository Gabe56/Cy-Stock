#include "movement.h"
#include "scanning.h"
#include "open_interface.h"
#include <math.h>
#include <stdio.h>
#include "uart.h"
#include "ir.h"
#include "servo.h"
#include "ping.h"
#include "cliff.h"

State* robot_state = &robotPose;
int main() {
    oi_t* sensor_data = oi_alloc();
    oi_init(sensor_data);
    scanning_init(robot_state);
    int prev_fr = 0;
    int prev_fl = 0;
    int prev_r = 0;
    int prev_l = 0;
    // ping_calibrate();
    while(1) {
        char byte = uart_receive();

        if(byte == 'w') {
            moveForward(sensor_data, 10, 100, 1);
        }

        if(byte == 's') {
            moveForward(sensor_data, -10, -100, 1);
        }

        if(byte == 'a') {
            turnDegrees(sensor_data, 90);
        }

        if(byte == 'd') {
            turnDegrees(sensor_data, -90);
        }

        if(byte == 't'){
            // toggle between auto and manual
        }

        if(byte == 'h') {
            int len = 0;
            Object objs[MAX_OBJECTS];
            scanning_raw_scan();
            scanning_plot_data();
            scanning_parse_objects(objs, &len);
            Shelf shelf = scanning_create_shelf_from_objects(objs, len);
            if(shelf.full_state == NONE) {
                lcd_printf("No shelf");
                continue;
            };

            
            MoveStatus status = moveToPoint(sensor_data, shelf.robot_target_pos, 100, 0);
            float angle = atan2(shelf.pos.y - shelf.robot_target_pos.y, shelf.pos.x - shelf.robot_target_pos.x) * (180.0 / M_PI);
            turnGlobalHeading(sensor_data, angle);
            shelf.full_state = scanning_height_scan(90, &shelf);
            char* fullness = fullness_as_string(shelf.full_state);
            lcd_printf("target x: %.1f, target y: %.1f, shelf fullness: %s", shelf.pos.x, shelf.pos.y, fullness);
        }

        //manual movement
        if(byte == 'w'){
            moveForward(sensor_data, 10, 100, 1);
            uart_send_robot_state(robot_state);
        }
        else if(byte == 's'){
            moveForward(sensor_data, -10, -100, 0);
            uart_send_robot_state(robot_state);
        }
        else if(byte == 'a'){
            turnDegrees(sensor_data, 45);
            uart_send_robot_state(robot_state);
        }
        else if(byte == 'd'){
            turnDegrees(sensor_data, -45);
            uart_send_robot_state(robot_state);
        }

        cliff_update(sensor_data);

        cliff_values status = cliff_status();

        if (status.front_right == BLACK && !prev_fr) {
            uart_send_str("BLACK,FR\n");
            }
            prev_fr = (status.front_right == BLACK);

        if (status.front_left == BLACK && !prev_fl) {
            uart_send_str("BLACK,FL\n");
            }
            prev_fl = (status.front_left == BLACK);

        if (status.right == BLACK && !prev_r) {
            uart_send_str("BLACK,R\n");
            }
            prev_r = (status.right == BLACK);

        if (status.left == BLACK && !prev_l) {
            uart_send_str("BLACK,L\n");
            }
            prev_l = (status.left == BLACK);

    }
}

