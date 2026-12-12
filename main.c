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

//static variables
State* robot_state = &robotPose;
int new_shelf = 0;
Shelf detected_shelf;
char str[128];


//calibration program for classification
void classification_calibrate() {
    scanning_init(robot_state);
    servo_move(90);

    while(1) {
        //print out ping and ir values
        float ping_val = scanning_ping_median();
        float ir_val = ir_read();
        lcd_printf("PING: %.1f, IR: %.1f", ping_val, ir_val);
    }
}
//test the classification program
void classification_test() {
    scanning_init(robot_state);
    servo_move(90);

    //create testing values
    Point robot_pos = (Point){0, 0};
    Point shelf_pos = (Point){0, 40};
    Shelf shelf = (Shelf){shelf_pos, robot_pos, UNKNOWN};

    while(1) {
        FullState full_state = scanning_height_scan(0, &shelf);
        lcd_printf(fullness_as_string(full_state));
    }
}

int main() {
    oi_t* sensor_data = oi_alloc();
    oi_init(sensor_data);
    // classification_test();
    scanning_init(robot_state);
//    cliff_calibrate(sensor_data);

    // Load Jingle Bells song
    char notes[] = {64, 64, 64, 64, 64, 64, 64, 67, 60, 62, 64};
    char durations[] = {16, 16, 32, 16, 16, 32, 16, 16, 16, 16, 64};
    oi_loadSong(0, 11, notes, durations); //jingle bells...
    oi_play_song(0); //jingle all the way...


    int prev_fr = 0;
    int prev_fl = 0;
    int prev_r = 0;
    int prev_l = 0;
    cliff_init(sensor_data); //init cliff
    while(1) {
        char byte = uart_receive(); //byte from gui
        //manual movement
        if(byte == 'w'){
          moveForward(sensor_data, 10, 100, 1);
          uart_send_robot_state(robot_state);
        }
        if(byte == 's'){
          moveForward(sensor_data, -10, -100, 1);
          uart_send_robot_state(robot_state);
        }
        if(byte == 'a'){
          turnDegrees(sensor_data, 15);
          uart_send_robot_state(robot_state);
        }
        if(byte == 'd'){
          turnDegrees(sensor_data, -15);
          uart_send_robot_state(robot_state);
        }
        if(byte == 'h') {
            //scan and parse data into objects
            int len = 0;
            Object objs[MAX_OBJECTS];
            scanning_clean_scan();
            scanning_plot_data();
            scanning_parse_objects(objs, &len);

            //create a shelf when possible
            Shelf shelf = scanning_create_shelf_from_objects(objs, len);
            if(shelf.full_state == NONE) {
                //no shelf has been detected
                lcd_printf("No shelf");
                continue;
            };
            detected_shelf = shelf;
            new_shelf = 1;
//            sprintf(str, "created shelf: %.1f, %.1f", shelf.pos.x, shelf.pos.y);
//            uart_send_str(str);
        }
        if (byte == 'c'){
            //no shelf to classify
            if(!new_shelf) {
              continue;
            }
            //move to target point to face the shelf correctly
            MoveStatus status = moveToPoint(sensor_data, detected_shelf.robot_target_pos, 100, 0);
            float angle = atan2(detected_shelf.pos.y - detected_shelf.robot_target_pos.y, detected_shelf.pos.x - detected_shelf.robot_target_pos.x) * (180.0 / M_PI);
            turnGlobalHeading(sensor_data, angle);

            //classify shelf and return data to client
            detected_shelf.full_state = scanning_height_scan(90, &detected_shelf);
            char* fullness = fullness_as_string(detected_shelf.full_state);
            sprintf(str, "shelf at x: %.1f, y: %.1f, is classified at fullness: %s", detected_shelf.pos.x, detected_shelf.pos.y, fullness);
            uart_send_str(str);
            new_shelf = 0;
            
        }

    }
}

