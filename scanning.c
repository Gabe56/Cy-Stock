/*
 * scanning.c
 *
 *  Created on: Oct 9, 2026
 *      Author: gapelaez
 */

#include <ir.h>
#include "servo.h"
#include "ping.h"
#include "movement.h"
#include "geometry.h"
#include "lcd.h"
#include "scanning.h"
#include "uart.h"
#include "Timer.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

//defines for scanning and object detection
#define THRESHOLD 5.0 // threshold for comparing two scans to remove ghost objects
#define LINEAR_MIN_WIDTH 1.5 //any object less is considered noise and will be ignored

#define EDGE_THRESHOLD 6.5 // any object with a linear width less than this is considered an edge (small pole)
#define SHELF_WIDTH_THRESHOLD 50.0 // two edges who are less than this distance apart are considered a shelf

#define SCAN_RESOLUTION 1 //resolution of scan (degrees)
#define IR_MAX_VALID 50 //anything larger will be set to this value

#define MAX_OBJECT_SIZE 40 //any larger object is invalid
#define PING_SAMPLES 5 //number of pings to take per median sample

//store front and back scan
float scan_data_IR[180 / SCAN_RESOLUTION + 1];
float second_scan[180 / SCAN_RESOLUTION + 1];
static char str[128]; //string to hold data to send to gui
float return_data[181]; //used for median filter
float window[3]; //window size for median filter
State* state; //refrence to robot state

// initialize all sensors and peripherals
void scanning_init(State* state_pointer) {
    state = state_pointer;

    lcd_init();
    init_uart(115200);
    ir_init();
    ping_init();
    servo_init();
}

// median of several pings
float scanning_ping_median() {
    float pings[PING_SAMPLES];
    int i;
    for(i = 0; i < PING_SAMPLES; i++) {
        pings[i] = ping_send();
        timer_waitMillis(30); // wait
    }
    ir_sort_float(pings, PING_SAMPLES);
    return pings[PING_SAMPLES / 2];
}

//return object type as a string
char* type_as_string(ObjectType type) {
    switch(type) {
        case EDGE:
            return "EDGE";
            break;
        default:
            return "OTHER";
            break;
    }
}
// return the fullness as a string
char* fullness_as_string(FullState full_state) {
    switch(full_state) {
        case EMPTY:
            return "EMPTY";
            break;
        case FULL:
            return "FULL";
            break;
        case HALF:
            return "HALF";
            break;
        default:
            return "OTHER";
            break;
    }
}
// send to gui
void send_object(Object* obj) {
    char* type_string = type_as_string(obj->type);
    sprintf(str, "%.1f,%.1f,%.1f,%s", obj->pos.x, obj->pos.y, obj->linear_width, type_string);
    uart_send_str(str);
}

// classify object as edge or other based on linear width
void object_classify_edges(Object* obj, Object objs[], int* len) {
    if(*len >= MAX_OBJECTS) {
        return;
    }
    if(obj->linear_width < EDGE_THRESHOLD) {
        obj->type = EDGE;

    } else {
        obj->type = UNKNOWN_TYPE;
    }
    objs[(*len)++] = *obj;
}

// detects an object in the scan data and returns the index of the next sample after the object
int object_detected(int index, Object objs[], int* len, int from_rise) {
    int angular_width = SCAN_RESOLUTION;
    int angle = (index + 1) * SCAN_RESOLUTION; // object starts at the sample after the drop
   // float distance = scan_data[index + 1];

    // start on the object's first sample so the loop never re-checks the jump that started it
    int i = index + 1;
    int j = i;
    float local_min = scan_data_IR[i];
    float local_max = scan_data_IR[i];

    while(scan_data_IR[i] < IR_MAX_VALID) {
        angular_width += SCAN_RESOLUTION;
        i++;
    }

   // middle
   int middle_angle = angle + (angular_width - SCAN_RESOLUTION) / 2;

    // outside of usable range
    if(middle_angle < 20 || middle_angle > 160) {
        return i;
    }
    servo_move(middle_angle);
    timer_waitMillis(300);
    float distance = scanning_ping_median();
//    float distance = local_min;
//    float distance = scan_data_IR[middle_angle];
   float radians = angular_width * (M_PI / 180.0);
   float linear_width = sqrt(2 * pow(distance, 2) * (1 - cos(radians)));
    // float linear_width = 2 * distance * 0.44 * sin(radians);

    float radial_middle = middle_angle * (M_PI / 180.0);

    if(linear_width < LINEAR_MIN_WIDTH || distance > IR_MAX_VALID || linear_width > MAX_OBJECT_SIZE) {
        sprintf(str, "thrown: %.1f, %.1f", linear_width, distance);
        uart_send_str(str);
        return i;
    }
    Object obj = {};
    Point pos = point_from_polar(distance + linear_width / 2, radial_middle);
    pos_transform(&pos, state);
    obj.linear_width = linear_width;
    lcd_printf("RADIAL: %d", angular_width);
    obj.pos = pos;
    obj.type = UNKNOWN_TYPE;

    object_classify_edges(&obj, objs, len);

    send_object(&obj);
    return i++;
}
// send scan data to gui
void scanning_plot_data() {
    int i = 0;
    while(i <= (180 / SCAN_RESOLUTION)) {
        sprintf(str, "%d\t%.1f", i * SCAN_RESOLUTION, scan_data_IR[i]);
        uart_send_str(str);
        i++;
    }
}
//copy data from one array to another
void scanning_arrcopy(float src[], float dest[], int start, int end) {
    int i;
    for (i = start; i < end; i++) {
        dest[i] = src[i];
    }
}
//median filter on data with window of length window_length
void scanning_median_filter(float data[], int length, int window_length) {
     // copy the original data to the return array so completed values do not interfere
    scanning_arrcopy(data, return_data, 0, length);

    int i;
    for(i = window_length / 2; i < length - window_length / 2; i++ ) {
        int window_back = i - window_length / 2;

        // create a window of data to sort and find the median
        int k;
        for(k = 0; k < window_length; k++) {
            window[k] = data[window_back + k];
        }
        ir_sort_float(window, window_length);
        return_data[i] = window[window_length / 2];
    }
    scanning_arrcopy(return_data, data, 0, length); // copy the filtered data back to the original array
}
//scan from 0 to 180 degrees
void scanning_raw_scan() {
    timer_waitMillis(1000);
    lcd_printf("scanning...");
    int i;
    for(i = 0; i <= 180; i += SCAN_RESOLUTION) {
        //move servo to angle and read ir distance
        servo_move(i);
        float dist_ir = ir_read();
        scan_data_IR[i / SCAN_RESOLUTION] = dist_ir;
    }
    servo_move(180);
}
//scan from 180 to 0
void scanning_raw_back_scan() {
    lcd_printf("scanning...");
    int i;
    for(i = 180; i >= 0; i -= SCAN_RESOLUTION) {
        //move servo to angle and read ir distance
        servo_move(i);
        float dist_ir = ir_read();
        second_scan[i / SCAN_RESOLUTION] = dist_ir;
    }
    servo_move(0);
}
//compares two scans to remove ghost objects and noise
void data_compare() {
    int i = 0;
    for(i = 0; i <= 180; i++) {
        // if the difference between the two scans is greater than the threshold, set the value to max valid to remove it from object detection
        if(fabs(scan_data_IR[i] - second_scan[i]) > THRESHOLD) {
            scan_data_IR[i] = IR_MAX_VALID;
        }
    }
}
//creates a more accurate, less noisy scan
void scanning_clean_scan() {
    scanning_raw_scan(); //scan from 0 to 180
    scanning_raw_back_scan(); //scan from 180 to 0
    data_compare(); //compare data to denoise
    scanning_median_filter(scan_data_IR, sizeof(scan_data_IR) / sizeof(float), 5); //median filter for futher denoising
}

// create object structs from detections in scan data
void scanning_parse_objects(Object objs[], int* len) {
    uart_scan_start(); //send start code to gui
    int i = 0;
   while(i < (180 / SCAN_RESOLUTION)) { //scan through the scan data and find objects
        if(scan_data_IR[i] < IR_MAX_VALID) {
            i = object_detected(i, objs, len, 0); // drops in data mean an object has started, i is new index after object
        } else {
            i++; //keep moving
        }
   }
   uart_end(); //send end code to gui
   servo_move(0); //return to 0 degrees
}
// detect fullness of shelf by height of middle box object
FullState scanning_height_scan(int angle, Shelf* shelf) {
    servo_move(angle); //move servo to the middle of the shelf
    timer_waitMillis(1000);
    // find ping and ir distance to the shelf
    float ping_distance = scanning_ping_median();
    float ir_distance = ir_read();

    Line distance_line = line_from_points(shelf->pos, state->pos); //expected distance to the shelf from the robot's current position
    if(ir_distance < distance_line.distance) {
        return FULL; //ir distance is within range, object must be full
    }
    if(ping_distance > distance_line.distance) {
        return EMPTY;// if ping does not detect the shelf, it must be empty
    }
    return HALF; //only other option is half
}
// creates a shelf object from detected pole objects. returns an empty shelf with a NONE state.
Shelf scanning_create_shelf_from_objects(Object objs[], int num_objs) {
    Shelf shelf = {};
    Object poles[MAX_OBJECTS]; // for valid edges only
    int pole_count = 0;
    int i;
    //in objects, find ones within the target width threshold and store them in a new array
    for (i = 0; i < num_objs; i++) {
        Object obj = objs[i];
        if(obj.type == EDGE) {
            poles[pole_count] = obj;
            pole_count++;
        }
    }
    int j;
    // loop through every pole as a pair with another
    for (j = 0; j < pole_count; j++) {
        int k;
        for(k = j + 1; k < pole_count; k++) {
            Line line = line_from_points(poles[j].pos, poles[k].pos); // create line to calculate distance and bisector
            sprintf(str, "edge distances: %.1f", line.distance);
            uart_send_str(str);
            if(line.distance < SHELF_WIDTH_THRESHOLD) { // a shelf has been found

                //bisector the line between the too poles and go out a set distance
                Line bisector = perpendicular_bisector(&line, line.distance); // calc needed pos
                Line bisector_neg = perpendicular_bisector(&line, -line.distance); // calc needed pos

                Line bis_dist = line_from_points(state->pos, bisector.point2);
                Line bis_neg_dist = line_from_points(state->pos, bisector_neg.point2);

                // target robot pos poiint must be the closest of the bisectors
                Line* target_line = (bis_dist.distance < bis_neg_dist.distance) ? &bisector : &bisector_neg;

                //create a shelf with its pos being the midpoint of the two poles and the robot target pos being the point from the bisector
                shelf.pos = target_line->point1;
                shelf.robot_target_pos = target_line->point2;
                sprintf(str, "shelf width: %.1f", line.distance);
                uart_send_str(str);

                uart_send_point(&shelf.robot_target_pos);

                shelf.full_state = UNKNOWN;

                return shelf;
            }
        }
    }
    // return an empty shelf if no valid shelf was found
    shelf.pos = (Point){0, 0};
    shelf.robot_target_pos = (Point){0, 0};
    shelf.full_state = NONE;
    return shelf;
}
