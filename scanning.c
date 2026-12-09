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

#define threshold 5.0
#define LINEAR_MIN_WIDTH 1.5
#define clean_thresh 0.0
#define average_times 3.0
#define outlier_removal 15.0
#define gradual_threshold 10000

#define EDGE_THRESHOLD 6.5
#define other_threshold 30.0
#define FULL_THRESHOLD 10.0
#define SHELF_WIDTH_THRESHOLD 50.0

#define SCAN_RESOLUTION 1
#define IR_MAX_VALID 50

#define MAX_DIST_TOLERANCE 15
#define MAX_OBJECT_SIZE 40
#define PING_SAMPLES 5
#define BEAM_SPREAD_ANGLE ((4.3 / 180.0) * M_PI)
#define IR_ADJUSTMENT 0.44


float scan_data_IR[180 / SCAN_RESOLUTION + 1];

float second_scan[180 / SCAN_RESOLUTION + 1];
static char str[128];
float return_data[181];
float window[3];
State* state;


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

// Got rid of software distance averaging
int object_detected(int index, Object objs[], int* len, int from_rise) {
    int angular_width = SCAN_RESOLUTION;
    int angle = (index + 1) * SCAN_RESOLUTION; // object starts at the sample after the drop
   // float distance = scan_data[index + 1];

    // start on the object's first sample so the loop never re-checks the jump that started it
    int i = index + 1;
    int j = i;
    float local_min = scan_data_IR[i];
    float local_max = scan_data_IR[i];
//     while((!(data[i + 1] - data[index]) > 50.0 || (data[i + 1] - data[index]) < -50.0) && i <= 90) {
    // bounds check first so scan_data_IR[i + 1] never reads past index max
    // while(i < (180 / SCAN_RESOLUTION) && scan_data_IR[i+1] - scan_data_IR[i] < threshold) { //&& scan_data_IR[i+1] - local_min < gradual_threshold && local_max - scan_data_IR[i + 1] < gradual_threshold) { //rm thresh / 2
    //     if(scan_data_IR[i+1] < local_min){
    //        local_min = scan_data_IR[i+1];
    //            sprintf(str, "min: %.1f", local_min);
    //             uart_send_str(str);
    //     }
    //     if(scan_data_IR[i+1] > local_max){
    //         local_max = scan_data_IR[i+1];
    //     }
    //     // if(scan_data_IR[i+1] - local_min  < -(threshold / 2.0)) {
    //     //     break;
    //     // }
    //    angular_width += SCAN_RESOLUTION;
    //     i++;
    // }
    // while(j <= i) {
    //     if(scan_data_IR[i] - local_min  < -(threshold / 2.0)) {
    //         return object_detected(i, objs, len, 0);
    //     }
    //     j++;
    // }

    while(scan_data_IR[i] < IR_MAX_VALID) { //&& abs(scan_data_IR[i+1] - scan_data_IR[i]) < threshold) {
        angular_width += SCAN_RESOLUTION;
        i++;
    }
    

    // handle rising case
    // if(from_rise) {
    //     int ended_with_rise = i < (180 / SCAN_RESOLUTION) && (scan_data_IR[i + 1] - scan_data_IR[i] >= threshold || scan_data_IR[i + 1] - local_min >= gradual_threshold);
    //     if(!ended_with_rise) {
    //         return i;
    //     }
    // }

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

void scanning_plot_data() {
    int i = 0;
    while(i <= (180 / SCAN_RESOLUTION)) {
        sprintf(str, "%d\t%.1f", i * SCAN_RESOLUTION, scan_data_IR[i]);
        uart_send_str(str);
        i++;
    }
}

void scanning_arrcopy(float src[], float dest[], int start, int end) {
    int i;
    for (i = start; i < end; i++) {
        dest[i] = src[i];
    }
}
// comparison function for qsort
static int scanning_cmp_float(const void* a, const void* b) {
    float a_float = *((const float*)a);
    float b_float = *((const float*)b);
    
    if(a_float < b_float) return -1;
    if(a_float > b_float) return 1;
    return 0;
}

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
        qsort(window, window_length, sizeof(float), scanning_cmp_float); // sort with c's built in quicksort
        return_data[i] = window[window_length / 2];
    }
    scanning_arrcopy(return_data, data, 0, length); // copy the filtered data back to the original array
}
void scanning_raw_scan() {
    timer_waitMillis(1000);
    lcd_printf("scanning...");
    int i;
    for(i = 0; i <= 180; i += SCAN_RESOLUTION) {
        servo_move(i);
        float dist_ir = ir_read();
        scan_data_IR[i / SCAN_RESOLUTION] = dist_ir;
    }
    servo_move(180);
}

void scanning_raw_back_scan() {
    lcd_printf("scanning...");
    int i;
    for(i = 180; i >= 0; i -= SCAN_RESOLUTION) {
        servo_move(i);
        float dist_ir = ir_read();
        second_scan[i / SCAN_RESOLUTION] = dist_ir;
    }
    servo_move(0);
}

void data_compare() {
    int i = 0;
    for(i = 0; i <= 180; i++) {
        if(fabs(scan_data_IR[i] - second_scan[i]) > threshold) {
            scan_data_IR[i] = IR_MAX_VALID;
        }
    }
}

void scanning_clean_scan() {
    scanning_raw_scan();
    scanning_raw_back_scan();
    data_compare();
    scanning_median_filter(scan_data_IR, sizeof(scan_data_IR) / sizeof(float), 5);
}

void scanning_parse_objects(Object objs[], int* len) {
    uart_scan_start();
    int i = 0;
   while(i < (180 / SCAN_RESOLUTION)) {
       // detect edge
       // find object based on large drops or rise
    //    float step = scan_data_IR[i + 1] - scan_data_IR[i];
    //    if(step < -threshold) {
    //         i = object_detected(i, objs, len, 0);
    //    } else {
    //     i++;
    //    } // else if(step > threshold && scan_data_IR[i + 1] < IR_MAX_VALID) {
    //         // robject is partially obscured by another one, so it is entered by a rise instead of a drop
    //         i = object_detected(i, objs, len, 1);
    //    } else {
    //        i++;
    //    }
        if(scan_data_IR[i] < IR_MAX_VALID) {
            i = object_detected(i, objs, len, 0);
        } else {
            i++;
        }
   }
   uart_end();
   servo_move(0);
}

FullState scanning_height_scan(int angle, Shelf* shelf) {
    servo_move(angle);
    timer_waitMillis(1000);
    float ping_distance = scanning_ping_median();
    float ir_distance = ir_read();

    Line distance_line = line_from_points(shelf->pos, state->pos);
    if(ir_distance < distance_line.distance) {
        return FULL;
    }
    if(ping_distance > distance_line.distance) {
        return EMPTY;
    }
    return HALF;
}

Shelf scanning_create_shelf_from_objects(Object objs[], int num_objs) {
    Shelf shelf = {};
    Object poles[MAX_OBJECTS]; // for valid edges only
    int pole_count = 0;
    int i;
    for (i = 0; i < num_objs; i++) {
        Object obj = objs[i];
        if(obj.type == EDGE) {
            poles[pole_count] = obj;
            pole_count++;
        }
    }
    int j;
    for (j = 0; j < pole_count; j++) {
        int k;
        for(k = j + 1; k < pole_count; k++) {
            Line line = line_from_points(poles[j].pos, poles[k].pos); // create line to calculate distance and bisector
            sprintf(str, "edge distances: %.1f", line.distance);
            uart_send_str(str);
            if(line.distance < SHELF_WIDTH_THRESHOLD) {
                Line bisector = perpendicular_bisector(&line, line.distance); // calc needed pos
                Line bisector_neg = perpendicular_bisector(&line, -line.distance); // calc needed pos

                Line bis_dist = line_from_points(state->pos, bisector.point2);
                Line bis_neg_dist = line_from_points(state->pos, bisector_neg.point2);

                Line* target_line = (bis_dist.distance < bis_neg_dist.distance) ? &bisector : &bisector_neg;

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
    shelf.pos = (Point){0, 0};
    shelf.robot_target_pos = (Point){0, 0};
    shelf.full_state = NONE;
    return shelf;
}
