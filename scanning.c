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
#include <stdint.h>
#include <math.h>

#define threshold 20.0
#define throw_out_thresh 5
#define clean_thresh 0.0
#define average_times 3.0
#define outlier_removal 15.0
#define gradual_threshold 30.0

#define EDGE_THRESHOLD 7.5
#define other_threshold 30.0
#define PING_RANGE 300.0
#define IR_RANGE 200.0
#define FULL_THRESHOLD 10.0
#define SHELF_WIDTH_THRESHOLD 20.0


float scan_data_IR[91];
Object objects[10];
int object_length;
char str[50];
State* state;


void scanning_init(State* state_pointer) {
    state = state_pointer;
    object_length = 0;

    lcd_init();
    init_uart(115200);
    ir_init();
    ping_init();
    servo_init();
}

<<<<<<< HEAD
// send to gui
void send_object(Object* obj) {
    sprintf(str, "%.1f,%.1f,%.1f", obj->pos.x, obj->pos.y, obj->linear_width);
    uart_send_str(str);
}

void object_classify_edges(Object* obj) {
=======
void object_classify_edges(Object* obj, Object objs[], int* len) {
>>>>>>> improve-scanning
    if(obj->linear_width < throw_out_thresh) {
        return;
    }
    if(obj->linear_width < EDGE_THRESHOLD) {
        obj->type = EDGE;
    } else {
        obj->type = UNKNOWN_TYPE;
    }
    objs[*len++] = *obj;
}

int smallest_width = 180;
float smallest_linear_width = 1800;
int target_angle = 90;
int obj_number = 0;
float target_distance = 0;
// Got rid of software distance averaging
int object_detected(int index, Object objs[], int* len) {
    int angular_width = 0;
    int angle = index * 2; // starting point
   // float distance = scan_data[index + 1];

    int i = index;
    float local_min = scan_data_IR[i + 1];
    float local_max = scan_data_IR[i + 1];
//     while((!(data[i + 1] - data[index]) > 50.0 || (data[i + 1] - data[index]) < -50.0) && i <= 90) {
    while(scan_data_IR[i+1] - scan_data_IR[i] < threshold && scan_data_IR[i+1] - local_min < gradual_threshold && scan_data_IR[i + 1] - local_max < gradual_threshold && i <= 90) { //rm thresh / 2
        if(scan_data_IR[i+1] < local_min){
           local_min = scan_data_IR[i+1];
        }
        if(scan_data_IR[i+1] > local_max){
            local_max = scan_data_IR[i+1];
        }
       angular_width += 2;
        i++;
    }
   int middle_angle = angle + angular_width / 2;

   // dist scan
//    servo_move(middle_angle);
//    int cycles;
//    float distance;
//    if(ping_send(&cycles, &distance) != 0) {
//        return i + 1;
//    }
    servo_move(middle_angle);
    timer_waitMillis(1000);
    float distance = ping_send();
//    float distance = scan_data_IR[middle_angle];
   float radians = angular_width * (M_PI / 180.0);
   float linear_width = sqrt(2 * pow(distance, 2) * (1 - cos(radians)));

    if(middle_angle < 20 || middle_angle > 160) {
//         sprintf(str, "thrown: %d\t%.1f\t%d\t%.1f\n\r", middle_angle, linear_width, angular_width, distance);
//         uart_send_str(str);
        return i + 1;
    }
    float radial_middle = middle_angle * (M_PI / 180.0);
    Object obj = {};
    Point pos = point_from_polar(distance, radial_middle);
    pos_transform(&pos, state);
    obj.linear_width = linear_width;
    obj.pos = pos;
    obj.type = UNKNOWN_TYPE;

    object_classify_edges(&obj, objs, len);

    send_object(&obj);
    return i + 1;
}
//void clean_data(int size) {
//    int i = 1;
//
//    //remove outliers with mean of 3 points
//    while(i < size) {
//        if(fabs(scan_data_IR[i] - scan_data_IR[i+1]) > outlier_removal && fabs(scan_data_IR[i - 1] - scan_data_IR[i]) > outlier_removal) {
//            scan_data_IR[i] = (scan_data_IR[i+1] + scan_data_IR[i - 1]) / 2.0;
//        }
//        i++;
//    }
////    i = 1;
////    while(i < size) {
////        if(fabs(scan_data_ping[i] - scan_data_ping[i+1]) > 75 && fabs(scan_data_IR[i - 1] - scan_data_IR[i]) > 75) {
////            scan_data_IR[i] = (scan_data_IR[i+1] + scan_data_IR[i - 1]) / 2.0;
////        }
////        i++;
////    }
//
//    i = 0;
//    // small variations will be flattened
//    while(i < size) {
//        float dist_val = scan_data_IR[i];
//        while(!(fabs(scan_data_IR[i + 1] - scan_data_IR[i]) > clean_thresh)) {
//            scan_data_IR[i] = dist_val;
//            i++;
//        }
//        if(fabs(scan_data_IR[i + 1] - scan_data_IR[i]) > clean_thresh) {
//            i++;
//            float dist_val = scan_data_IR[i];
//            while(!(fabs(scan_data_IR[i + 1] - scan_data_IR[i]) > clean_thresh)) {
//                scan_data_IR[i] = dist_val;
//                i++;
//            }
//        } else {
//                i++;
//        }
//    }
//}

void scanning_plot_data() {
    int i = 0;
    while(i < 91) {
        sprintf(str, "%d\t%.1f", i * 2, scan_data_IR[i]);
        uart_send_str(str);
        i++;
    }
}

void guidance_print(int moved_dist, int moved_angle) {
    sprintf(str, "dist left = %.1f\n\r", moved_dist);
    uart_send_str(str);
    sprintf(str, "angle left = %d\t distance left = %.1f\n\r", target_angle - moved_angle, target_distance - moved_dist);
    uart_send_str(str);
}

void scanning_arrcopy(float src[], float dest[], float start, float end) {
    int i;
    for (i = start; i < end; i++) {
        dest[i] = src[i];
    }
}

void scanning_median_filter(float data[], int length, int window_length) {
    float return_data[length];
    scanning_arrcopy(data, return_data, 0, length);

    int i;
    for(i = window_length / 2; i < length - window_length / 2; i++ ) {
        int window_front = i + window_length / 2;
        int window_back = i - window_length / 2;

        float window[window_length];
        scanning_arrcopy(data, window, window_back, window_front + 1);
        float median = window[window_length / 2];
        return_data[i] = median;
    }
    scanning_arrcopy(return_data, data, 0, length);
}

void scanning_raw_scan() {
    timer_waitMillis(1000);
    lcd_printf("scanning...");
    int i;
    for(i = 0; i <= 180; i += 2) {
        servo_move(i);
        float dist_ir = ir_read();
        scan_data_IR[i / 2] = dist_ir;
    }
    servo_move(0);
}

void scanning_clean_scan() {
    scanning_clean_scan();
    scanning_median_filter(scan_data_IR, sizeof(scan_data_IR) / sizeof(float), 5);
}



void scanning_parse_objects() {
    uart_scan_start();
    int i = 0;
   while(i < 90) {
       // detect edge
       // find object based on large drops
       if((scan_data_IR[i + 1] - scan_data_IR[i]) < -threshold) {
            int new_i = object_detected(i);
            i = new_i;
       } else {
           i++;
       }
   }
<<<<<<< HEAD
   uart_end();
=======
   servo_move(0);
>>>>>>> improve-scanning
}

FullState scanning_height_scan(int angle) {
    servo_move(angle);
    timer_waitMillis(250);
    float ping_distance = ping_send();
    float ir_distance = ir_read();

    if(ping_distance > PING_RANGE || ir_distance > IR_RANGE) {
        return EMPTY;
    } else if(fabs(ping_distance - ir_distance) < FULL_THRESHOLD) {
        return FULL;
    } else {
        return HALF;
    }
}
<<<<<<< HEAD
=======

Shelf scanning_create_shelf_from_objects(Object objs[], int num_objs) {
    Shelf shelf = {};
    Object poles[10]; // for valid edges only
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
        for(k = 0; k < pole_count; k++) {
            if(k == j) continue;
            Line line = line_from_points(poles[j].pos, poles[k].pos); // create line to calculate distance and bisector
            if(line.distance < SHELF_WIDTH_THRESHOLD) {
                Line bisector = perpendicular_bisector(&line, line.distance / 2.0); // calc needed pos
                Line bisector_neg = perpendicular_bisector(&line, -line.distance / 2.0); // calc needed pos

                Line bis_dist = line_from_points(state->pos, bisector.point2);
                Line bis_neg_dist = line_from_points(state->pos, bisector.point2);

                Line* target_line = (bis_dist.distance < bis_neg_dist.distance) ? &bisector : &bisector_neg;

                shelf.pos = target_line->point1;
                shelf.robot_target_pos = target_line->point2;
                shelf.state = UNKNOWN;
                return shelf;
            }
        }
    }
    shelf.pos = (Point){0, 0};
    shelf.robot_target_pos = (Point){0, 0};
    shelf.state = NONE;
    return shelf;
}
>>>>>>> improve-scanning
