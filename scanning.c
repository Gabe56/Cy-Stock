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

/* ---------- Scanning and object detection ---------- */

// sweep
#define SCAN_RESOLUTION 1 // resolution of the scan in degrees; 1 deg is the max
#define IR_MAX_VALID 80      // max valid distance from ir, anything farther is discarded
#define PING_MAX_VALID (IR_MAX_VALID + PING_IR_TOLERANCE) // max valid distance from ping, anything farther is discarded

// edge finding
#define OBJECT_EDGE_THRESHOLD 15.0       // IR jump (cm) that marks the start/end of an object

// distance measurement
#define PING_SAMPLES 3
#define PING_IR_TOLERANCE 10.0 // tolerance for disagreement between ping and ir readings (cm)

// width measurement and filtering
// Extra degrees the IR beam adds to an object's apparent width. Calibrate by scanning
// a pole of known width at 30/50/70 cm; set to (measured deg - true deg). 0 = no correction.
#define IR_BEAM_OFFSET_DEG 0
#define MIN_OBJECT_SIZE 7   // objects narrower than this (cm) are discarded
#define MAX_OBJECT_SIZE 30   // objects wider than this (cm) are discarded

/* ---------- Classification and shelf ---------- */

#define SHELF_EDGE_THRESHOLD 14         // objects narrower than this (cm) are shelf edges/poles
#define SHELF_WIDTH_THRESHOLD 50.0 // max distance (cm) between two edges to count as a shelf
#define MAX_DIST_TOLERANCE 15     // extra distance (cm) allowed past the shelf in the height scan


float scan_data_IR[180 / SCAN_RESOLUTION + 1];
static char str[128];
float return_data[181];
float window[3];
State* state;

// comparison function for qsort
static int scanning_cmp_float(const void* a, const void* b) {
    float a_float = *((const float*)a);
    float b_float = *((const float*)b);
    
    if(a_float < b_float) return -1;
    if(a_float > b_float) return 1;
    return 0;
}


void scanning_init(State* state_pointer) {
    state = state_pointer;

    lcd_init();
    init_uart(115200);
    ir_init();
    ping_init();
    servo_init();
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


// median of several pings; a missed echo (PING_NO_ECHO) just sorts to the top
float scanning_ping_median() {
    float pings[PING_SAMPLES];
    int i;
    for(i = 0; i < PING_SAMPLES; i++) {
        pings[i] = ping_send();
        timer_waitMillis(30); // let the previous echo die out
    }
    qsort(pings, PING_SAMPLES, sizeof(float), scanning_cmp_float);
    return pings[PING_SAMPLES / 2];
}

void object_classify_edges(Object* obj, Object objs[], int* len) {
    if(*len >= MAX_OBJECTS) {
        return;
    }
    if(obj->linear_width < SHELF_EDGE_THRESHOLD) {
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
    float local_min = scan_data_IR[i];
    // bounds check first so scan_data_IR[i + 1] never reads past index max
    // stop on a jump in either direction so a closer object right after this one isn't merged into it
    while(i < (180 / SCAN_RESOLUTION) && fabs(scan_data_IR[i+1] - scan_data_IR[i]) < OBJECT_EDGE_THRESHOLD) {
        if(scan_data_IR[i+1] < local_min){
           local_min = scan_data_IR[i+1];
        }
       angular_width += SCAN_RESOLUTION;
        i++;
    }
    // handle rising case
    if(from_rise) {
        int ended_with_rise = i < (180 / SCAN_RESOLUTION) && scan_data_IR[i + 1] - scan_data_IR[i] >= OBJECT_EDGE_THRESHOLD;
        if(!ended_with_rise) {
            return i;
        }
    }

   // middle
   int middle_angle = angle + (angular_width - SCAN_RESOLUTION) / 2;

    // outside of usable range
    if(middle_angle < 30 || middle_angle > 150) {
        return i;
    }

   // dist scan
//    servo_move(middle_angle);
//    int cycles;
//    float distance;
//    if(ping_send(&cycles, &distance) != 0) {
//        return i + 1;
//    }
    servo_move(middle_angle);
    timer_waitMillis(300);
    float distance = scanning_ping_median();
    // ensure ping and ir roughly agree
    if(fabs(distance - local_min) > PING_IR_TOLERANCE) {
        sprintf(str, "ping %.1f disagrees with IR %.1f, using IR", distance, local_min);
        uart_send_str(str);
        distance = local_min;
    }

    // remove the angle the IR beam's own width adds to the object
    float corrected_width_deg = angular_width - IR_BEAM_OFFSET_DEG;
    if(corrected_width_deg < SCAN_RESOLUTION) {
        corrected_width_deg = SCAN_RESOLUTION;
    }
   float radians = corrected_width_deg * (M_PI / 180.0);
   float linear_width = sqrt(2 * pow(distance, 2) * (1 - cos(radians)));

    float radial_middle = middle_angle * (M_PI / 180.0);

    if(linear_width < MIN_OBJECT_SIZE || distance > PING_MAX_VALID || linear_width > MAX_OBJECT_SIZE) {
        sprintf(str, "thrown object with: %.1f, %.1f, %d deg", linear_width, distance, angular_width);
        uart_send_str(str);
        return i;
    }
    Object obj = {};
    Point pos = point_from_polar(distance + linear_width / 2, radial_middle);
    pos_transform(&pos, state);
    obj.linear_width = linear_width;
    obj.pos = pos;
    obj.type = UNKNOWN_TYPE;

    object_classify_edges(&obj, objs, len);

    send_object(&obj);
    return i;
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
    servo_move(0);
}

void scanning_clean_scan() {
    scanning_raw_scan();
    scanning_median_filter(scan_data_IR, sizeof(scan_data_IR) / sizeof(float), 3);
}

void scanning_parse_objects(Object objs[], int* len) {
    uart_scan_start();
    int i = 0;
   while(i < (180 / SCAN_RESOLUTION)) {
       // detect edge
       // find object based on large drops or rise
       float step = scan_data_IR[i + 1] - scan_data_IR[i];
       if(step < -OBJECT_EDGE_THRESHOLD) {
            i = object_detected(i, objs, len, 0);
       } else if(step > OBJECT_EDGE_THRESHOLD && scan_data_IR[i + 1] < IR_MAX_VALID) {
            // robject is partially obscured by another one, so it is entered by a rise instead of a drop
            i = object_detected(i, objs, len, 1);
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
    float ping_distance = ping_send();
    float ir_distance = ir_read();

    Line distance_line = line_from_points(shelf->pos, shelf->robot_target_pos);
    // the readings are measured from the sensor face, which sits ahead of the robot center
    // (assumes the robot is facing the shelf)
    float sensor_to_shelf = distance_line.distance - SENSOR_FORWARD_OFFSET - SENSOR_PIVOT_OFFSET;
    float max_distance = sensor_to_shelf + MAX_DIST_TOLERANCE;
    if(ping_distance > max_distance) {
        return EMPTY;
    }
    if(ir_distance <= max_distance) {
        return FULL;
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
