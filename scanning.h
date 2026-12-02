/*
 * scanning.h
 *
 *  Created on: Oct 9, 2026
 *      Author: gapelaez
 */

#ifndef SCANNING_H_
#define SCANNING_H_
#include "movement.h"
#include "geometry.h"


#endif /* SCANNING_H_ */




typedef enum {
    EMPTY,
    HALF,
    FULL,
    UNKNOWN,
    NONE
} FullState;

typedef enum object_type {
    EDGE,
    BOX,
    OTHER,
    UNKNOWN_TYPE
} ObjectType;

typedef struct {
    Point pos;
    float linear_width;
    ObjectType type;
} Object;

typedef struct {
    Point pos;
    Point robot_target_pos;
    FullState state;
} Shelf;

void scanning_init(State* state);
void guidance_print(int moved_dist, int moved_angle);
void do_scan(void);
void scanning_plot_data();
void compare_size(ActionStack* stack, float* target_dist, int* target_angle);
void clean_data(int size);
void do_ir_dist(void);


void scanning_raw_scan();
void scanning_parse_objects(Object objs[], int* len);
Shelf scanning_create_shelf_from_objects(Object objs[], int num_objects);
void scanning_clean_scan();
