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

#define MAX_OBJECTS 10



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
    OTHER_OBJECT,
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
    FullState full_state;
} Shelf;

void scanning_init(State* state);
void scanning_plot_data();


void scanning_raw_scan();
void scanning_parse_objects(Object objs[], int* len);
Shelf scanning_create_shelf_from_objects(Object objs[], int num_objects);
void scanning_clean_scan();
FullState scanning_height_scan(int angle, Shelf* shelf);
char* fullness_as_string(FullState full_state);


#endif /* SCANNING_H_ */
