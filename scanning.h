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

//defined in header due to use outside of scanning, size of objects array
#define MAX_OBJECTS 10


//enum for shelf fullness
typedef enum {
    EMPTY,
    HALF,
    FULL,
    UNKNOWN,
    NONE
} FullState;
//enum for object type
typedef enum object_type {
    EDGE,
    BOX,
    OTHER_OBJECT,
    UNKNOWN_TYPE
} ObjectType;

//stores all needed info about an object
typedef struct {
    Point pos;
    float linear_width;
    ObjectType type;
} Object;
//stores all needed info about a shelf
typedef struct {
    Point pos;
    Point robot_target_pos;
    FullState full_state;
} Shelf;
//init all devices needed for scanning
void scanning_init(State* state);
//plot data to gui
void scanning_plot_data();

//take raw scan with only 1 pass
void scanning_raw_scan();
//create objects from scan data
void scanning_parse_objects(Object objs[], int* len);
//create shelf from object array
Shelf scanning_create_shelf_from_objects(Object objs[], int num_objects);
//take a clean scan
void scanning_clean_scan();
//classify shelf based on middle box height
FullState scanning_height_scan(int angle, Shelf* shelf);
//return fullness enum as a string (used for sending to gui)
char* fullness_as_string(FullState full_state);


#endif /* SCANNING_H_ */
