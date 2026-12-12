#ifndef GEOMETRY_H_
#define GEOMETRY_H_
#endif /* GEOMETRY_H_ */
#pragma once

// Sensor mounting, measured on the robot (cm)
#define SENSOR_FORWARD_OFFSET 13.0 // offset forward from center
#define SENSOR_PIVOT_OFFSET 1.0    // offset from servo pivot to ir sensor
/*
 * Represent any point, like center of the roomba or pillar of a shelf. It is relative to (0, 0) of the roomba.
 */
typedef struct {
    float x;
    float y;
} Point;
//structure to hold relevant information about a line
typedef struct {
    Point point1;
    Point point2;
    float distance;
    float angle;
    Point differentials;
} Line;

/*
 * Keeps track of the roomba's position during entire program execution.
 */
typedef struct {
    float heading_deg;     // Compas direction. If I pick up the cybot, preserving its orientation, and
                            // place it at (0, 0), heading_deg will show orientation relative to initial 90 deg.
    float heading_rad;     // Having this saves us computations during movement in robotPose_update
    Point pos;
} State;
//update line values to match what they should be based on two points
void updateLine(Line* line);
//create a line from two points
Line line_from_points(Point p1, Point p2);
//return middle point of a line
Point middle_point(Line* line);
//transform a local pos to a global one that accounts for robot pos and orientation
void pos_transform(Point* point, State* state);
//create a point from polar coords
Point point_from_polar(float distance, float angle);
//create a line from the (0, 0) to the polar distance and angle
Line line_from_polar(float distance, float angle);
//bisector a line with a certain distance from the midpoint
Line perpendicular_bisector(Line* line, float length);