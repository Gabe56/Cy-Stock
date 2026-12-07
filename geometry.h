#ifndef GEOMETRY_H_
#define GEOMETRY_H_
#endif /* GEOMETRY_H_ */
#pragma once

// Sensor mounting, measured on the robot (cm)
#define SENSOR_FORWARD_OFFSET 13.0 // robot center -> servo pivot, straight ahead along the centerline
#define SENSOR_PIVOT_OFFSET 1.0    // servo pivot -> IR/ping sensor face; rotates with the servo.
                                   // Placeholder: measure on the bot (usually ~2-4 cm). 0 = no correction.
/*
 * Represent any point, like center of the roomba or pillar of a shelf. It is relative to (0, 0) of the roomba.
 */
typedef struct {
    float x;
    float y;
} Point;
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

void updateLine(Line* line);
Line line_from_points(Point p1, Point p2);
Point middle_point(Line* line);
void pos_transform(Point* point, State* state);
Point point_from_polar(float distance, float angle);
Line line_from_polar(float distance, float angle);
Line perpendicular_bisector(Line* line, float length);
