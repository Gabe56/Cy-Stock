#ifndef MOVEMENT_H
#define MOVEMENT_H

#include "open_interface.h"

// ~~~~~~~~~~~~~~~~ DATA STRUCTURES ~~~~~~~~~~~~~~~~~~~~~~~~

/*
 * Represent any point, like center of the roomba or pillar of a shelf. It is relative to (0, 0) of the roomba.
 */
struct Point {
    double x;
    double y;
};

/*
 * Keeps track of the roomba's position during entire program execution.
 */
struct RobotPose {
    double heading_deg;     // Compas direction. If I pick up the cybot, preserving its orientation, and
                            // place it at (0, 0), heading_deg will show orientation relative to initial 90 deg.
    double heading_rad;     // Having this saves us computations during movement in robotPose_update

    struct Point point;
};

extern struct RobotPose robotPose;

/*
 *  Options for the return status of the movement.
 */
typedef enum {
    MOVE_SUCCESS,
    HIT_BUMP_L,
    HIT_BUMP_R,
    CLIFF_BOUNDARY_L,
    CLIFF_BOUNDARY_R,
    CLIFF_BOUNDARY_FL,
    CLIFF_BOUNDARY_FR,
    CLIFF_HOLE_L,
    CLIFF_HOLE_FL,
    CLIFF_HOLE_FR,
    CLIFF_HOLE_R,
    MOVE_ABORTED_UART
} MoveStatus;


struct oi_t;

// ~~~~~~~~~~~~~~~~ FUNCTION PROTOTYPES ~~~~~~~~~~~~~~~~~~~~

/*
 * Updates RobotPose struct based on current movement or rotation. dist_delta comes in centimeters, angle_delta in degrees.
 * For angle we send degrees only, and the value in radians updates as well.
 */
void robotPose_update(double dist_delta, double angle_delta);

/*
 * Wraps angle in degrees into range (-180, 180] degrees, so we don't have angles like -750 degrees.
 */
double normalize_angle(double angle);

/*
 * Moves the robot forward for a certain distance based on centimeters parameter.
 * You can pass decimal distance, like 25.6 centimeters. To move backwards, pass negative distance with negative wheelsSpeed.
 * Every loop tick check bumpers + 4 cliff sensors, and stops immediately returning why it stopped.
 */
MoveStatus moveForward(oi_t *sensor_data, double distanceCentimeters, short wheelsSpeed, char safeMovement);

/*
 * Turns toward a global (x, y) target point and drives straight to it.
 * pass a positive wheelsSpeed since distance is always >= 0.
 */
MoveStatus moveToPoint(oi_t *sensor_data, struct Point target, short wheelsSpeed, char safeMovement);


/*
 * Squares the robot up to the boundary tape in front of it (measure gap between front cliff
 * sensor crossings, turn, repeat). Returns 1 when perpendicular: stopped, facing the wall,
 * both front cliff sensors just over the tape edge. Returns 0 on bump, hole, UART abort ('t'),
 * no tape found.
 */
char alignToTape(oi_t *sensor_data);

/*
 * Robot aquires pose perpendicular to the boundary of the testing field (alignToTape), then it calculates
 * RobotPose with necessary heading and point, so that the robot can reach parallel trajectory
 * (wall on the robot's left). Returns 1 and fills *parallel_pose on success, 0 if alignment failed.
 */
char getParallelTrajectory(oi_t *sensor_data, struct RobotPose *parallel_pose);

///*
// * Moves the robot forward for a certain distance based on centimeters parameter.
// */
//void moveForward(oi_t *sensor_data, int distanceCentimeters, short wheelsSpeed);

/*
 * Performs forward movement but with obstacle(bump) detection and go around logic.
 */
int moveForwardWithBump(oi_t *sensor_data, int distanceCentimeters, short wheelsSpeed);


/**
 * Face the robot towards a shelf. Middle_point is the point between two pillars of the shelf.
 */
void faceShelf(oi_t *sensor_data, struct Point middle_point);


/**
 * Perpendicular test.
 */
char perpendicular_test(oi_t *sensor_data);


/*
 * Turns the robot to a certain angle without displacement (50 mm/s per wheel).
 * Positive angle - counter-clockwise, negative angle - clockwise.
 */
void turnDegrees(oi_t *sensor_data, double desiredAngle);

/*
 * This version updates cliff data every call to oi_update, so turn can terminate when two front
 * sensors see WHITE. (Positive angle - counter-clockwise, negative angle - clockwise).
 * Returns 1 if aligned on WHITE, 0 if max angle was reached.
 */
char turnDegreesWithCliff(oi_t *sensor_data, double desiredAngle);

/*
 * Same as turnDegrees, with a chosen wheel speed in mm/s (positive). less overshoot.
 */
void turnDegreesAtSpeed(oi_t *sensor_data, double desiredAngle, short wheelSpeed);

/*
 * Rotates the robot to face an absolute global heading (in degrees), relatively to global X,Y axis.
 */
void turnGlobalHeading(oi_t *sensor_data, double target_heading);

/*  Since the sensor's center is different form the robots center, and robots turns based on its center,
 *  we need to re-adjust angle from the sensor to be the angle from the center of the robot.
 *  There is a distance from robot's to sensor's centers. */
void calculate_adjusted_angle(double *sensor_angle, int *dist_to_move);

void handleBump(oi_t *sensor_data, char sensorTriggered, double *traveled);

char checkBump(oi_t *sensor_data);


#endif
