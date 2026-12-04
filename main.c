#include "movement.h"
#include "open_interface.h"
#include <math.h>
#include <stdio.h>
#include "uart.h"
#include "cliff.h"

#define PI 3.14159265358979323846

#define DIST_SCALE  1.0             // actual_cm / reported_cm
#define ANGLE_SCALE 1.0             // actual_deg / reported_deg

// Global variable that tracks robot's position. Starts facing 90 degrees at point (0, 0).
struct RobotPose robotPose = {90.0, PI / 2.0, {0, 0}};


/*
 * Updates RobotPose struct based on current movement or rotation. dist_delta comes in centimeters.
 */
void robotPose_update(double dist_delta, double angle_delta) {
    // We can adjust these by tuning the constants. This is if a CyBot drifts too much.
    angle_delta = angle_delta * ANGLE_SCALE;
    dist_delta  = dist_delta * DIST_SCALE;

    // Update robotPose angle if angle_delta is not zero, and rotation has happened.
    if (angle_delta != 0) {
        robotPose.heading_deg = normalize_angle(robotPose.heading_deg + angle_delta);
        robotPose.heading_rad = robotPose.heading_deg * (PI / 180.0);
    }

    // Update robotPose x, y if dist_delta is not zero and movement has happened.
    if (dist_delta != 0) {
        robotPose.point.x += dist_delta * cos(robotPose.heading_rad);
        robotPose.point.y += dist_delta * sin(robotPose.heading_rad);
    }
}

MoveStatus check_Hazards(oi_t *sensor_data){
    cliff_values status = cliff_status();
    char bump;

    // categorize cliff sensor readings
    if (status.left == WHITE) {
        return CLIFF_BOUNDARY_L;
    }
    if (status.left == BLACK) {
        return CLIFF_HOLE_L;
    }
    if (status.front_left == WHITE) {
        return CLIFF_BOUNDARY_FL;
    }
    if (status.front_left == BLACK) {
        return CLIFF_HOLE_FL;
    }
    if (status.front_right == WHITE) {
        return CLIFF_BOUNDARY_FR;
    }
    if (status.front_right == BLACK) {
        return CLIFF_HOLE_FR;
    }
    if (status.right == WHITE) {
        return CLIFF_BOUNDARY_R;
    }
    if (status.right == BLACK) {
        return CLIFF_HOLE_R;
    }

    // categorize bump sensor readings
    bump = checkBump(sensor_data);

    if (bump == 'r') {
        return HIT_BUMP_R;
    }
    if (bump == 'l') {
        return HIT_BUMP_L;
    }

    return MOVE_SUCCESS;
}
/*
 * Moves the robot forward for a certain distance based on centimeters parameter.
 * You can pass decimal distance, like 25.6 centimeters.
 * To move backwards, pass negative distance with negative wheelsSpeed.
 * TO-DO: Every loop tick check bumpers + all 4 cliff sensors (what is UART abort?), and stops immediately returning why it stopped (MOVE_OK, HIT_BOUNDARY_FL( what is FL?), HIT_HOLE, HIT_BUMP_L
 */
MoveStatus moveForward(oi_t *sensor_data, double distanceCentimeters, short wheelsSpeed, char safeMovement) {
    double traveled = 0;    // This accumulates how much the Roomba has traveled during current function call.
    double distanceMillimeters = distanceCentimeters * 10.0;

    oi_setWheels(wheelsSpeed, wheelsSpeed);

    // Option 1, 2: Forward safe and unsafe movement
    if (distanceCentimeters >= 0) {
        while (traveled < distanceMillimeters) {
            if(safeMovement){
              cliff_update(sensor_data);
            }
            else {
              oi_update(sensor_data);
            }
            char uart_data = uart_receive();

            // Update robot's coordinates
            robotPose_update((sensor_data->distance) / 10.0, sensor_data->angle);

            // Toggling driving mode while the robot is moving
            if (uart_data == 't') {
                oi_setWheels(0, 0);
                return MOVE_ABORTED_UART;
            }

            // if safeMovement is enabled
            if (safeMovement) {
                MoveStatus hazards = check_Hazards(sensor_data);
                if(hazards != MOVE_SUCCESS){
                    oi_setWheels(0, 0);

                    if(hazards == CLIFF_BOUNDARY_L || hazards == CLIFF_BOUNDARY_R){
                       MoveStatus backup = moveForward(sensor_data, -10, -100, 0);
                       if(backup != MOVE_SUCCESS){
                           return backup;
                       }

                   cliff_update(sensor_data);
                   MoveStatus remainingHazard = check_Hazards(sensor_data);
                   if(remainingHazard != MOVE_SUCCESS){
                       return remainingHazard;
                 }

                   if(hazards == CLIFF_BOUNDARY_L){
                       turnDegrees(sensor_data, -45);

                 } else {
                       turnDegrees(sensor_data, 45);
                 }

                 }
              return hazards;
               }
            }
            // Add traveled distance to the accumulator
            traveled = traveled + sensor_data->distance;
        }

        oi_setWheels(0, 0);
        return MOVE_SUCCESS;

    // Option 3: Backward movement
    } else {
        while (traveled > distanceMillimeters) {
            if(safeMovement){
                cliff_update(sensor_data);
            }
            else{
                oi_update(sensor_data);
            }
            char uart_data = uart_receive();

            // Update robot's coordinates
            robotPose_update((sensor_data->distance) / 10.0, sensor_data->angle);

            // allow toggling driving mode while reversing
            if (uart_data == 't') {
                oi_setWheels(0, 0);
                return MOVE_ABORTED_UART;
            }

            // if safeMovement is enabled
            if (safeMovement) {
                MoveStatus hazards = check_Hazards(sensor_data);
                if(hazards != MOVE_SUCCESS){
                    oi_setWheels(0, 0);
                    return hazards;
                }

            }
            // Add traveled distance to the accumulator
            traveled = traveled + sensor_data->distance;
        }

        oi_setWheels(0, 0);
        return MOVE_SUCCESS;
    }
}

/*
 * Turns toward a global (x, y) target point and drives straight to it.
 * pass a positive wheelsSpeed since distance is always >= 0.
 */
MoveStatus moveToPoint(oi_t *sensor_data, struct Point target, short wheelsSpeed, char safeMovement) {
    // Find lengths of adjacent and oposite sides of "Manhattan distance" triangle.
    double dx = target.x - robotPose.point.x;
    double dy = target.y - robotPose.point.y;

    // Find distance to the point by calculating hypotenus of the triangle.
    double distance = sqrt((dx * dx) + (dy * dy));

    // Already at the target
    if (distance < 1.0) {
        return MOVE_SUCCESS;
    }

    // Find new heading to the target in degrees. This heading has nothing to do with heading from (0, 0) to the target,
    // as here we are calculating compas direction from the current point to the target. The fact that CyBot will be off
    // to the target if we place it at (0, 0), and make it move to new heading is logical.
    double target_heading = atan2(dy, dx) * (180.0 / PI);

    // Rotate to the target point.
    turnGlobalHeading(sensor_data, target_heading);

    // Drive to the target point and return status of the movement.
    return moveForward(sensor_data, distance, wheelsSpeed, safeMovement);
}


/*
 * Moves the robot forward for a certain distance based on centimeters parameter.
 * You can pass decimal distance, like 25.6 centimeters.
 * To move backwards, pass negative distance with negative wheelsSpeed.
 * TO-DO: Every loop tick check bumpers + all 4 cliff sensors (what is UART abort?), and stops immediately returning why it stopped (MOVE_OK, HIT_BOUNDARY_FL( what is FL?), HIT_HOLE, HIT_BUMP_L
 */
//void moveForward(oi_t *sensor_data, double distanceCentimeters, short wheelsSpeed) {
//   double traveled = 0;     // This accumulates how much the Roomba has traveled during current function call.
//
//   oi_setWheels(wheelsSpeed, wheelsSpeed);
//
//   // Forward movement.
//   if (distanceCentimeters >= 0) {
//       while (traveled < distanceCentimeters * 10) {    // We convert centimeters to millimeters
//           oi_update(sensor_data);
//
//           // Update robot's coordinates
//           robotPose_update((sensor_data->distance) / 10.0, sensor_data->angle);  // Divide by 10 to pass centimeters
//
//           // Add traveled distance to the accumulator
//           traveled = traveled + sensor_data->distance;
//       }
//   }
//
//   // Backward movement
//   else if (distanceCentimeters < 0) {
//      while (traveled > distanceCentimeters * 10) {     // We convert centimeters to millimeters
//          oi_update(sensor_data);
//
//          // Update robot's coordinates
//          robotPose_update((sensor_data->distance) / 10.0, sensor_data->angle);  // Divide by 10 to pass centimeters
//
//          // Add traveled distance to the accumulator
//          traveled = traveled + sensor_data->distance;
//      }
//  }
//
//   oi_setWheels(0, 0); // stop moving, the robot is at its destination
//}


/*
 * Turns the robot on certain angle in degrees.
 * Positive angle - counter-clockwise, negative angle - clockwise.
 */
void turnDegrees(oi_t *sensor_data, double desiredAngle) {
    double totalAngle = 0;           // This will accumulate the change in angle until it reaches degrees

    // Set the wheels according to the direction of the turn.
    if (desiredAngle < 0) {          // Desired angle is negative: clockwise turn
        oi_setWheels(-50, 50);       // Right wheel, left wheel
    } else if (desiredAngle > 0 ) {  // Desired angle is positive: counter-clockwise turn
        oi_setWheels(50, -50);
    } else {
        return;
    }

    // After we set the wheels, we can work with angles as absolute values.
    double desiredAngle_abs = fabs(desiredAngle);

    // Perform the turn while total_angle is less then degrees parameter. We perform calculation with absolute
    // value as at this point it does not impact the direction of our turn.
    while (fabs(totalAngle) < desiredAngle_abs) {
        oi_update(sensor_data);

        // Update robot's heading.
        robotPose_update((sensor_data->distance) / 10.0, sensor_data->angle);

        // Add completed rotatation to the accumulator.
        totalAngle = totalAngle + sensor_data->angle;
    }

    // Stop turning
    oi_setWheels(0, 0);
}


/*
 * Rotates the robot to face an absolute global heading (in degrees), relatively to global X,Y axis.
 * You say "face towards 45 absolute degrees", and CyBot rotates.
 */
void turnGlobalHeading(oi_t *sensor_data, double target_heading) {
    double angle_delta = normalize_angle(target_heading - robotPose.heading_deg);
    turnDegrees(sensor_data, angle_delta);
}


/*
 * Wraps angle in degrees into range (-180, 180] degrees, so we don't have angles like -750 degrees.
 */
double normalize_angle(double angle) {
    while (angle > 180.0) {
        angle -= 360.0;
    }
    while (angle <= -180.0) {
        angle += 360.0;
    }

    return angle;
}


/*
 * This function performs forward movement but with obstacle(bump) detection and go around logic.
 */
//int moveForwardWithBump(oi_t *sensor_data, int distanceCentimeters, short wheelsSpeed) {
//    double traveled = 0;        // Is this in millimeters?
//    double distanceMillimeters = distanceCentimeters * 10.0;
//    char bumpReading;
//
//    oi_setWheels(150, 150);
//
//    while (traveled < distanceMillimeters) {    // We convert centimeters to millimeters
//        oi_update(sensor_data);
//
//        // Check bump
//        bumpReading = checkBump(sensor_data);
//
//        // Handle bumps or proceed with forward direction
//        if (bumpReading =='\0') {
//            traveled = traveled + sensor_data->distance;
//        } else {
//            // Stop moving as we bumped.
//            oi_setWheels(0, 0);
//
//            if (bumpReading == 'r') {
//                uart_sendStr("\r\nRight bumper bumped!\r\n");
//                handleBump(sensor_data, 'r', &traveled);
//            } else if (bumpReading == 'l') {
//                uart_sendStr("\r\nLeft bumper bumped!\r\n");
//                handleBump(sensor_data, 'l', &traveled);
//            }
//
//            return 1;
//        }
//    }
//
//    // If here, a roomba could finish the whole distance without bumping anything.
//    oi_setWheels(0, 0);
//    return 0;
//}


/*
 * Checks both bump sensors and returns a char. 'r' - right bump sensor triggered, 'l' - left sensor triggered.
 */
char checkBump(oi_t *sensor_data) {

    if (sensor_data->bumpRight) {
        return 'r';
    } else if (sensor_data->bumpLeft) {
        return 'l';
    } else {
        return '\0';
    }
}

/*
 * Bump avoidance logic
 */
//void handleBump(oi_t *sensor_data, char sensorTriggered, double *traveled) {
//    int backupDistance = -15;
//    short backupSpeed = -100;
//    double desiredAngle = 45;
//    int lateralDistance = 25;
//    short lateralSpeed = 100;
//
//    // Backup for backupDistance
//    moveForward(sensor_data, backupDistance, backupSpeed);
//
//    // Turn to the correct side
//    if (sensorTriggered == 'r') {
//        turnToAngle(sensor_data, desiredAngle);              // perform counter-clockwise turn
//    } else if (sensorTriggered == 'l') {
//        turnToAngle(sensor_data, -desiredAngle);             // perform clockwise turn
//    } else {
//        printf("%s", "Something went crazy if we are here!");
//    }
//
//    // Move laterally
//    moveForward(sensor_data, lateralDistance, lateralSpeed);
//
//    // Turn to the initial orientation
//    if (sensorTriggered == 'r') {
//        turnToAngle(sensor_data, -desiredAngle);            // perform clockwise turn
//    } else if (sensorTriggered == 'l') {
//        turnToAngle(sensor_data, desiredAngle);             // perform counter-clockwise turn
//    } else {
//        printf("%s", "Something went crazy if we are here!");
//    }
//
//    // We subtract 150 millimeters from traveled distance, compensating 15cm back up movement
//    *traveled = *traveled - 150;
//}



/*
 * This function translates the angle from sensor to an actual angle that the roomba has to turn.
 * It is designed to take the angle directly from the sensor's table, it assumes the number I type is based on the sensor's coordinate system.
 */
void calculate_adjusted_angle(double *sensor_angle, int *dist_to_move) {
    int offset_dist = 13;    // Physical distance from the center of roomba to the sensor(cm).
    int bumper_radius = 17;  // 13 cm (center to sensor) + 4 cm (sensor to front bumper)
    int safety_margin = 4;   // extra 4 cm before touching the object. Does not have to match above.

    double sensor_angle_rad = *sensor_angle * (PI / 180.0);

    // Calculate X and Y coordinates of the object. Center of the roomba is at (0,0), and the sensor is at (0, 14)
    double object_x = (*dist_to_move) * cos(sensor_angle_rad);
    double object_y = offset_dist + ((*dist_to_move) * sin(sensor_angle_rad));

    double new_angle_rad = atan2(object_y, object_x);
    double new_angle_degrees = (new_angle_rad * (180.0 / PI)) - 90.0;
    *sensor_angle = new_angle_degrees;

    // Distance from Roomba center (0,0) to object, minus the Roomba's front bumper radius
    *dist_to_move = (int) (sqrt((object_x * object_x) + (object_y * object_y)) - bumper_radius - safety_margin);

    // Guard against negative distance.
    if (*dist_to_move < 0) {
        *dist_to_move = 0;
    }
}

