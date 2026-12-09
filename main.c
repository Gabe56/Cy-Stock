#include "movement.h"
#include "scanning.h"
#include "open_interface.h"
#include <math.h>
#include <stdio.h>
#include "uart.h"
#include "ir.h"
#include "servo.h"
#include "ping.h"
#include "cliff.h"

State* robot_state = &robotPose;
int new_shelf = 0;
Shelf detected_shelf;
char str[128];

#define RECOVERY_BACKUP_CM     5.0    // How far to back away after a hole, a bump, or a boundary to move_back.
#define RECOVERY_BACKUP_SPEED  100 

/*
 * What to do when a movement stops on the boundary tape.
 */
typedef enum {
    BOUNDARY_BACK_UP,           // Just back away from the tape.
    BOUNDARY_ALIGN_PARALLEL     // Square up to the wall
} BoundaryAction;

// Default boundary behavior.
BoundaryAction boundary_action = BOUNDARY_ALIGN_PARALLEL;


/*
 * Decides what to do after a movement stopped.
 */
void handleMoveStatus(oi_t *sensor_data, MoveStatus status, BoundaryAction on_boundary) {
    State parallel_pose;

    if (status == MOVE_SUCCESS || status == MOVE_ABORTED_UART) {
        return;
    }

    sprintf(str, "Stopped: %s", moveStatus_toString(status));
    uart_send_str(str);

    if (moveStatus_isBoundary(status) && on_boundary == BOUNDARY_ALIGN_PARALLEL) {
        if (getParallelTrajectory(sensor_data, &parallel_pose)) {
            // Robot faces the wall: reverse straight back onto the track, then turn along the wall.
            reverseToPoint(sensor_data, parallel_pose.pos, RECOVERY_BACKUP_SPEED);
            turnGlobalHeading(sensor_data, parallel_pose.heading_deg);
            uart_send_str("Parallel to wall");
        } else {
            // Alignment failed, get off the tape.
            moveForward(sensor_data, -RECOVERY_BACKUP_CM, -RECOVERY_BACKUP_SPEED, 0);
            uart_send_str("Alignment failed: backed up");
        }
    } else {
        // Boundary in BACK_UP mode.
        moveForward(sensor_data, -RECOVERY_BACKUP_CM, -RECOVERY_BACKUP_SPEED, 0);
    }

    uart_send_robot_state(robot_state);
}


/*
 * GUI reset, sends 'r'
 */
void resetRobotPose(void) {
    robotPose.heading_deg = 90.0;
    robotPose.heading_rad = M_PI / 2.0;
    robotPose.pos.x = 0.0;
    robotPose.pos.y = 0.0;
}



void classification_calibrate() {
    scanning_init(robot_state);
    servo_move(90);

    while(1) {
        float ping_val = scanning_ping_median();
        float ir_val = ir_read();
        lcd_printf("PING: %.1f, IR: %.1f", ping_val, ir_val);
    }
}

void classification_test() {
    scanning_init(robot_state);
    servo_move(90);

    Point robot_pos = (Point){0, 0};
    Point shelf_pos = (Point){0, 40};

    Shelf shelf = (Shelf){shelf_pos, robot_pos, UNKNOWN};
    while(1) {
        FullState full_state = scanning_height_scan(0, &shelf);
        lcd_printf(fullness_as_string(full_state));
    }
}
int main() {
    oi_t* sensor_data = oi_alloc();
    oi_init(sensor_data);
    // classification_test();
    scanning_init(robot_state);
    //oi_setMotorCalibration(1.22, 1.0);
//    cliff_calibrate(sensor_data);

    // Load Jingle Bells song
    char notes[] = {64, 64, 64, 64, 64, 64, 64, 67, 60, 62, 64};
    char durations[] = {16, 16, 32, 16, 16, 32, 16, 16, 16, 16, 64};
    oi_loadSong(0, 11, notes, durations);
    oi_play_song(0);


    int prev_fr = 0;
    int prev_fl = 0;
    int prev_r = 0;
    int prev_l = 0;
    cliff_init(sensor_data);
    while(1) {
        char byte = uart_receive();
        //manual movement
        if(byte == 'w'){
          MoveStatus status = moveForward(sensor_data, 10, 100, 1);
          handleMoveStatus(sensor_data, status, boundary_action);   // back up / align
          uart_send_robot_state(robot_state);
        }
        if(byte == 's'){
          MoveStatus status = moveForward(sensor_data, -10, -100, 1);
          handleMoveStatus(sensor_data, status, boundary_action);
          uart_send_robot_state(robot_state);
        }
        if(byte == 'r'){
          resetRobotPose();
          uart_send_robot_state(robot_state);
        }

        // Boundary mode
        if(byte == 'b'){
          boundary_action = BOUNDARY_BACK_UP;
          uart_send_str("Boundary mode: BACK_UP");
        }
        if(byte == 'p'){
          boundary_action = BOUNDARY_ALIGN_PARALLEL;
          uart_send_str("Boundary mode: PARALLEL");
        }
        
        if(byte == 'a'){
          turnDegrees(sensor_data, 15);
          uart_send_robot_state(robot_state);
        }
        if(byte == 'd'){
          turnDegrees(sensor_data, -15);
          uart_send_robot_state(robot_state);
        }
        if(byte == 'h') {
            int len = 0;
            Object objs[MAX_OBJECTS];
            scanning_clean_scan();
            scanning_plot_data();
            scanning_parse_objects(objs, &len);
            Shelf shelf = scanning_create_shelf_from_objects(objs, len);
            if(shelf.full_state == NONE) {
                lcd_printf("No shelf");
                continue;
            };
            detected_shelf = shelf;
            new_shelf = 1;
//            sprintf(str, "created shelf: %.1f, %.1f", shelf.pos.x, shelf.pos.y);
//            uart_send_str(str);
        }
        if (byte == 'c'){
            if(!new_shelf) {
              continue;
            }
            MoveStatus status = moveToPoint(sensor_data, detected_shelf.robot_target_pos, 100, 0);
            float angle = atan2(detected_shelf.pos.y - detected_shelf.robot_target_pos.y, detected_shelf.pos.x - detected_shelf.robot_target_pos.x) * (180.0 / M_PI);
            turnGlobalHeading(sensor_data, angle);
            detected_shelf.full_state = scanning_height_scan(90, &detected_shelf);
            char* fullness = fullness_as_string(detected_shelf.full_state);
            sprintf(str, "shelf at x: %.1f, y: %.1f, is classified at fullness: %s", detected_shelf.pos.x, detected_shelf.pos.y, fullness);
            uart_send_str(str);
            new_shelf = 0;
            
        }

    }
}

