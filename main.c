#include "scanning.h"
#include "geometry.h"
#include "lcd.h"
#include "uart.h"
#include "ir.h"
#include "servo.h"
#include "ping.h"
#include "movement.h"


typedef enum {
    GOING_TO_EDGE,
    SEARCHING_FOR_SHELF,
    FOUND_SHELF,
    END,
    
} Program_State;

Program_State program_state = GOING_TO_EDGE;
// variables shared between states will be declared here


int main() {

    while(1) {
        switch(program_state) {
            case GOING_TO_EDGE:
                // code to move to edge and align

                if() { //when we are aligned, then change state
                    program_state = SEARCHING_FOR_SHELF;
                    continue;
                }

                // state code
                // code will repeat run until the conditional is met

                break;
            case SEARCHING_FOR_SHELF:
                // this is where the robot will look around trying to find a shelf
                break;
            case FOUND_SHELF:
                // this is where we will do our classifying scan
                break;
            case END:
            // if we need any shutdown procedures
                return 0;
                break;
        }
    }
}
