#include "open_interface.h"

extern int cliff_fr;
extern int cliff_r;
extern int cliff_fl;
extern int cliff_l;
typedef enum {
    WHITE,
    BLACK,
    YELLOW,
    OTHER
} cliff_color;
//struct to hold cliff values
typedef struct {
    cliff_color front_right;
    cliff_color front_left;
    cliff_color right;
    cliff_color left;
} cliff_values;
//Used to calibrate values for cliff sensor
void cliff_calibrate(oi_t* interface);
//Update cliff sensor values
void cliff_update();
//Initialize cliff_sensor
void cliff_init(oi_t* interface);
// RETURNS color detected
cliff_values cliff_status();
//sends a cliff color value to the gui based on the enum
cliff_color get_color(int value);
//detect if a change has occured in the cliff sensor, if so, then send to gui
void cliff_check_changes();
