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

typedef struct {
    cliff_color front_right;
    cliff_color front_left;
    cliff_color right;
    cliff_color left;
} cliff_values;

void cliff_calibrate(oi_t* interface);
void cliff_update();
void cliff_init(oi_t* interface);
cliff_values cliff_status();
cliff_color get_color(int value);
void cliff_check_changes();
