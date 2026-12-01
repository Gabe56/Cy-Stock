#include "scanning.h"
#include "geometry.h"
#include "lcd.h"
#include "uart.h"
#include "ir.h"
#include "servo.h"
#include "ping.h"

State robot_state = {{0, 0}, 0.0};
int main() {
    scanning_init(&robot_state);
    while(1) {
        char byte = uart_receive();
        if(byte == 'h') {
            scanning_raw_scan();
            scanning_plot_data();
            scanning_parse_objects();
        }
    }
}
