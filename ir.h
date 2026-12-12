/*
 * ir.h
 *
 *  Created on: Oct 21, 2026
 *      Author: gapelaez
 */

#ifndef IR_H_
#define IR_H_

#endif /* IR_H_ */
//initialize ir device
void ir_init();
//returns a raw ir measurment from the device, tries to remove ADC noise
int ir_raw();
//returns a distance measurment from the ir sensor
float ir_read();
// calibrate ir (pt2)
void ir_calibrate();
//insertion sort for floats instead of ints
void ir_sort_float(float data[], int data_length);
