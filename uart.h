/*
 * uart.h
 *
 *  Created on: Oct 7, 2026
 *      Author: gapelaez
 */

#ifndef UART_H_
#define UART_H_

#include "geometry.h"

void init_uart(int baud);
void uart_send(char data);
char* uart_receive_str_blocking();
char* uart_receive_str();
char uart_receive_blocking();
char uart_receive();
void uart_send_str(char* str);
void uart_clear_buf();
void uart_end();
void uart_scan_start();
void uart_send_point(Point* point);
//void uart_send_robot_state(State* state);

#endif /* UART_H_ */
