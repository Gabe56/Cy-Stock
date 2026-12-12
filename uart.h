/*
 * uart.h
 *
 *  Created on: Oct 7, 2026
 *      Author: gapelaez
 */

#ifndef UART_H_
#define UART_H_

#include "geometry.h"
//init uart
void init_uart(int baud);
//send a character
void uart_send(char data);
//receive a str, blocks
char* uart_receive_str_blocking();
//receive a str, does not block
char* uart_receive_str();
//receive a char, blocks
char uart_receive_blocking();
//receive a char, does not block
char uart_receive();
//send a str
void uart_send_str(char* str);
//clear str buffer
void uart_clear_buf();
//send end code
void uart_end();
//send start code
void uart_scan_start();
//send a point
void uart_send_point(Point* point);

#endif /* UART_H_ */
