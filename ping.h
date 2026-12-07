/*
 * ping.h
 *
 *  Created on: Oct 28, 2026
 *      Author: gapelaez
 */

#ifndef PING_H_
#define PING_H_



#endif /* PING_H_ */

// returned by ping_send when no echo arrives; large on purpose so callers read it as "nothing in range"
#define PING_NO_ECHO 999.0

void ping_init();
float ping_send();
void ping_calibrate();
