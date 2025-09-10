#ifndef _LINE_SCAN_CAMERA_DRIVER_H_
#define _LINE_SCAN_CAMERA_DRIVER_H_

#include <Arduino.h>

#define CLK PA0
#define SI  PA1

#define PIXEL_LENGTH 128

void init_line_scan_camera(void);
void get_line_scan_data(unsigned int *arr);
void line_scan_monitor(const unsigned int *arr);
void send_scan_data(const uint16_t *arr);

#endif