#include <stdint.h>
#ifndef _LANE_DETECTOR_H_
#define _LANE_DETECTOR_H_

#include <Arduino.h>
#include <stdint.h>

#define MAX_EDGE_STORE_SIZE 50
#define DIFF_WINDOW_WIDTH 3

#define THR_EDGE 20
#define THR_BLACK 800
#define THR_LANE_WIDTH_DIFF 0.8f
#define THR_LANE_CENTER_DIFF 20

extern uint8_t sensor_width;
extern uint16_t sensor_mean_val;
extern uint16_t thr_black;

extern uint8_t falling_edge_cnt;
extern uint8_t rising_edge_cnt;
extern uint8_t falling_edge_idx[MAX_EDGE_STORE_SIZE];
extern uint8_t rising_edge_idx[MAX_EDGE_STORE_SIZE];

extern int16_t lane_width;
extern int16_t lane_center;

void calibrate_lane_detector(const uint16_t *data, uint8_t init_width_value);

bool detect_lane_center(const uint16_t *data, int16_t prev_lane_center);

void convert_edge_to_monitor(uint16_t *arr);


#endif