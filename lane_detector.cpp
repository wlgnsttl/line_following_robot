#include "lane_detector.h"

uint8_t sensor_width = 0;
uint16_t sensor_mean_val = 0;
uint16_t thr_black = 0;

uint8_t falling_edge_cnt = 0;
uint8_t rising_edge_cnt = 0;
uint8_t falling_edge[MAX_EDGE_STORE_SIZE] = {0};
uint8_t rising_edge[MAX_EDGE_STORE_SIZE] = {0};

int16_t lane_width = 0;
int16_t lane_center = 0;

void calibrate_lane_detector(const uint16_t *data, uint8_t init_width_value)
{
  sensor_width = init_width_value;

  detect_lane_center(data, init_width_value/2);
}

void convert_edge_to_monitor(uint16_t *arr)
{
  for (uint8_t i=0; i < sensor_width; i++) {
    arr[i] = 500;
  }
  for (uint8_t i=0; i< falling_edge_cnt; i++) {
    arr[falling_edge[i]] = 300;
  }
  for (uint8_t i=0; i< rising_edge_cnt; i++) {
    arr[rising_edge[i]] = 700;
  }
  arr[lane_center] = 1000;
}

static void get_thr_val(const uint16_t *data)
{
  uint32_t sum_data = 0;
  uint16_t min_data = UINT16_MAX;
  for (uint8_t i = 0; i < sensor_width; i++) {
    if (min_data > data[i]) {
      min_data = data[i];
    }
    sum_data += data[i];
  }
  sum_data /= (uint32_t)sensor_width;
  sensor_mean_val = (uint16_t)sum_data;

  thr_black = (sensor_mean_val + min_data) / 2;
}

static void detect_line_edge(const uint16_t *data)
{
  falling_edge_cnt = 0;
  rising_edge_cnt = 0;

  const uint_fast8_t diff_size = sensor_width - DIFF_WINDOW_WIDTH;
  const int_fast16_t tmp_width = DIFF_WINDOW_WIDTH - 1;

  int_fast16_t tmp_diff_val = 0;
  for (uint_fast8_t i=0; i < diff_size; i++) {
    tmp_diff_val = ((int_fast16_t)data[i+tmp_width] - (int_fast16_t)data[i]) / tmp_width;

    if (tmp_diff_val > THR_EDGE) {
      if (data[i-tmp_width] < thr_black) {
        rising_edge[rising_edge_cnt++] = i;
      }
      else if (i < tmp_width) {
        rising_edge[rising_edge_cnt++] = i;
      }
    }
    else if (tmp_diff_val < -THR_EDGE) {
      if (data[i+tmp_width] < thr_black) {
        falling_edge[falling_edge_cnt++] = i;
      }
    }
  }
}

inline static void find_both_line(int16_t &tmp_left_line, int16_t &tmp_right_line, int16_t tmp_center)
{
  for (int16_t i = rising_edge_cnt - 1 ; i >= 0; i--) {
    if (rising_edge[i] < tmp_center) {
      tmp_left_line = rising_edge[i];
      break;
    } 
  }
  for (int16_t i = 0; i < falling_edge_cnt; i++) {
    if (falling_edge[i] > tmp_center) {
      tmp_right_line = falling_edge[i];
      break;
    } 
  }
}

bool detect_lane_center(const uint16_t *data, int16_t prev_lane_center)
{
  get_thr_val(data);
  if (sensor_mean_val < THR_BLACK) {
    return false;
  }

  detect_line_edge(data);

  int16_t tmp_left_line = INT16_MAX;
  int16_t tmp_right_line = INT16_MAX;

  find_both_line(tmp_left_line, tmp_right_line, prev_lane_center);

  if (tmp_left_line == INT16_MAX && tmp_right_line != INT16_MAX) {
    /* 
     * 왼쪽 라인 감지 실패
     */
    tmp_left_line = tmp_right_line - lane_width;
  }
  else if (tmp_left_line != INT16_MAX && tmp_right_line == INT16_MAX) {
    /* 
     * 오른쪽 라인 감지 실패
     */
    tmp_right_line = tmp_left_line + lane_width;
  }

  int16_t tmp_lane_width = tmp_right_line - tmp_left_line;
  
  if (tmp_lane_width < lane_width * THR_LANE_WIDTH_DIFF) {
    return true;
  }

  int16_t tmp_lane_center = (tmp_right_line + tmp_left_line)/2;
  int16_t tmp_lane_center_diff = abs(prev_lane_center - tmp_lane_center);

  if (tmp_lane_center_diff > THR_LANE_CENTER_DIFF) {
    return true;
  }

  lane_center = tmp_lane_center;
  lane_width = tmp_lane_width;
  return true;
}




