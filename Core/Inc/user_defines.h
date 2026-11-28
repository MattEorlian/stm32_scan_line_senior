#pragma once

#include "stm32f1xx_hal.h"

#define ABS(x) ((x) > 0 ? (x) : -(x))
#define FABS(x) ((x) > 0.0f ? (x) : -(x))

#define TB6612_FORWARD TB6612_DIR_1
#define TB6612_BACKWARD TB6612_DIR_2

// #define THETA 35.6598f
#define THETA 35.6598f

#define T_MAIN_LOOP_INTERVAL 10

#define MSGT_SIZE 105

#define IS_HYPERMODE_ON 0//hyper mode!!!!

/*
 * 0 : no test mode
 * 1 : 1 + 3
 * 2 : 1 senior
 * 3 : 1 incplt
 */
#define TEST_MODE 1