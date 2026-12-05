/* Host stub for the ESKF replay harness: just enough of the HAL types for
 * the FlySight headers that attitude.c pulls in. */
#ifndef STM32WBXX_HAL_H
#define STM32WBXX_HAL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

#endif
