/* Host stub for the ESKF replay harness. */
#ifndef STM32_SEQ_H
#define STM32_SEQ_H

#include <stdint.h>

#define UTIL_SEQ_RFU 0

void UTIL_SEQ_SetTask(uint32_t TaskId_bm, uint32_t Task_Prio);
void UTIL_SEQ_RegTask(uint32_t TaskId_bm, uint32_t Flags, void (*Task)(void));

#endif
