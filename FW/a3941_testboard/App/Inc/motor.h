#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#define MOTOR_COUNT 4U

void Motor_Init(void);
void Motor_Write(uint32_t index, int32_t percent);
void Motor_ClearFault(void);
void Encoder_Update(int32_t position[MOTOR_COUNT]);

#endif
