#ifndef __LINE_FOLLOWER_H
#define __LINE_FOLLOWER_H

#include "stm32f10x.h"

/*
 * Four-way gray sensor wiring:
 * S1 -> PA2, S2 -> PA3, S3 -> PA4, S4 -> PA5.
 * PA0/PA1 are kept for the TIM2 encoder in the motor demo.
 */
#define LINE_FOLLOWER_GPIO_PORT      GPIOA
#define LINE_FOLLOWER_RCC_GPIO       RCC_APB2Periph_GPIOA
#define LINE_FOLLOWER_S1_PIN         GPIO_Pin_2
#define LINE_FOLLOWER_S2_PIN         GPIO_Pin_3
#define LINE_FOLLOWER_S3_PIN         GPIO_Pin_4
#define LINE_FOLLOWER_S4_PIN         GPIO_Pin_5
#define LINE_FOLLOWER_ALL_PINS       (LINE_FOLLOWER_S1_PIN | LINE_FOLLOWER_S2_PIN | LINE_FOLLOWER_S3_PIN | LINE_FOLLOWER_S4_PIN)

/* Change to Bit_RESET if your sensor outputs low level on the black line. */
#define LINE_FOLLOWER_ACTIVE_LEVEL   Bit_SET

typedef enum {
    LINE_FEATURE_GAP = 0,
    LINE_FEATURE_NORMAL,
    LINE_FEATURE_CROSS,
    LINE_FEATURE_LEFT_EDGE,
    LINE_FEATURE_RIGHT_EDGE
} LineFeature_t;

void LineFollower_GPIO_Init(void);
float Line_Follower(float kp, float ki, float kd);
u8 LineFollower_ReadRaw(void);
int LineFollower_GetLastError(void);
int LineFollower_GetLastErrorX10(void);
float LineFollower_GetErrorFromRaw(u8 raw);
LineFeature_t LineFollower_GetFeatureFromRaw(u8 raw);
float LineFollower_UpdatePidFromRaw(u8 raw, float kp, float ki, float kd);
void LineFollower_ResetPid(void);

#endif
