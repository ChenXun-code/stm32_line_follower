#include "line_follower.h"

#define LINE_ERROR_FILTER_KEEP        0.55f
#define LINE_ERROR_FILTER_NEW         0.45f
#define LINE_INTEGRAL_LIMIT          80.0f

static float g_last_error = 0.0f;
static float g_filtered_error = 0.0f;
static float g_integral = 0.0f;
static int g_line_error = 0;
static int g_line_error_x10 = 0;

static u8 LineFollower_IsActive(u8 level)
{
    return (level == LINE_FOLLOWER_ACTIVE_LEVEL) ? 1 : 0;
}

static int Float_To_X10(float value)
{
    if (value >= 0.0f) {
        return (int)(value * 10.0f + 0.5f);
    }
    return (int)(value * 10.0f - 0.5f);
}

static void LineFollower_SaveError(float error)
{
    g_line_error = (int)error;
    g_line_error_x10 = Float_To_X10(error);
}

void LineFollower_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LINE_FOLLOWER_RCC_GPIO, ENABLE);

    GPIO_InitStructure.GPIO_Pin = LINE_FOLLOWER_ALL_PINS;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(LINE_FOLLOWER_GPIO_PORT, &GPIO_InitStructure);
}

u8 LineFollower_ReadRaw(void)
{
    u8 raw = 0;

    if (LineFollower_IsActive(GPIO_ReadInputDataBit(LINE_FOLLOWER_GPIO_PORT, LINE_FOLLOWER_S1_PIN))) raw |= 0x01;
    if (LineFollower_IsActive(GPIO_ReadInputDataBit(LINE_FOLLOWER_GPIO_PORT, LINE_FOLLOWER_S2_PIN))) raw |= 0x02;
    if (LineFollower_IsActive(GPIO_ReadInputDataBit(LINE_FOLLOWER_GPIO_PORT, LINE_FOLLOWER_S3_PIN))) raw |= 0x04;
    if (LineFollower_IsActive(GPIO_ReadInputDataBit(LINE_FOLLOWER_GPIO_PORT, LINE_FOLLOWER_S4_PIN))) raw |= 0x08;

    return raw;
}

int LineFollower_GetLastError(void)
{
    return g_line_error;
}

int LineFollower_GetLastErrorX10(void)
{
    return g_line_error_x10;
}

float LineFollower_GetErrorFromRaw(u8 raw)
{
    float weighted_sum = 0.0f;
    u8 active_count = 0;

    if (raw == 0x00) {
        return g_filtered_error;
    }

    if (raw & 0x01) {
        weighted_sum += -4.0f;
        active_count++;
    }
    if (raw & 0x02) {
        weighted_sum += -1.0f;
        active_count++;
    }
    if (raw & 0x04) {
        weighted_sum += 1.0f;
        active_count++;
    }
    if (raw & 0x08) {
        weighted_sum += 4.0f;
        active_count++;
    }

    if (active_count == 0) {
        return g_filtered_error;
    }
    if (active_count >= 4) {
        return 0.0f;
    }

    return weighted_sum / (float)active_count;
}

LineFeature_t LineFollower_GetFeatureFromRaw(u8 raw)
{
    if (raw == 0x00) {
        return LINE_FEATURE_GAP;
    }
    if (raw == 0x0F) {
        return LINE_FEATURE_CROSS;
    }
    if (raw == 0x01 || raw == 0x03 || raw == 0x07) {
        return LINE_FEATURE_LEFT_EDGE;
    }
    if (raw == 0x08 || raw == 0x0C || raw == 0x0E) {
        return LINE_FEATURE_RIGHT_EDGE;
    }
    return LINE_FEATURE_NORMAL;
}

void LineFollower_ResetPid(void)
{
    g_last_error = 0.0f;
    g_filtered_error = 0.0f;
    g_integral = 0.0f;
    LineFollower_SaveError(0.0f);
}

float LineFollower_UpdatePidFromRaw(u8 raw, float kp, float ki, float kd)
{
    float raw_error;
    float output;

    raw_error = LineFollower_GetErrorFromRaw(raw);
    g_filtered_error = g_filtered_error * LINE_ERROR_FILTER_KEEP + raw_error * LINE_ERROR_FILTER_NEW;

    if (raw != 0x00 && raw != 0x0F) {
        g_integral += g_filtered_error;
        if (g_integral > LINE_INTEGRAL_LIMIT) g_integral = LINE_INTEGRAL_LIMIT;
        if (g_integral < -LINE_INTEGRAL_LIMIT) g_integral = -LINE_INTEGRAL_LIMIT;
    } else if (raw == 0x0F) {
        g_integral = 0.0f;
    }

    output = kp * g_filtered_error + ki * g_integral + kd * (g_filtered_error - g_last_error);
    g_last_error = g_filtered_error;
    LineFollower_SaveError(g_filtered_error);

    return output;
}

float Line_Follower(float kp, float ki, float kd)
{
    return LineFollower_UpdatePidFromRaw(LineFollower_ReadRaw(), kp, ki, kd);
}
