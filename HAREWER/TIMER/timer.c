#include "timer.h"
#include "encoder.h"
#include "pwm.h"
#include "usart.h"
#include "moto.h"
#include "stm32f10x.h"
#include "line_follower.h"

#define LINE_BASE_PWM                   6000
#define LINE_CROSS_PWM                  2800
#define LINE_GAP_PWM                    2300
#define LINE_TURN_INNER_PWM            	-4000
#define LINE_TURN_OUTER_PWM             6000
#define LINE_BLIND_INNER_PWM            2000
#define LINE_BLIND_OUTER_PWM            7800
#define LINE_MAX_PWM                    5200
#define LINE_NORMAL_MIN_PWM             800
#define LINE_PWM_STEP                   320

#define LINE_KP                         300.0f
#define LINE_KI                         0.0f
#define LINE_KD                         270.0f
#define LINE_CORRECTION_LIMIT           1500
#define LINE_GAP_CORRECTION             650

#define LINE_TURN_ENTER_TICKS           15
#define LINE_TURN_DELAY_TICKS          	90//Ò»¿ªÊ¼60
#define LINE_TURN_MIN_TICKS             120
#define LINE_TURN_TIMEOUT_TICKS         1500
#define LINE_BLIND_ENTER_TICKS          10
#define LINE_BLIND_TIMEOUT_TICKS        220
#define LINE_GAP_ENTER_TICKS            30
#define LINE_GAP_MIN_TICKS              40
#define LINE_GAP_TIMEOUT_TICKS          450
#define LINE_CROSS_ENTER_TICKS          20
#define LINE_CROSS_MIN_TICKS            100
#define LINE_CROSS_TIMEOUT_TICKS        350
#define LINE_CROSS_LOCKOUT_TICKS        180

#define LINE_MODE_NORMAL                0
#define LINE_MODE_GAP                   1
#define LINE_MODE_LEFT_TURN             2
#define LINE_MODE_RIGHT_TURN            3
#define LINE_MODE_CROSS                 4
#define LINE_MODE_BLIND                 5

extern int encoder_A,encoder_B;
extern int Velocity_PWMA,Velocity_PWMB;
extern float vcc;

static int Limit_Int(int value, int min_value, int max_value)
{
    if (value > max_value) return max_value;
    if (value < min_value) return min_value;
    return value;
}

static int Ramp_To(int current, int target)
{
    if (target > current + LINE_PWM_STEP) return current + LINE_PWM_STEP;
    if (target < current - LINE_PWM_STEP) return current - LINE_PWM_STEP;
    return target;
}

static void Apply_Ramped_PWM(int target_a, int target_b)
{
    target_a = Limit_Int(target_a, -LINE_MAX_PWM, LINE_MAX_PWM);
    target_b = Limit_Int(target_b, -LINE_MAX_PWM, LINE_MAX_PWM);

    Velocity_PWMA = Ramp_To(Velocity_PWMA, target_a);
    Velocity_PWMB = Ramp_To(Velocity_PWMB, target_b);

    Set_PWM(Velocity_PWMA, Velocity_PWMB);
}

static u8 Is_Center_On_Line(u8 raw)
{
    return (raw & 0x06) ? 1 : 0;
}
static int Get_Line_Direction(u8 raw)
{
    if ((raw & 0x03) && !(raw & 0x0C)) return -1;
    if ((raw & 0x0C) && !(raw & 0x03)) return 1;
    if (LineFollower_GetLastErrorX10() < -8) return -1;
    if (LineFollower_GetLastErrorX10() > 8) return 1;
    return 0;
}

static void Apply_Differential_Turn(int direction, int inner_pwm, int outer_pwm)
{
    if (direction < 0) {
        Apply_Ramped_PWM(inner_pwm, outer_pwm);
    } else if (direction > 0) {
        Apply_Ramped_PWM(outer_pwm, inner_pwm);
    } else {
        Apply_Ramped_PWM(LINE_BASE_PWM, LINE_BASE_PWM);
    }
}

static void Apply_Blind_Inertia(int direction)
{
    Apply_Differential_Turn(direction, LINE_BLIND_INNER_PWM, LINE_BLIND_OUTER_PWM);
}

static void Apply_Normal_Line(u8 raw)
{
    int correction;
    int target_a;
    int target_b;

    correction = (int)LineFollower_UpdatePidFromRaw(raw, LINE_KP, LINE_KI, LINE_KD);
    correction = Limit_Int(correction, -LINE_CORRECTION_LIMIT, LINE_CORRECTION_LIMIT);

    target_a = Limit_Int(LINE_BASE_PWM + correction, LINE_NORMAL_MIN_PWM, LINE_MAX_PWM);
    target_b = Limit_Int(LINE_BASE_PWM - correction, LINE_NORMAL_MIN_PWM, LINE_MAX_PWM);

    Apply_Ramped_PWM(target_a, target_b);
}

static void Apply_Gap_Recovery(void)
{
    int error_x10;
    int correction;

    error_x10 = LineFollower_GetLastErrorX10();
    correction = 0;

    if (error_x10 > 8) {
        correction = LINE_GAP_CORRECTION;
    } else if (error_x10 < -8) {
        correction = -LINE_GAP_CORRECTION;
    }

    Apply_Ramped_PWM(LINE_GAP_PWM + correction, LINE_GAP_PWM - correction);
}

void TIM1_1ms_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_TimeBaseStructure.TIM_Period = 9;
    TIM_TimeBaseStructure.TIM_Prescaler = 7199;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

void TIM1_UP_IRQHandler(void)
{
    static uint32_t counter = 0;
    static u8 line_mode = LINE_MODE_NORMAL;
    static u8 left_detect_ticks = 0;
    static u8 right_detect_ticks = 0;
    static u8 gap_detect_ticks = 0;
    static u8 cross_detect_ticks = 0;
    static u8 cross_lockout_ticks = 0;
    static u16 mode_ticks = 0;
    static int turn_memory = 0;
    int raw_direction;
    LineFeature_t feature;
    u8 line_raw;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

        encoder_A = Read_Encoder(4);
        encoder_B = Read_Encoder(2);

        line_raw = LineFollower_ReadRaw();
        feature = LineFollower_GetFeatureFromRaw(line_raw);
        raw_direction = Get_Line_Direction(line_raw);
        if (raw_direction != 0) {
            turn_memory = raw_direction;
        }

        if (cross_lockout_ticks > 0) {
            cross_lockout_ticks--;
        }

        if (line_mode == LINE_MODE_NORMAL)
        {
            if (feature == LINE_FEATURE_CROSS && cross_lockout_ticks == 0)
            {
                cross_detect_ticks++;
                left_detect_ticks = 0;
                right_detect_ticks = 0;
                gap_detect_ticks = 0;
            }
            else if (feature == LINE_FEATURE_GAP)
            {
                gap_detect_ticks++;
                cross_detect_ticks = 0;
                left_detect_ticks = 0;
                right_detect_ticks = 0;
            }
            else if (feature == LINE_FEATURE_LEFT_EDGE)
            {
                left_detect_ticks++;
                right_detect_ticks = 0;
                gap_detect_ticks = 0;
                cross_detect_ticks = 0;
            }
            else if (feature == LINE_FEATURE_RIGHT_EDGE)
            {
                right_detect_ticks++;
                left_detect_ticks = 0;
                gap_detect_ticks = 0;
                cross_detect_ticks = 0;
            }
            else
            {
                left_detect_ticks = 0;
                right_detect_ticks = 0;
                gap_detect_ticks = 0;
                cross_detect_ticks = 0;
            }

            if (cross_detect_ticks >= LINE_CROSS_ENTER_TICKS)
            {
                line_mode = LINE_MODE_CROSS;
                mode_ticks = 0;
                cross_detect_ticks = 0;
            }
            else if (gap_detect_ticks >= LINE_BLIND_ENTER_TICKS && turn_memory != 0)
            {
                line_mode = LINE_MODE_BLIND;
                mode_ticks = 0;
                gap_detect_ticks = 0;
            }
            else if (gap_detect_ticks >= LINE_GAP_ENTER_TICKS)
            {
                line_mode = LINE_MODE_GAP;
                mode_ticks = 0;
                gap_detect_ticks = 0;
            }
            else if (left_detect_ticks >= LINE_TURN_ENTER_TICKS)
            {
                line_mode = LINE_MODE_LEFT_TURN;
                mode_ticks = 0;
                left_detect_ticks = 0;
            }
            else if (right_detect_ticks >= LINE_TURN_ENTER_TICKS)
            {
                line_mode = LINE_MODE_RIGHT_TURN;
                mode_ticks = 0;
                right_detect_ticks = 0;
            }
        }

        switch (line_mode)
        {
            case LINE_MODE_CROSS:
                mode_ticks++;
                Apply_Ramped_PWM(LINE_CROSS_PWM, LINE_CROSS_PWM);

                if ((mode_ticks >= LINE_CROSS_MIN_TICKS && feature != LINE_FEATURE_CROSS) ||
                    mode_ticks >= LINE_CROSS_TIMEOUT_TICKS)
                {
                    line_mode = LINE_MODE_NORMAL;
                    mode_ticks = 0;
                    cross_lockout_ticks = LINE_CROSS_LOCKOUT_TICKS;
                    LineFollower_ResetPid();
                }
                break;

            case LINE_MODE_GAP:
                mode_ticks++;
                Apply_Gap_Recovery();

                if ((mode_ticks >= LINE_GAP_MIN_TICKS && feature != LINE_FEATURE_GAP) ||
                    mode_ticks >= LINE_GAP_TIMEOUT_TICKS)
                {
                    line_mode = LINE_MODE_NORMAL;
                    mode_ticks = 0;
                    LineFollower_ResetPid();
                }
                break;
            case LINE_MODE_BLIND:
                mode_ticks++;
                Apply_Blind_Inertia(turn_memory);

                if (feature != LINE_FEATURE_GAP)
                {
                    line_mode = LINE_MODE_NORMAL;
                    mode_ticks = 0;
                    LineFollower_ResetPid();
                }
                else if (mode_ticks >= LINE_BLIND_TIMEOUT_TICKS)
                {
                    line_mode = LINE_MODE_GAP;
                    mode_ticks = 0;
                }
                break;

            case LINE_MODE_LEFT_TURN:
                mode_ticks++;
                if (mode_ticks <= LINE_TURN_DELAY_TICKS) {
                    Apply_Ramped_PWM(LINE_BASE_PWM, LINE_BASE_PWM);
                    break;
                }

                Apply_Differential_Turn(-1, LINE_TURN_INNER_PWM, LINE_TURN_OUTER_PWM);

                if ((mode_ticks >= (LINE_TURN_DELAY_TICKS + LINE_TURN_MIN_TICKS) && Is_Center_On_Line(line_raw)) ||
                    mode_ticks >= (LINE_TURN_DELAY_TICKS + LINE_TURN_TIMEOUT_TICKS))
                {
                    line_mode = LINE_MODE_NORMAL;
                    mode_ticks = 0;
                    LineFollower_ResetPid();
                }
                break;

            case LINE_MODE_RIGHT_TURN:
                mode_ticks++;
                if (mode_ticks <= LINE_TURN_DELAY_TICKS) {
                    Apply_Ramped_PWM(LINE_BASE_PWM, LINE_BASE_PWM);
                    break;
                }

                Apply_Differential_Turn(1, LINE_TURN_INNER_PWM, LINE_TURN_OUTER_PWM);

                if ((mode_ticks >= (LINE_TURN_DELAY_TICKS + LINE_TURN_MIN_TICKS) && Is_Center_On_Line(line_raw)) ||
                    mode_ticks >= (LINE_TURN_DELAY_TICKS + LINE_TURN_TIMEOUT_TICKS))
                {
                    line_mode = LINE_MODE_NORMAL;
                    mode_ticks = 0;
                    LineFollower_ResetPid();
                }
                break;

            case LINE_MODE_NORMAL:
            default:
                Apply_Normal_Line(line_raw);
                break;
        }

        counter++;
        if (counter >= 1000)
        {
            counter = 0;
            printf("line follow, vcc=%6.2f V, sensor=0x%02X, err_x10=%d, mode=%d\r\n", vcc, line_raw, LineFollower_GetLastErrorX10(), line_mode);
            printf("A encoder=%d, A-PWM=%d, B encoder=%d, B-PWM=%d\r\n", encoder_A, Velocity_PWMA, encoder_B, Velocity_PWMB);
        }
    }
}




