#include "stm32f10x.h"

#include "delay.h"
#include "gpio.h"
#include "moto.h"
#include "pwm.h"
#include "adc.h"
#include "usart.h"
#include "encoder.h"
#include "timer.h"
#include "line_follower.h"
#include "OLED.h"
 /**************************************************************************
作者：平衡小车之家
我的淘宝小店：http://shop114407458.taobao.com/
**************************************************************************/

int TargetVelocity_A=20;  //A电机闭环控制目标速度
int TargetVelocity_B=20;  //B电机闭环控制目标速度
float Velcity_Kp=1,  Velcity_Ki=3,  Velcity_Kd; //PID参数
int encoder_A,encoder_B;  //编码器读取变量
int Velocity_PWMA=0,Velocity_PWMB=0;  //pwm设置变量
u16 adcx;   //adc寄存器值
float vcc;  //电源电压值

#define LINE_CAL_SENSOR_NUM             4
#define LINE_CAL_MISS_TIME              0xFFFF
#define LINE_CAL_PWM                    2200
#define LINE_CAL_SAMPLE_MS              2
#define LINE_CAL_TIMEOUT_MS             1600
#define LINE_CAL_OK_WINDOW_MS           30
#define LINE_CAL_DISPLAY_MS             2500

static void LineFollower_ShowCalibrationResult(u16 hit_ms[LINE_CAL_SENSOR_NUM])
{
    u8 i;
    u8 miss_index = 0;
    u8 has_miss = 0;
    u8 early_index = 0;
    u8 late_index = 0;
    u16 min_time = LINE_CAL_MISS_TIME;
    u16 max_time = 0;
    u16 spread = 0;

    printf("line sensor calibration result: ");
    for (i = 0; i < LINE_CAL_SENSOR_NUM; i++) {
        if (hit_ms[i] == LINE_CAL_MISS_TIME) {
            printf("S%d=MISS ", i + 1);
            if (!has_miss) miss_index = i;
            has_miss = 1;
        } else {
            printf("S%d=%dms ", i + 1, hit_ms[i]);
            if (hit_ms[i] < min_time) {
                min_time = hit_ms[i];
                early_index = i;
            }
            if (hit_ms[i] > max_time) {
                max_time = hit_ms[i];
                late_index = i;
            }
        }
    }
    printf("\r\n");

    OLED_Clear();
    if (has_miss) {
        OLED_ShowString(1, 1, "CAL MISS");
        OLED_ShowString(2, 1, "S");
        OLED_ShowNum(2, 2, miss_index + 1, 1);
        OLED_ShowString(2, 4, "+SENS");
        OLED_ShowString(3, 1, "CHECK WIRE");
        printf("cal advice: S%d did not see black, increase sensitivity or check wiring\r\n", miss_index + 1);
        return;
    }

    spread = max_time - min_time;
    OLED_ShowString(1, 1, "CAL SP:");
    OLED_ShowNum(1, 8, spread, 3);

    if (spread <= LINE_CAL_OK_WINDOW_MS) {
        OLED_ShowString(2, 1, "CAL OK");
        OLED_ShowString(3, 1, "SENS EVEN");
        printf("cal advice: sensor sensitivity is even, spread=%dms\r\n", spread);
    } else {
        OLED_ShowString(2, 1, "EAR:S");
        OLED_ShowNum(2, 6, early_index + 1, 1);
        OLED_ShowString(2, 8, "-SENS");
        OLED_ShowString(3, 1, "LAT:S");
        OLED_ShowNum(3, 6, late_index + 1, 1);
        OLED_ShowString(3, 8, "+SENS");
        OLED_ShowString(4, 1, "ADJUST KNOB");
        printf("cal advice: S%d triggered early, reduce sensitivity; S%d triggered late, increase sensitivity; spread=%dms\r\n",
               early_index + 1, late_index + 1, spread);
    }
}

static void LineFollower_StartupCalibration(void)
{
    u16 hit_ms[LINE_CAL_SENSOR_NUM];
    u16 elapsed = 0;
    u8 raw;
    u8 i;
    u8 all_hit;

    for (i = 0; i < LINE_CAL_SENSOR_NUM; i++) {
        hit_ms[i] = LINE_CAL_MISS_TIME;
    }

    OLED_Clear();
    OLED_ShowString(1, 1, "CAL READY");
    OLED_ShowString(2, 1, "RUN TO LINE");
    OLED_ShowString(3, 1, "WAIT...");
    printf("line sensor calibration start, car will move forward slowly\r\n");
    delay_ms(1000);

    Set_PWM(LINE_CAL_PWM, LINE_CAL_PWM);

    while (elapsed <= LINE_CAL_TIMEOUT_MS) {
        raw = LineFollower_ReadRaw();

        if ((raw & 0x01) && hit_ms[0] == LINE_CAL_MISS_TIME) hit_ms[0] = elapsed;
        if ((raw & 0x02) && hit_ms[1] == LINE_CAL_MISS_TIME) hit_ms[1] = elapsed;
        if ((raw & 0x04) && hit_ms[2] == LINE_CAL_MISS_TIME) hit_ms[2] = elapsed;
        if ((raw & 0x08) && hit_ms[3] == LINE_CAL_MISS_TIME) hit_ms[3] = elapsed;

        all_hit = 1;
        for (i = 0; i < LINE_CAL_SENSOR_NUM; i++) {
            if (hit_ms[i] == LINE_CAL_MISS_TIME) {
                all_hit = 0;
            }
        }
        if (all_hit) {
            break;
        }

        delay_ms(LINE_CAL_SAMPLE_MS);
        elapsed += LINE_CAL_SAMPLE_MS;
    }

    Set_PWM(0, 0);
    Velocity_PWMA = 0;
    Velocity_PWMB = 0;
    LineFollower_ShowCalibrationResult(hit_ms);
    delay_ms(LINE_CAL_DISPLAY_MS);
}

int main(void)
 {	 	 
   NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); //中断优先级分组	 
   SystemInit(); //配置系统时钟为72M   
   delay_init();    //延时函数初始化
	 uart_init(115200);		//串口初始化
	 adc_Init();				//ADC1-PA6 初始化  只有TB6612带稳压模块版才有获取电池电压的功能，TB6612FNG精简版没有这个功能
	 
   Gpio_Init();    //初始化电机方向控制引脚 A电机 AIN1-PB14 AIN2-PB15 , B电机 BIN1-PB13 BIN2-PB12   
   PWM_Int(7199,0);      //初始化pwm输出 72000 000 /7199+1=10000HZ A电机 定时器3通道4 PB1 , B电机 定时器3通道3 PB0
   Encoder_Init_Tim4();//A电机编码器引脚初始化  A相-PB6 B相-PB7 
	 Encoder_Init_Tim2();//B电机编码器引脚初始化  A相-PA0 B相-PA1
	 
	 	 LineFollower_GPIO_Init(); //S1-PA2 S2-PA3 S3-PA4 S4-PA5
	 OLED_Init();
	 LineFollower_StartupCalibration();
	 OLED_Clear();
	 OLED_ShowString(1, 1, "S:0x00" );
	 OLED_ShowString(2, 1, "E:+00" );
	 OLED_ShowString(3, 1, "A:0000" );
	 OLED_ShowString(4, 1, "B:0000" );
	 TIM1_1ms_Init();//1ms定时器1中断，编码器读取数值和控制时候使用，中断函数在timer.c
   while(1)
	 {
		adcx=Get_adc_Average(ADC_Channel_6,10);  //获取adc的值
		vcc=(float)adcx*(3.3*11/4096);     				//求当前电压  电源电压是adc引脚电压的11倍
		OLED_ShowHexNum(1, 5, LineFollower_ReadRaw(), 2);
		OLED_ShowSignedNum(2, 3, LineFollower_GetLastError(), 2);
		OLED_ShowNum(3, 3, Velocity_PWMA, 4);
		OLED_ShowNum(4, 3, Velocity_PWMB, 4);
		delay_ms(100);
	 }
 }
   

