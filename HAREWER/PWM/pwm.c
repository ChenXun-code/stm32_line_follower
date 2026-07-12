#include "pwm.h"

/**************************************************************************
函数功能：pwm初始化
入口参数：arr：设为一个时钟频率的最大值  psc： 预分频值
返回  值：无
**************************************************************************/
void PWM_Int(u16 arr,u16 psc)
{
	GPIO_InitTypeDef GPIO_InitStructure;                //定义结构体GPIO_InitStructure
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;      //定义结构体TIM_TimeBaseStructure   
	TIM_OCInitTypeDef TIM_OCInitStructure;              //定义结构体TIM_OCInitStructure
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);//使能PB端口时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);//使能定时器3
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;         //复用模式输出
	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0|GPIO_Pin_1; //PB0 、PB1
	GPIO_InitStructure.GPIO_Speed= GPIO_Speed_50MHz;        //IO口速度
	GPIO_Init(GPIOB,&GPIO_InitStructure);                   //GPIO初始化
	
	TIM_TimeBaseStructure.TIM_Period = arr;                //设置下一个更新活动的自动重装载寄存器的值
	TIM_TimeBaseStructure.TIM_Prescaler = psc;             //预分配值
	TIM_TimeBaseStructure.TIM_ClockDivision = 0;           //时钟分割
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //向上计数
	TIM_TimeBaseInit(TIM3,&TIM_TimeBaseStructure);
	
	TIM_OCInitStructure.TIM_OCMode= TIM_OCMode_PWM1;             //PWM脉冲宽度调制1
	TIM_OCInitStructure.TIM_Pulse = 0;                           //设置待装入捕获比较寄存器的脉冲值
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;    //设置TIM输出极性为高
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;//比较输出使能
	TIM_OC3Init(TIM3,&TIM_OCInitStructure);
	TIM_OC4Init(TIM3,&TIM_OCInitStructure);
	
	TIM_CtrlPWMOutputs(TIM3,ENABLE);//主输出使能
	
	TIM_OC3PreloadConfig(TIM3,TIM_OCPreload_Enable);
	TIM_OC4PreloadConfig(TIM3,TIM_OCPreload_Enable);//使能预装载寄存器
	
	TIM_ARRPreloadConfig(TIM3,ENABLE);              //使能自动装载允许位
	TIM_Cmd(TIM3,ENABLE);//启动定时器3
	
	
}

void Set_PWM(int PWMA,int PWMB)
{
	if(PWMA>0){
		 GPIO_ResetBits(GPIOB, GPIO_Pin_14);
		 GPIO_SetBits(GPIOB, GPIO_Pin_15);	    //正转 AIN1-PB14低电平  AIN2-PB15高电平
			    
	}else{
		 
		GPIO_SetBits(GPIOB, GPIO_Pin_14);	 
		GPIO_ResetBits(GPIOB, GPIO_Pin_15);	 
		PWMA=-PWMA;															//反转 AIN1-PB14高电平  AIN2-PB15低电平  pwm取绝对值
	}
	
	if(PWMB>0){
		GPIO_SetBits(GPIOB, GPIO_Pin_13);
		GPIO_ResetBits(GPIOB, GPIO_Pin_12);     //正转 BIN1-PB13高电平  BIN2-PB12低电平

	}else{
		GPIO_ResetBits(GPIOB, GPIO_Pin_13); 
		GPIO_SetBits(GPIOB, GPIO_Pin_12);     	 		
		PWMB=-PWMB;															//反转 BIN1-PB13低电平  BIN2-PB12高电平  pwm取绝对值
	}
	
  TIM_SetCompare4(TIM3,PWMA);  //A电机设置pwm  PB1
	TIM_SetCompare3(TIM3,PWMB);	 //B电机设置pwm	 PB0
}

