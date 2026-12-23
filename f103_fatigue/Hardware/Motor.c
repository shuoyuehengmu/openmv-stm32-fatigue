#include "stm32f10x.h"
#include "Motor.h"

/*
 * TB6612 Pin Allocation (STM32F103C8):
 *   PWMA  : PA0 (TIM2_CH1)
 *   PWMB  : PA1 (TIM2_CH2)
 *   AIN1  : PB12
 *   AIN2  : PB13
 *   BIN1  : PB14
 *   BIN2  : PB15
 *   STBY  : PB8
 */

/* ---- Direction macros (BSRR: bits 0-15 set, 16-31 reset) ---- */
#define AIN1_H()  GPIOB->BSRR = GPIO_Pin_12
#define AIN1_L()  GPIOB->BRR  = GPIO_Pin_12
#define AIN2_H()  GPIOB->BSRR = GPIO_Pin_13
#define AIN2_L()  GPIOB->BRR  = GPIO_Pin_13
#define BIN1_H()  GPIOB->BSRR = GPIO_Pin_14
#define BIN1_L()  GPIOB->BRR  = GPIO_Pin_14
#define BIN2_H()  GPIOB->BSRR = GPIO_Pin_15
#define BIN2_L()  GPIOB->BRR  = GPIO_Pin_15
#define STBY_H()  GPIOB->BSRR = GPIO_Pin_8
#define STBY_L()  GPIOB->BRR  = GPIO_Pin_8

#define MOTOR_LEFT_FWD()   do { AIN1_H(); AIN2_L(); } while(0)
#define MOTOR_LEFT_REV()   do { AIN1_L(); AIN2_H(); } while(0)
#define MOTOR_LEFT_BRAKE() do { AIN1_H(); AIN2_H(); } while(0)
#define MOTOR_RIGHT_FWD()  do { BIN1_H(); BIN2_L(); } while(0)
#define MOTOR_RIGHT_REV()  do { BIN1_L(); BIN2_H(); } while(0)
#define MOTOR_RIGHT_BRAKE() do { BIN1_H(); BIN2_H(); } while(0)

/* PWM: TIM2, PSC=17, ARR=999 -> 72MHz/18/1000 = 4kHz */
#define PWM_DUTY_90  900
#define PWM_DUTY_80  800
#define PWM_DUTY_70  700
#define PWM_DUTY_65  650
#define PWM_DUTY_50  500
#define PWM_DUTY_40  400

/* ---- Soft ramp state ---- */
static uint16_t g_target_ccr1 = 0, g_target_ccr2 = 0;
static uint16_t g_cur_ccr1   = 0, g_cur_ccr2   = 0;
static uint8_t  g_cmd = 'S';

void Motor_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef  TIM_OCInitStructure;

    /* ---- GPIO clocks ---- */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    /* AIN1(PB12), AIN2(PB13), BIN1(PB14), BIN2(PB15): push-pull outputs */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* STBY(PB8): push-pull output */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* Start in short brake + standby off */
    MOTOR_LEFT_BRAKE();
    MOTOR_RIGHT_BRAKE();
    STBY_L();

    /* PWMA(PA0), PWMB(PA1): AF push-pull (TIM2_CH1/CH2) */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* ---- TIM2 PWM init ---- */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler         = 18 - 1;   /* 72MHz/18 = 4MHz */
    TIM_TimeBaseStructure.TIM_Period            = 1000 - 1; /* 4MHz/1000 = 4kHz */
    TIM_TimeBaseStructure.TIM_ClockDivision     = 0;
    TIM_TimeBaseStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(TIM2, &TIM_OCInitStructure);  /* PA0 */
    TIM_OC2Init(TIM2, &TIM_OCInitStructure);  /* PA1 */

    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    /* Enable driver */
    STBY_H();
}

/* ---- Soft ramp: step 50 per 10ms = 5000/ms ---- */
void Motor_Loop(void)
{
    if (g_cur_ccr1 < g_target_ccr1) {
        g_cur_ccr1 += 50;
        if (g_cur_ccr1 > g_target_ccr1) g_cur_ccr1 = g_target_ccr1;
    } else if (g_cur_ccr1 > g_target_ccr1) {
        if (g_cur_ccr1 > 50) g_cur_ccr1 -= 50;
        else g_cur_ccr1 = 0;
    }

    if (g_cur_ccr2 < g_target_ccr2) {
        g_cur_ccr2 += 50;
        if (g_cur_ccr2 > g_target_ccr2) g_cur_ccr2 = g_target_ccr2;
    } else if (g_cur_ccr2 > g_target_ccr2) {
        if (g_cur_ccr2 > 50) g_cur_ccr2 -= 50;
        else g_cur_ccr2 = 0;
    }

    TIM_SetCompare1(TIM2, g_cur_ccr1);
    TIM_SetCompare2(TIM2, g_cur_ccr2);
}

/* ---- Car control ---- */
void Car_Forward(void)
{
    MOTOR_LEFT_FWD();
    MOTOR_RIGHT_FWD();
    g_target_ccr1 = PWM_DUTY_70;
    g_target_ccr2 = PWM_DUTY_70;
    g_cmd = 'F';
}

void Car_Backward(void)
{
    MOTOR_LEFT_REV();
    MOTOR_RIGHT_REV();
    g_target_ccr1 = PWM_DUTY_70;
    g_target_ccr2 = PWM_DUTY_70;
    g_cmd = 'B';
}

void Car_Left(void)
{
    MOTOR_LEFT_REV();
    MOTOR_RIGHT_FWD();
    g_target_ccr1 = PWM_DUTY_40;
    g_target_ccr2 = PWM_DUTY_70;
    g_cmd = 'L';
}

void Car_Right(void)
{
    MOTOR_LEFT_FWD();
    MOTOR_RIGHT_REV();
    g_target_ccr1 = PWM_DUTY_70;
    g_target_ccr2 = PWM_DUTY_40;
    g_cmd = 'R';
}

void Car_Stop(void)
{
    MOTOR_LEFT_BRAKE();
    MOTOR_RIGHT_BRAKE();
    g_target_ccr1 = 0;
    g_target_ccr2 = 0;
    g_cmd = 'S';
}
