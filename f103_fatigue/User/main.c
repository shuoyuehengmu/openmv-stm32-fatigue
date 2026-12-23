#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "LED.h"
#include "Key.h"
#include "Serial.h"
#include "OLED.h"
#include "Voice.h"

/* ================= 协议 ================= */
#define RX_ALARM   0xB1		/* OpenMV -> STM32: 报警开始 */
#define RX_CLEAR   0xB0		/* OpenMV -> STM32: 报警解除 */
#define RX_FACE_ON 0xB2		/* OpenMV -> STM32: 检测到人脸 */
#define RX_FACE_OFF 0xB3	/* OpenMV -> STM32: 人脸丢失 */
#define TX_RESET   0xA1		/* STM32 -> OpenMV: 复位(重新开始判断) */

/* ================= 无人脸提示 ================= */
#define NOFACE_FIRST_MS   10000	/* 进入无人脸状态后, 首次提示延时 10s */
#define NOFACE_REPEAT_MS  20000	/* 之后每 20s 提示一次 */

/* ================= 语音段号 (TF 卡 0001~0006) ================= */
#define VO_BOOT    1		/* 疲劳检测系统已启动 */
#define VO_WARN1   2		/* 注意, 您已出现疲劳, 请集中注意力 */
#define VO_DANGER  3		/* 危险! 请立即停车休息 */
#define VO_CLEAR   4		/* 状态已恢复, 请保持清醒 */
#define VO_RESET   5		/* 系统已复位, 重新开始检测 */
#define VO_NOFACE  6		/* 请正对摄像头 */

/* ================= 状态机 ================= */
#define ST_IDLE     0		/* 待机 */
#define ST_MONITOR  1		/* 监控中 */
#define ST_ALARM    2		/* 报警中 */

static uint8_t  state = 0xFF;	/* 无效初值, 保证首次 SetState 一定会刷新 LED */
static uint8_t  last_rx = 0;	/* 最近收到的字节, 供 OLED 调试 */
static uint16_t alarm_count = 0;/* 报警次数 */
static uint8_t  oled_dirty = 1;	/* OLED 需要刷新 */

static uint8_t  noface_active = 1;	/* 无人脸状态(开机默认无人脸) */
static uint32_t noface_next_ms = 0;	/* 下次"请对准人脸"提示时刻(ms) */

static uint8_t  volume = 15;		/* 当前音量 0~30, 与开机 Voice_SetVolume(15) 对应 */
#define VOL_MAX   30

/* 固件① 节点验证: PC13 上电闪 3 下即停 (STM32F103C8T6 板载 LED, 低电平点亮) */
static void PC13_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_13;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	GPIO_SetBits(GPIOC, GPIO_Pin_13);		/* 灭 */
}

/* OLED 中文界面 (只在内容变化时刷新, 避免拖慢主循环) */
static void OLED_Refresh(void)
{
	static const uint8_t TITLE[]  = {CN_TIRED, CN_LABOR, CN_CHECK, CN_TEST, CN_SYS, CN_SYSTEM};
	static const uint8_t STA[]    = {CN_STA, CN_STATE};
	static const uint8_t W_IDLE[] = {CN_IDLE, CN_MACH};
	static const uint8_t W_MON[]  = {CN_MON, CN_CTRL};
	static const uint8_t W_ALM[]  = {CN_REPORT, CN_ALARM};
	static const uint8_t W_RST[]  = {CN_RESET, CN_POS};

	/* 布局宽度固定, 直接覆盖即可; 不做整行清空(软件 I2C 清屏耗时长, 会肉眼可见地闪) */
	OLED_ShowCNString(1, 2, TITLE, 6);					/* 疲劳检测系统 */

	OLED_ShowCNString(2, 1, STA, 2);					/* 状态 */
	if (state == ST_ALARM)        OLED_ShowCNString(2, 6, W_ALM, 2);
	else if (state == ST_MONITOR) OLED_ShowCNString(2, 6, W_MON, 2);
	else                          OLED_ShowCNString(2, 6, W_IDLE, 2);

	OLED_ShowCN(3, 1, CN_RX);							/* 收 B2 */
	OLED_ShowHexNum(3, 3, last_rx, 2);
	OLED_ShowCN(3, 6, CN_CNT);							/* 次 003 */
	OLED_ShowNum(3, 8, alarm_count, 3);
	OLED_ShowCN(3, 12, CN_VOL);							/* 音 15 */
	OLED_ShowNum(3, 14, volume, 2);

	OLED_ShowChar(4, 1, '1');							/* 1复位 2音+ 3音- */
	OLED_ShowCNString(4, 2, W_RST, 2);
	OLED_ShowChar(4, 7, '2');
	OLED_ShowCN(4, 8, CN_VOL);
	OLED_ShowChar(4, 10, '+');
	OLED_ShowChar(4, 12, '3');
	OLED_ShowCN(4, 13, CN_VOL);
	OLED_ShowChar(4, 15, '-');
}

static void SetState(uint8_t s)
{
	if (s == state) return;
	state = s;
	if (s == ST_ALARM)		/* 报警: 红灯亮, 绿灯灭 */
	{
		Green_OFF();
		Red_ON();
		Voice_PlayTrack(VO_DANGER);		/* 危险语音 */
	}
	else					/* IDLE / MONITOR: 绿灯亮, 红灯灭 */
	{
		Green_ON();
		Red_OFF();
	}
	oled_dirty = 1;
}

/* KEY1: 复位 / 让 OpenMV 重新开始判断 */
static void OnStartKey(void)
{
	Serial_SendByte(TX_RESET);
	SetState(ST_MONITOR);
	Voice_PlayTrack(VO_RESET);			/* 复位语音 */
}

/* KEY2: 音量加一级 */
static void OnVolUpKey(void)
{
	if (volume < VOL_MAX)
	{
		volume++;
		Voice_VolUp();
		oled_dirty = 1;
	}
}

/* KEY3: 音量减一级 */
static void OnVolDownKey(void)
{
	if (volume > 0)
	{
		volume--;
		Voice_VolDown();
		oled_dirty = 1;
	}
}

int main(void)
{
	uint8_t i;
	uint8_t b, k;

	PC13_Init();
	LED_Init();
	Key_Init();
	Serial_Init();
	Voice_Init();
	OLED_Init();

	/* 上电指示: PC13 闪 3 下即停 */
	for (i = 0; i < 3; i++)
	{
		GPIO_ResetBits(GPIOC, GPIO_Pin_13);
		Delay_ms(200);
		GPIO_SetBits(GPIOC, GPIO_Pin_13);
		Delay_ms(200);
	}

	OLED_Clear();
	SetState(ST_IDLE);

	/* 语音模块上电较慢, 稍等再设音量并播开机提示 */
	Delay_ms(500);
	Voice_SetVolume(15);
	Delay_ms(200);
	Voice_PlayTrack(VO_BOOT);

	/* 开机默认无人脸: 10s 后开始"请对准人脸"提示 */
	noface_next_ms = Voice_Millis() + NOFACE_FIRST_MS;

	while (1)
	{
		/* 1) 收 OpenMV 报警信号 */
		while (Serial_ReadByte(&b))
		{
			if (last_rx != b)		/* 心跳重复字节不再触发 OLED 刷新 */
			{
				last_rx = b;
				oled_dirty = 1;
			}
			if (b == RX_ALARM)
			{
				alarm_count++;
				SetState(ST_ALARM);
			}
			else if (b == RX_CLEAR)
			{
				if (state == ST_ALARM)
					Voice_PlayTrack(VO_CLEAR);	/* 已恢复语音 */
				SetState(ST_MONITOR);
			}
			else if (b == RX_FACE_ON)
			{
				noface_active = 0;			/* 有人脸: 取消无人脸提示 */
			}
			else if (b == RX_FACE_OFF)
			{
				if (!noface_active)			/* 仅在"有人脸->无人脸"翻转时重新计时 */
				{
					noface_active = 1;
					noface_next_ms = Voice_Millis() + NOFACE_FIRST_MS;
				}
			}
		}

		/* 无人脸: 首次 10s 后提示, 之后每 20s 一次 */
		if (noface_active &&
		    (int32_t)(Voice_Millis() - noface_next_ms) >= 0)
		{
			Voice_PlayTrack(VO_NOFACE);
			noface_next_ms = Voice_Millis() + NOFACE_REPEAT_MS;
		}

		/* 2) 按键: K1=复位, K2=音量加, K3=音量减, K4=暂不用 */
		k = Key_GetNum();
		if (k == 1)      OnStartKey();
		else if (k == 2) OnVolUpKey();
		else if (k == 3) OnVolDownKey();

		/* 3) 语音播报服务 (间隔控制, 不打断正在播放的语音) */
		Voice_Service();

		/* 4) OLED 刷新 */
		if (oled_dirty)
		{
			OLED_Refresh();
			oled_dirty = 0;
		}
	}
}
