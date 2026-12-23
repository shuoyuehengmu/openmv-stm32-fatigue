#include "stm32f10x.h"                  // Device header
#include "Voice.h"
#include "Delay.h"

/* GD3800D 只发不收: PB3 软件模拟串口 TX -> 模块 RX
 * 9600 8N1, LSB 先发, 帧格式: 7E + Len + CMD + [PARAM...] + EF
 * 注意: PB3 默认是 JTDO(JTAG), 需关闭 JTAG 复用(保留 SWD)后当普通 IO 用 */

#define VOICE_TX_PIN   GPIO_Pin_3

#define VOICE_TX_H()   GPIOB->BSRR = VOICE_TX_PIN
#define VOICE_TX_L()   GPIOB->BRR  = VOICE_TX_PIN

#define BIT_TIME_US    104          /* 9600bps -> 104us/位 */

static void voice_send_byte(uint8_t b)
{
	uint8_t i;

	/* 起始位 (低) */
	VOICE_TX_L();
	Delay_us(BIT_TIME_US);

	/* 8 位数据, LSB 先发 */
	for (i = 0; i < 8; i++)
	{
		if (b & 0x01) VOICE_TX_H();
		else          VOICE_TX_L();
		b >>= 1;
		Delay_us(BIT_TIME_US);
	}

	/* 停止位 (高) */
	VOICE_TX_H();
	Delay_us(BIT_TIME_US);
}

/* 无参数命令帧: 7E 02 CMD EF */
static void voice_cmd_noparam(uint8_t cmd)
{
	voice_send_byte(0x7E);
	voice_send_byte(0x02);
	voice_send_byte(cmd);
	voice_send_byte(0xEF);
}

/* ================= 播放门控 (非阻塞, 保证两条语音间隔 + 不打断) ================= */

#define VOICE_GAP_MS   2000		/* 两条语音之间的固定间隔 */

/* 各段语音的大致时长(ms), 用于推算"本条何时播完"; 下标 = 段号 1~6
 * 若某段被切断/间隔过长, 按实际录制时长微调这里即可 */
static const uint16_t voice_dur_ms[7] = { 0, 2500, 4000, 2500, 2500, 3000, 2000 };
#define VOICE_DUR_DEFAULT  3000

static volatile uint32_t voice_tick    = 0;	/* 1ms 时基计数 */
static uint32_t          voice_next_ms = 0;	/* 允许播放下一条的最早时刻 */
static uint16_t          voice_pending = 0;	/* 待播段号, 0 = 无 */

/* TIM4: 1ms 时基 (72MHz/7200/10) */
static void voice_timer_init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

	TIM4->PSC  = 7200 - 1;			/* 72MHz / 7200 = 10kHz */
	TIM4->ARR  = 10 - 1;			/* 10kHz / 10   = 1kHz -> 1ms */
	TIM4->EGR  = TIM_EGR_UG;		/* 立即装载 */
	TIM4->SR   = 0;
	TIM4->DIER = TIM_DIER_UIE;		/* 允许更新中断 */
	TIM4->CR1  = TIM_CR1_CEN;		/* 启动定时器 */

	NVIC_EnableIRQ(TIM4_IRQn);
}

void TIM4_IRQHandler(void)
{
	if (TIM4->SR & TIM_SR_UIF)
	{
		TIM4->SR = ~TIM_SR_UIF;		/* 清中断标志 */
		voice_tick++;
	}
}

/* 1ms 时基, 供其它模块做定时用 */
uint32_t Voice_Millis(void)
{
	return voice_tick;
}

void Voice_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

	/* 关闭 JTAG, 保留 SWD; 释放 PB3(JTDO) 为普通 IO */
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

	/* PB3 = 软件串口 TX, 推挽输出, 空闲高电平 */
	GPIO_InitStructure.GPIO_Pin   = VOICE_TX_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	VOICE_TX_H();					/* 空闲保持高 */

	voice_timer_init();
}

/* 登记一条待播语音; 由 Voice_Service 在间隔满足后真正发送, 从而不打断正在播放的语音 */
void Voice_PlayTrack(uint16_t num)
{
	voice_pending = num;
}

/* 主循环中周期调用: 到点了才发送, 保证"旧语音播完 + 2s"再播新的 */
void Voice_Service(void)
{
	uint16_t num, dur;

	if (voice_pending == 0) return;
	if ((int32_t)(voice_tick - voice_next_ms) < 0) return;	/* 未到时间: 继续等, 不打断 */

	num = voice_pending;
	voice_pending = 0;

	voice_send_byte(0x7E);
	voice_send_byte(0x04);				/* Len = CMD + 2 参数 + Len自身 */
	voice_send_byte(CMD_PLAY_TRACK);
	voice_send_byte((uint8_t)(num >> 8));
	voice_send_byte((uint8_t)(num & 0xFF));
	voice_send_byte(0xEF);

	dur = (num <= 6) ? voice_dur_ms[num] : VOICE_DUR_DEFAULT;
	voice_next_ms = voice_tick + dur + VOICE_GAP_MS;	/* 本条播完 + 间隔后才允许下一条 */
}

void Voice_Stop(void)
{
	voice_pending = 0;
	voice_cmd_noparam(CMD_STOP);
}

/* 音量加/减: 立即发送, 不排队、不打断正在播放的语音 */
void Voice_VolUp(void)
{
	voice_cmd_noparam(CMD_VOL_UP);
}

void Voice_VolDown(void)
{
	voice_cmd_noparam(CMD_VOL_DOWN);
}

/* GD3800D 无直接设音量指令, 用音量+/- 逐级逼近 */
void Voice_SetVolume(uint8_t vol)
{
	uint8_t i;

	if (vol > 30) vol = 30;

	for (i = 0; i < 30; i++)			/* 先降到 0 */
	{
		voice_cmd_noparam(CMD_VOL_DOWN);
		Delay_ms(5);
	}

	for (i = 0; i < vol; i++)			/* 再加到目标值 */
	{
		voice_cmd_noparam(CMD_VOL_UP);
		Delay_ms(5);
	}
}
