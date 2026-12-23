#ifndef __VOICE_H
#define __VOICE_H

/* GD3800D 语音模块驱动 (PB3 软件模拟串口 TX -> 模块 RX, 9600bps, 只发)
 * 帧格式: 7E + Len + CMD + [PARAM...] + EF
 *   Len = 2 + 参数个数 (含 Len 与 CMD 自身)
 *   TF 卡语音文件: 0001.mp3 ~ 0006.mp3, 段号从 1 起
 * 注意: PB3 默认 JTDO(JTAG), 驱动内已关闭 JTAG(保留 SWD)
 *
 * 播放策略: Voice_PlayTrack 只登记请求, 由主循环中的 Voice_Service 负责播放;
 *           两条语音之间自动间隔 VOICE_GAP_MS(2s), 新语音不会打断正在播放的语音 */

void Voice_Init(void);
void Voice_PlayTrack(uint16_t num);	/* 登记待播段号 (1~65535), 不立即播放 */
void Voice_Service(void);			/* 主循环中周期调用, 负责实际播放与间隔控制 */
uint32_t Voice_Millis(void);		/* 1ms 时基, 供其它模块定时用 */
void Voice_SetVolume(uint8_t vol);	/* 0~30, 逐级加减逼近 */
void Voice_VolUp(void);				/* 音量加一级(立即生效) */
void Voice_VolDown(void);			/* 音量减一级(立即生效) */
void Voice_Stop(void);

/* GD3800D 命令码 */
#define CMD_PLAY_TRACK  0x41	/* 指定索引播放 */
#define CMD_STOP        0x0E	/* 停止 */
#define CMD_VOL_UP      0x05	/* 音量加 */
#define CMD_VOL_DOWN    0x06	/* 音量减 */

#endif
