#ifndef __OLED_H
#define __OLED_H

/* ===== 16x16 汉字字库索引 (字模见 OLED_CNFont.h) ===== */
#define CN_TIRED     0	/* 疲 */
#define CN_LABOR     1	/* 劳 */
#define CN_CHECK     2	/* 检 */
#define CN_TEST      3	/* 测 */
#define CN_SYS       4	/* 系 */
#define CN_SYSTEM    5	/* 统 */
#define CN_STA       6	/* 状 */
#define CN_STATE     7	/* 态 */
#define CN_IDLE      8	/* 待 */
#define CN_MACH      9	/* 机 */
#define CN_MON      10	/* 监 */
#define CN_CTRL     11	/* 控 */
#define CN_REPORT   12	/* 报 */
#define CN_ALARM    13	/* 警 */
#define CN_RX       14	/* 收 */
#define CN_CNT      15	/* 次 */
#define CN_VOL      16	/* 音 */
#define CN_RESET    17	/* 复 */
#define CN_POS      18	/* 位 */

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowCN(uint8_t Line, uint8_t Column, uint8_t Code);
void OLED_ShowCNString(uint8_t Line, uint8_t Column, const uint8_t *Codes, uint8_t Count);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif
