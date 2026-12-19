//
// 无源蜂鸣器 (磁性 transducer) 驱动 —— MLT-5020, 低边 NPN 驱动
//
// 硬件: TIM12_CH2 (PB15) -> R20 22R -> Q2(S8050) 基极, R22 10K 下拉
//       VCC_3V3 -> 蜂鸣器 -> Q2 集电极, D5(SD103AWS) 续流, C17 100nF
// 说明: MLT-5020 是"无源"磁性蜂鸣器 —— 必须给谐振频率的方波才会响,
//       不是给高电平就响. 典型谐振 2.7kHz / 4kHz, 具体看型号.
//       低边 NPN 驱动 => PWM 高电平 = 导通发声; 方波占空比 50% 基波最强(最响).
//
// Created by zhaol on 2026/12/12.
//

#ifndef __BSP_BUZZER_H__
#define __BSP_BUZZER_H__

#include "main.h"

/* 默认谐振频率: MLT-5020 常见 4kHz; 若声音小改成 2731 试 */
#define BUZZER_FREQ_DEFAULT     4000u
#define BUZZER_FREQ_MIN         200u
#define BUZZER_FREQ_MAX         20000u

/* 音量满量程(千分比), 1000 = 占空比 50% = 最响 */
#define BUZZER_VOLUME_MAX       1000u

/* 初始化: freq_hz 传 0 用默认; 内部按目标频率重算 TIM12 的 PSC/ARR */
void     Buzzer_Init(uint32_t freq_hz);

/* 运行期改频率(会重算 PSC/ARR) */
void     Buzzer_SetFreq(uint32_t freq_hz);
uint32_t Buzzer_GetFreq(void);

/* 音量 0~1000 (映射到 0~50% 占空比) */
void     Buzzer_SetVolume(uint16_t permille);

void     Buzzer_On(void);
void     Buzzer_Off(void);

/* 响 ms 毫秒后停 */
void     Buzzer_Beep(uint32_t ms);

/* 指定频率响 ms 毫秒, 结束后恢复原频率 */
void     Buzzer_Tone(uint32_t freq_hz, uint32_t ms);

#endif /* __BSP_BUZZER_H__ */
