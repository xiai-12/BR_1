//
// 无源蜂鸣器 (磁性 transducer) 驱动 —— MLT-5020, 低边 NPN 驱动
//
// 硬件: TIM12_CH2 (PB15) -> R20 22R -> Q2(S8050) 基极, R22 10K 下拉
//       VCC_3V3 -> 蜂鸣器 -> Q2 集电极, D5(SD103AWS) 续流, C17 100nF
//       => PWM 高电平 = Q2 导通 = 蜂鸣器发声
//
// 要点:
//   1) 无源蜂鸣器必须给"谐振频率附近的方波"才响, 给直流不响;
//   2) CubeMX 里 TIM12 的 PSC/Period 只是初值, 本驱动会在运行期按目标
//      频率重算 PSC/ARR, 所以 CubeMX 填什么都不影响最终发声;
//   3) 方波基波幅度 ∝ sin(pi*duty), 占空比 50% 最响, 所以音量 0~1000
//      映射到占空比 0~50%;
//   4) 有续流二极管 D5, 可以直接 PWM 驱动感性负载, 无需额外保护.
//
// Created by zhaol on 2026/12/12.
//

#include "bsp_buzzer.h"
#include "tim.h"

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

static uint32_t s_freq     = BUZZER_FREQ_DEFAULT;   /* 当前频率 Hz           */
static uint32_t s_arr      = 0u;                    /* ARR+1, 即一周期的计数 */
static uint16_t s_volume   = BUZZER_VOLUME_MAX;     /* 当前音量 0~1000       */
static uint8_t  s_is_on    = 0u;                    /* PWM 是否已启动        */

/* -------------------------------------------------------------------------- */
/* 时钟: TIM12 挂在 APB1 上                                                    */
/*   APB1 分频 = 1   -> TIMCLK = PCLK1                                          */
/*   APB1 分频 != 1  -> TIMCLK = 2 * PCLK1                                      */
/*   (用 PCLK1 是否等于 HCLK 来区分这两种情况, 逻辑上与分频值无关)              */
/* -------------------------------------------------------------------------- */
static uint32_t Buzzer_TimClk(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t hclk  = HAL_RCC_GetHCLKFreq();

    return (pclk1 == hclk) ? pclk1 : (pclk1 * 2u);
}

/* 按目标频率重算 PSC / ARR, 并立即产生更新事件让新值生效 */
static void Buzzer_Apply(uint32_t freq_hz)
{
    uint32_t clk;
    uint32_t psc_div;
    uint32_t cnt_hz;
    uint32_t arr;

    if (freq_hz < BUZZER_FREQ_MIN)  freq_hz = BUZZER_FREQ_MIN;
    if (freq_hz > BUZZER_FREQ_MAX)  freq_hz = BUZZER_FREQ_MAX;

    clk = Buzzer_TimClk();

    /* 先把计数频率降到 1MHz 左右, 再算 ARR, 这样分辨率足够 */
    psc_div = clk / 1000000u;
    if (psc_div == 0u) psc_div = 1u;

    cnt_hz = clk / psc_div;
    arr    = cnt_hz / freq_hz;

    if (arr < 2u)      arr = 2u;
    if (arr > 65536u)  arr = 65536u;

    s_arr  = arr;
    s_freq = freq_hz;

    __HAL_TIM_SET_PRESCALER(&htim12, psc_div - 1u);
    __HAL_TIM_SET_AUTORELOAD(&htim12, arr - 1u);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0u);

    /* 立即把新 PSC/ARR 装载进影子寄存器 */
    htim12.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0u);
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

void Buzzer_Init(uint32_t freq_hz)
{
    Buzzer_Apply((freq_hz == 0u) ? BUZZER_FREQ_DEFAULT : freq_hz);
    s_volume = BUZZER_VOLUME_MAX;
    s_is_on  = 0u;

    /* 先确保 PWM 停着, 上电不响 */
    (void)HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0u);
}

void Buzzer_SetFreq(uint32_t freq_hz)
{
    uint8_t was_on = s_is_on;

    if (was_on) {
        (void)HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
    }

    Buzzer_Apply(freq_hz);

    if (was_on) {
        (void)HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
        Buzzer_SetVolume(s_volume);
    }
}

uint32_t Buzzer_GetFreq(void)
{
    return s_freq;
}

void Buzzer_SetVolume(uint16_t permille)
{
    uint32_t ccr;

    if (permille > BUZZER_VOLUME_MAX) {
        permille = BUZZER_VOLUME_MAX;
    }
    s_volume = permille;

    /* 音量 0~1000 -> 占空比 0~50% */
    ccr = (uint32_t)((uint64_t)s_arr * permille / 2000u);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, ccr);
}

void Buzzer_On(void)
{
    Buzzer_SetVolume(s_volume);
    (void)HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    s_is_on = 1u;
}

void Buzzer_Off(void)
{
    (void)HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0u);
    s_is_on = 0u;
}

void Buzzer_Beep(uint32_t ms)
{
    Buzzer_On();
    HAL_Delay(ms);
    Buzzer_Off();
}

void Buzzer_Tone(uint32_t freq_hz, uint32_t ms)
{
    uint32_t old = s_freq;

    Buzzer_SetFreq(freq_hz);
    Buzzer_Beep(ms);
    Buzzer_SetFreq(old);
}
