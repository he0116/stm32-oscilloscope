/**
 ******************************************************************************
 * @file        cal_dac.h
 * @brief       自校准方波输出驱动 — DAC1_OUT1 / PA4
 *
 *  输出规格：1 kHz, 50 % 占空比, 0 V ~ 1.5 V 方波（Vpp = 1.5 V）
 *
 *  为何选 1.5 Vpp：
 *    ADC 输入 = 信号 + 1.65 V（硬件偏置）
 *      低电平：0 + 1.65  = 1.65 V  ✓
 *      高电平：1.5 + 1.65 = 3.15 V  ✓  （DC 耦合与 AC 耦合均在 ADC 量程内）
 *
 *  PA4 在 MiniPro 开发板上为完全独立（Y）引脚，多功能接口 P3 已引出。
 *  示波器工程未使用摄像头（DCMI_HREF），所以 PA4 完全可用。
 *
 *  实物接线：P3 排针 DAC 脚 → 示波器信号输入端（短导线即可）
 *            耦合选择：DC 或 AC 均可
 *
 *  定时器：TIM7 触发 DMA2_Stream6 向 DAC1_CH1 循环写 2 个样点
 *    TIM7_CLK = APB1 × 2 = 120 MHz × 2 = 240 MHz
 *    psc = 1  → tick = 120 MHz
 *    arr = 59999  → ftrgo = 120 MHz / 60000 = 2000 Hz
 *    2 个样点 × 2000 Hz = 1000 Hz = 1 kHz
 ******************************************************************************
 */
#ifndef __CAL_DAC_H
#define __CAL_DAC_H

#include "./SYSTEM/sys/sys.h"

/*===========================================================================
 * 校准信号参数
 *===========================================================================*/
/* DAC 高电平对应电压 (mV) → DAC 码值 = mV / 3300 * 4095 */
#define CAL_DAC_HIGH_MV       1500U          /* 1.5 V */
#define CAL_DAC_HIGH_CODE     ((uint16_t)(CAL_DAC_HIGH_MV * 4095UL / 3300UL))  /* ≈1861 */

/* TIM7 参数: psc=1, arr=59999 → ftrgo = 240MHz/(2×60000) = 2000 Hz */
#define CAL_TIM7_PSC          1U
#define CAL_TIM7_ARR          59999U

/* 软件预期值 */
#define CAL_EXPECTED_VPP      1.5f           /* Vpp = 1.5 V */
#define CAL_EXPECTED_FREQ     1000.0f        /* 1 kHz      */

/*===========================================================================
 * 函数声明
 *===========================================================================*/
void cal_dac_init(void);   /* 初始化 DAC1/TIM7/DMA2, 不立即输出 */
void cal_dac_start(void);  /* 启动 1 kHz 方波输出（PA4） */
void cal_dac_stop(void);   /* 停止 DAC 输出，PA4 输出 0 V   */

#endif /* __CAL_DAC_H */
