/**
 ******************************************************************************
 * @file        cal_pwm.h
 * @brief       自校准方波输出驱动 — TIM14_CH1 / PA7
 *              1 kHz  50% duty  ~3.3 Vpp
 * @note        硬件要求: 使用时将 PA7 (CAL OUT) 通过短导线接到示波器信号输入端,
 *              并将输入耦合方式拨到 AC 档 (交流耦合).
 ******************************************************************************
 */
#ifndef __CAL_PWM_H
#define __CAL_PWM_H

#include "./SYSTEM/sys/sys.h"

/*===========================================================================
 * 引脚 / 定时器宏 (修改这里可换引脚)
 * PA7 → TIM14_CH1 → AF9
 *===========================================================================*/
#define CAL_TIM               TIM14
#define CAL_TIM_CH            TIM_CHANNEL_1
#define CAL_TIM_CLK_ENABLE()  do{ __HAL_RCC_TIM14_CLK_ENABLE(); }while(0)

#define CAL_GPIO_PORT         GPIOA
#define CAL_GPIO_PIN          GPIO_PIN_7
#define CAL_GPIO_AF           GPIO_AF9_TIM14
#define CAL_GPIO_CLK_ENABLE() do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)

/*===========================================================================
 * 校准信号参数
 * TIM14 时钟 = APB1×2 = 120 MHz × 2 = 240 MHz
 * psc=3  → tick = 240 MHz / 4 = 60 MHz
 * arr=59999 → 周期 = 60000 ticks / 60 MHz = 1 ms = 1 kHz
 * ccr=29999 → 50 % 占空比
 *===========================================================================*/
#define CAL_TIM_PSC           3U
#define CAL_TIM_ARR           59999U
#define CAL_TIM_CCR           29999U

/* 软件端预期值 (用于计算校准系数) */
#define CAL_EXPECTED_VPP      3.3f      /* GPIO 高电平 ≈ Vdd = 3.3 V */
#define CAL_EXPECTED_FREQ     1000.0f   /* 1 kHz */

/*===========================================================================
 * 函数声明
 *===========================================================================*/
void cal_pwm_init(void);   /* 初始化 TIM14 1kHz PWM (不启动输出) */
void cal_pwm_start(void);  /* 使能 PA7 PWM 输出 */
void cal_pwm_stop(void);   /* 关闭 PWM, PA7 拉低 */

#endif /* __CAL_PWM_H */
