/**
 ******************************************************************************
 * @file        cal_pwm.c
 * @brief       自校准方波输出驱动 — TIM14_CH1 / PA7
 *              1 kHz  50 % duty  ~3.3 Vpp 方波
 ******************************************************************************
 */
#include "./BSP/CAL/cal_pwm.h"

static TIM_HandleTypeDef s_cal_tim;

/**
 * @brief  初始化 TIM14 产生 1 kHz 50 % PWM (调用后并不立即输出)
 */
void cal_pwm_init(void)
{
    TIM_OC_InitTypeDef oc = {0};
    GPIO_InitTypeDef   gp = {0};

    /* ① PA7 复用为 TIM14_CH1 */
    CAL_GPIO_CLK_ENABLE();
    gp.Pin       = CAL_GPIO_PIN;
    gp.Mode      = GPIO_MODE_AF_PP;
    gp.Pull      = GPIO_NOPULL;
    gp.Speed     = GPIO_SPEED_FREQ_LOW;
    gp.Alternate = CAL_GPIO_AF;
    HAL_GPIO_Init(CAL_GPIO_PORT, &gp);

    /* ② TIM14 基本配置
     *    TIM14_CLK = 240 MHz  (APB1 = 120 MHz, D2PPRE1 ≠ 0 → ×2)
     *    psc = 3  → tick = 60 MHz
     *    arr = 59999 → 周期 = 1 ms = 1 kHz
     */
    CAL_TIM_CLK_ENABLE();
    s_cal_tim.Instance               = CAL_TIM;
    s_cal_tim.Init.Prescaler         = CAL_TIM_PSC;
    s_cal_tim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_cal_tim.Init.Period            = CAL_TIM_ARR;
    s_cal_tim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_cal_tim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&s_cal_tim);

    /* ③ 通道 1: PWM1 模式, 50 % 占空比 */
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = CAL_TIM_CCR;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&s_cal_tim, &oc, CAL_TIM_CH);
}

/**
 * @brief  启动 PA7 校准方波输出
 */
void cal_pwm_start(void)
{
    HAL_TIM_PWM_Start(&s_cal_tim, CAL_TIM_CH);
}

/**
 * @brief  停止校准方波, PA7 强制拉低 (避免对后续采样产生干扰)
 */
void cal_pwm_stop(void)
{
    HAL_TIM_PWM_Stop(&s_cal_tim, CAL_TIM_CH);
    __HAL_RCC_TIM14_FORCE_RESET();
    __HAL_RCC_TIM14_RELEASE_RESET();

    /* 将 PA7 改回普通输出并拉低 */
    GPIO_InitTypeDef gp = {0};
    gp.Pin   = CAL_GPIO_PIN;
    gp.Mode  = GPIO_MODE_OUTPUT_PP;
    gp.Pull  = GPIO_PULLDOWN;
    gp.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CAL_GPIO_PORT, &gp);
    HAL_GPIO_WritePin(CAL_GPIO_PORT, CAL_GPIO_PIN, GPIO_PIN_RESET);
}
