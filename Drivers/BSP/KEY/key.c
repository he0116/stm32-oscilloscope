/**
 ******************************************************************************
 * @file        key.c
 * @brief       按键驱动（支持短按/长按检测）
 ******************************************************************************
 */

#include "./BSP/KEY/key.h"
#include "./SYSTEM/delay/delay.h"

void key_init(void)
{
    GPIO_InitTypeDef gpio_init_struct;

    KEY0_GPIO_CLK_ENABLE();
    KEY1_GPIO_CLK_ENABLE();
    WKUP_GPIO_CLK_ENABLE();

    gpio_init_struct.Pin   = KEY0_GPIO_PIN;
    gpio_init_struct.Mode  = GPIO_MODE_INPUT;
    gpio_init_struct.Pull  = GPIO_PULLUP;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(KEY0_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.Pin  = KEY1_GPIO_PIN;
    gpio_init_struct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KEY1_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.Pin  = WKUP_GPIO_PIN;
    gpio_init_struct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(WKUP_GPIO_PORT, &gpio_init_struct);
}

/* 长按阈值 500 ms */
#define KEY_LONG_MS  500U

/**
 * @brief  按键扫描（支持长/短按）
 * @note   短按：按键释放时（按住时长 < 500ms）触发
 *         长按：按住超过 500ms 时立即触发一次
 * @param  mode: 保留参数，兼容旧接口，当前不使用
 * @retval KEY0_PRES / KEY1_PRES / WKUP_PRES      短按
 *         KEY0_LONG_PRES / KEY1_LONG_PRES / WKUP_LONG_PRES  长按
 *         0  无事件
 */
uint8_t key_scan(uint8_t mode)
{
    static uint32_t key0_t = 0, key1_t = 0, wkup_t = 0;
    static uint8_t  key0_held = 0, key1_held = 0, wkup_held = 0;
    static uint8_t  key0_lf   = 0, key1_lf   = 0, wkup_lf   = 0;
    uint8_t  keyval = 0;
    uint32_t now    = HAL_GetTick();

    uint8_t k0 = (KEY0  == 0);  /* 低电平有效 */
    uint8_t k1 = (KEY1  == 0);
    uint8_t kw = (WK_UP == 1);  /* 高电平有效 */

    /* KEY0 */
    if (k0) {
        if (!key0_held) {
            key0_t = now; key0_held = 1; key0_lf = 0;
        } else if (!key0_lf && (now - key0_t) >= KEY_LONG_MS) {
            key0_lf = 1;
            keyval  = KEY0_LONG_PRES;
        }
    } else {
        if (key0_held && !key0_lf) keyval = KEY0_PRES;
        key0_held = 0;
    }

    /* KEY1 */
    if (!keyval) {
        if (k1) {
            if (!key1_held) {
                key1_t = now; key1_held = 1; key1_lf = 0;
            } else if (!key1_lf && (now - key1_t) >= KEY_LONG_MS) {
                key1_lf = 1;
                keyval  = KEY1_LONG_PRES;
            }
        } else {
            if (key1_held && !key1_lf) keyval = KEY1_PRES;
            key1_held = 0;
        }
    }

    /* WKUP */
    if (!keyval) {
        if (kw) {
            if (!wkup_held) {
                wkup_t = now; wkup_held = 1; wkup_lf = 0;
            } else if (!wkup_lf && (now - wkup_t) >= KEY_LONG_MS) {
                wkup_lf = 1;
                keyval  = WKUP_LONG_PRES;
            }
        } else {
            if (wkup_held && !wkup_lf) keyval = WKUP_PRES;
            wkup_held = 0;
        }
    }

    (void)mode;
    return keyval;
}
