/**
 ******************************************************************************
 * @file        main.c
 * @brief       示波器主程序 - 长短按+前端硬件控制+FFT谐波分析
 ******************************************************************************
 */

#include "stdlib.h"
#include "math.h"
#include "string.h"
#include "stdio.h"
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "./BSP/KEY/key.h"
#include "./BSP/MPU/mpu.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/TIMER/btim.h"
#include "./CMSIS/DSP/Include/arm_math.h"
#include "./BSP/ADC/adc.h"
#include "./BSP/CAL/cal_dac.h"

extern void set_adc_sample_rate(uint32_t sample_rate);

/*---------------------------------------------------------------------------
 * 前端硬件控制引脚 (GPIOC，均为推挽输出)
 *   PC0 : 交直流耦合  低=AC+DC(默认)  高=仅AC
 *   PC1 : 衰减控制    低=1x(默认)     高=1/5衰减
 *   PC2 : PGA 选择A
 *   PC3 : PGA 选择B
 *         B A = 00->1x  01->2x  10->5x  11->10x
 *---------------------------------------------------------------------------*/
#define COUP_GPIO_PORT      GPIOC
#define COUP_GPIO_PIN       GPIO_PIN_0
#define ATT_GPIO_PORT       GPIOC
#define ATT_GPIO_PIN        GPIO_PIN_1
#define PGA_A_GPIO_PORT     GPIOC
#define PGA_A_GPIO_PIN      GPIO_PIN_2
#define PGA_B_GPIO_PORT     GPIOC
#define PGA_B_GPIO_PIN      GPIO_PIN_3
#define FRONTEND_CLK_ENABLE()  __HAL_RCC_GPIOC_CLK_ENABLE()

/*---------------------------------------------------------------------------
 * LCD 布局
 *---------------------------------------------------------------------------*/
#define LCD_W         800
#define LCD_H         480
#define WAVE_CY       (LCD_H / 2)
#define HDIV          10
#define VDIV          8
#define PIX_HDIV      (LCD_W / HDIV)
#define PIX_VDIV      (LCD_H / VDIV)
#define DISP_SAMPLES  (HDIV * 20)       /* 水平 20点/div */
#define PX_PER_SAMPLE (PIX_HDIV / 20)

/* 信息框（右侧竖向，高度加大以容纳FFT信息） */
#define IBOX_W 295
#define IBOX_H 330
#define IBOX_X (LCD_W - IBOX_W - 3)
#define IBOX_Y (LCD_H - IBOX_H - 3)

/*---------------------------------------------------------------------------
 * 颜色
 *---------------------------------------------------------------------------*/
#define C_BG       0x0000u
#define C_IBOX_BG  0x0010u
#define C_GRID     0x2945u
#define C_WAVE     0x07E0u
#define C_CENTER   0x528Au
#define CT_WHITE   0xFFFFu
#define CT_YELLOW  0xFFE0u
#define CT_CYAN    0x07FFu
#define CT_GREEN   0x07E0u
#define CT_RED     0xF800u
#define CT_LTGRAY  0xC618u
#define CT_ORANGE  0xFD20u
#define CT_MAGENTA 0xF81Fu

#define TXT_BG(x,y,w,h,sz,s,c)  do{ g_back_color=C_BG;      lcd_show_string(x,y,w,h,sz,s,c); }while(0)
#define TXT_BOX(x,y,w,h,sz,s,c) do{ g_back_color=C_IBOX_BG; lcd_show_string(x,y,w,h,sz,s,c); }while(0)

#define ADC_VREF_F   3.3f
#define ADC_MAXVAL_F 65535.0f

/*---------------------------------------------------------------------------
 * 类型定义
 *---------------------------------------------------------------------------*/
typedef enum { TB_0_2S=0, TB_0_2MS=1, TB_20US=2 } timebase_t;
typedef enum { VD_1V=0, VD_0_1V=1, VD_0_01V=2   } vdiv_t;
typedef enum { SYS_RUN=0, SYS_STOP=1 }             run_state_t;
typedef enum { PGA_1X=0, PGA_2X=1, PGA_5X=2, PGA_10X=3 } pga_gain_t;
typedef enum { COUP_ACDC=0, COUP_AC=1 }             coupling_t;
typedef enum { ATT_NONE=0, ATT_DIV5=1 }             atten_t;

/*---------------------------------------------------------------------------
 * 常量表
 *---------------------------------------------------------------------------*/
static const uint32_t SRATE[3]     = { 100, 100000, 1000000 };
static const uint32_t CAP_NSAMP[3] = { 400, 4096, 4096 };
static const int      DECIMATE[3]  = { 1, 1, 1 };

static const char  *TBSTR[3]     = { "0.2s", "0.2ms", "20us" };
static const char  *VDSTR[3]     = { "1V", "0.1V", "0.01V" };
static const float  V_PER_DIV[3] = { 1.0f, 0.1f, 0.01f };
static const float  PGA_DIVS[4]  = { 1.0f, 2.0f, 5.0f, 10.0f };
static const char  *PGA_STR[4]   = { "1x", "2x", "5x", "10x" };

/* VD模式 → 自动增益配置表（静态计算）
   推导过程：ADC满幅摆幅 ±1.65V，屏幕半高 = V_per_div × 4
   理想系统增益 = 1.65 / (V_per_div × 4)
   -------------------------------------------------------
   VD_1V   ±4V期望: 理想增益0.41 → ATT=1/5,PGA=2x → 实际0.40  利用率97%
   VD_0_1V ±0.4V:  理想增益4.13 → ATT=1x, PGA=2x → 实际2.00  利用率48%
                    (PGA=5x系统增益5.0,最大安全输入±0.33V < ±0.4V,会削波)
   VD_0_01V ±0.04V:理想增益41.3 → ATT=1x, PGA=10x→ 实际10.0  利用率24%
                    (硬件最大增益仅10x,无法达到理想值)
   ------------------------------------------------------- */
static const atten_t    VD_ATT_TBL[3] = { ATT_DIV5, ATT_NONE, ATT_NONE  };
static const pga_gain_t VD_PGA_TBL[3] = { PGA_2X,   PGA_2X,  PGA_10X   };

/*---------------------------------------------------------------------------
 * 全局状态
 *---------------------------------------------------------------------------*/
uint8_t g_timeout    = 0;
uint8_t g_ui_changed = 0;

static run_state_t g_run_state = SYS_RUN;
static timebase_t  g_tb        = TB_0_2MS;
static vdiv_t      g_vd        = VD_1V;
static pga_gain_t  g_pga       = PGA_1X;
static coupling_t  g_coupling  = COUP_ACDC;
static atten_t     g_atten     = ATT_NONE;
static uint32_t    g_cur_nsamp = 4096;

static float g_trig_lv = 0.0f;
static float g_freq_hz = 0.0f;
static float g_vpp     = 0.0f;

static float   g_disp_volt[DISP_SAMPLES];
static int     g_prev_y[DISP_SAMPLES];
static int     g_cur_y[DISP_SAMPLES];
static uint8_t g_first_frame = 1;

/*---------------------------------------------------------------------------
 * FFT
 *---------------------------------------------------------------------------*/
#define FFT_SIZE 512

static arm_rfft_fast_instance_f32 g_fft_inst;
static float32_t g_fft_in[FFT_SIZE];
static float32_t g_fft_out[FFT_SIZE];
static float     g_harm_freq[5];   /* 各次谐波频率 (Hz) */
static float     g_harm_amp[5];    /* 各次谐波幅度 (V峰值) */

/* 自校准 */
static uint8_t g_cal_mode      = 0;
static float   g_cal_meas_freq = 0.0f;
static float   g_cal_meas_vpp  = 0.0f;

/*===========================================================================
 * 辅助函数
 *===========================================================================*/
static inline float raw_to_volt(uint16_t raw)
{
    return (float)raw * ADC_VREF_F / ADC_MAXVAL_F;
}

/*---------------------------------------------------------------------------
 * 前端 GPIO 初始化（全部 GPIOC，默认输出低电平）
 *---------------------------------------------------------------------------*/
static void frontend_init(void)
{
    GPIO_InitTypeDef gpio;
    FRONTEND_CLK_ENABLE();

    gpio.Pin   = COUP_GPIO_PIN | ATT_GPIO_PIN | PGA_A_GPIO_PIN | PGA_B_GPIO_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(COUP_GPIO_PORT, &gpio);

    HAL_GPIO_WritePin(COUP_GPIO_PORT,  COUP_GPIO_PIN,  GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ATT_GPIO_PORT,   ATT_GPIO_PIN,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PGA_A_GPIO_PORT, PGA_A_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PGA_B_GPIO_PORT, PGA_B_GPIO_PIN, GPIO_PIN_RESET);
}

/* 根据当前 VD 自动选择最优衰减和放大倍数，写入 GPIO */
static void auto_set_frontend_gain(void)
{
    g_atten = VD_ATT_TBL[g_vd];
    g_pga   = VD_PGA_TBL[g_vd];
}

/* 将当前耦合/衰减/放大状态写入 GPIO */
static void frontend_apply(void)
{
    /* 交直流耦合：COUP_AC→高电平（仅交流） */
    HAL_GPIO_WritePin(COUP_GPIO_PORT, COUP_GPIO_PIN,
                      (g_coupling == COUP_AC) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 衰减：ATT_DIV5→高电平（衰减到1/5） */
    HAL_GPIO_WritePin(ATT_GPIO_PORT, ATT_GPIO_PIN,
                      (g_atten == ATT_DIV5) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 程控放大（ADG409 2位格雷码）：
         PGA_1X (0): A=0 B=0
         PGA_2X (1): A=1 B=0
         PGA_5X (2): A=0 B=1
         PGA_10X(3): A=1 B=1 */
    HAL_GPIO_WritePin(PGA_A_GPIO_PORT, PGA_A_GPIO_PIN,
                      (g_pga & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PGA_B_GPIO_PORT, PGA_B_GPIO_PIN,
                      (g_pga & 2u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/*---------------------------------------------------------------------------
 * 波形处理：原始 ADC 值 → 去偏置电压（已还原真实幅度）
 *---------------------------------------------------------------------------*/
static void process_waveform_data(uint16_t *raw_buf, float *volt_buf, int len)
{
    uint16_t max_val = 0, min_val = 65535;
    for (int i = 0; i < len; i++) {
        if (raw_buf[i] > max_val) max_val = raw_buf[i];
        if (raw_buf[i] < min_val) min_val = raw_buf[i];
    }
    float dc_offset = raw_to_volt((uint16_t)((max_val + min_val) / 2));

    /* 总缩放因子 = 衰减还原倍数 / 放大倍数 */
    float atten_mult  = (g_atten == ATT_DIV5) ? 5.0f : 1.0f;
    float total_scale = atten_mult / PGA_DIVS[g_pga];

    g_vpp = (raw_to_volt(max_val) - raw_to_volt(min_val)) * total_scale;

    for (int i = 0; i < len; i++) {
        volt_buf[i] = (raw_to_volt(raw_buf[i]) - dc_offset) * total_scale;
    }
}

static inline int map_volt_to_y(float v, float v_per_div)
{
    int y = WAVE_CY - (int)(v / v_per_div * PIX_VDIV);
    if (y < 0)      y = 0;
    if (y >= LCD_H) y = LCD_H - 1;
    return y;
}

/* 上升沿触发 */
static int find_trigger(float *buf, int nsamp, float trig_v)
{
    int margin = DISP_SAMPLES * DECIMATE[g_tb];
    int end    = nsamp - margin - 1;
    if (end <= 1) return 0;
    for (int i = 1; i < end; i++) {
        if (buf[i-1] < (trig_v - 0.05f) && buf[i] >= trig_v) return i;
    }
    return 0;
}

/* 零交叉法测频 */
static float measure_freq_zerocross(float *buf, int nsamp, int offset, uint32_t sr)
{
    int first = -1, last = -1, count = 0, state = 0;
    for (int i = offset; i < nsamp; i++) {
        if (state == 0 && buf[i] > 0.05f) {
            if (first < 0) first = i;
            last = i;
            count++;
            state = 1;
        } else if (state == 1 && buf[i] < -0.05f) {
            state = 0;
        }
    }
    if (count < 2) return 0.0f;
    float period_samp = (float)(last - first) / (float)(count - 1);
    return (float)sr / period_samp;
}

/*---------------------------------------------------------------------------
 * FFT 频谱分析：找基波及五次谐波
 *   - 汉宁窗减少频谱泄漏
 *   - 幅度校正：汉宁窗相干增益 0.5，校正因子 ×2
 *---------------------------------------------------------------------------*/
static void compute_fft(float *volt_buf, int nsamp, uint32_t sample_rate)
{
    int fft_n = (nsamp >= FFT_SIZE) ? FFT_SIZE : nsamp;
    float win_norm = (float)(FFT_SIZE - 1);

    for (int i = 0; i < FFT_SIZE; i++) {
        if (i < fft_n) {
            float win   = 0.5f * (1.0f - cosf(2.0f * 3.14159265f * i / win_norm));
            g_fft_in[i] = volt_buf[i] * win;
        } else {
            g_fft_in[i] = 0.0f;
        }
    }

    arm_rfft_fast_f32(&g_fft_inst, g_fft_in, g_fft_out, 0);

    float freq_res = (float)sample_rate / (float)FFT_SIZE;
    float scale    = 4.0f / (float)FFT_SIZE;

    float mag[FFT_SIZE / 2];
    mag[0] = 0.0f;
    for (int k = 1; k < FFT_SIZE / 2; k++) {
        float re = g_fft_out[2 * k];
        float im = g_fft_out[2 * k + 1];
        mag[k]   = sqrtf(re * re + im * im) * scale;
    }

    uint32_t fund_k   = 1;
    float    fund_mag = mag[1];
    for (int k = 2; k < FFT_SIZE / 2; k++) {
        if (mag[k] > fund_mag) { fund_mag = mag[k]; fund_k = (uint32_t)k; }
    }
    (void)fund_mag;

    for (int h = 0; h < 5; h++) {
        uint32_t idx   = fund_k * (uint32_t)(h + 1);
        g_harm_freq[h] = (float)idx * freq_res;
        g_harm_amp[h]  = (idx < (uint32_t)(FFT_SIZE / 2)) ? mag[idx] : 0.0f;
    }
}

/* 前向声明（校准函数需要提前调用这些显示函数） */
static void draw_grid(void);
static void draw_osd_info(void);
static void init_screen(void);

/*===========================================================================
 * 自校准显示与控制
 *===========================================================================*/

/* 校准结果叠加框（替换正常 OSD） */
static void draw_cal_overlay(void)
{
    char buf[64];
    lcd_fill(IBOX_X, IBOX_Y, IBOX_X + IBOX_W, IBOX_Y + IBOX_H, C_IBOX_BG);
    int x = IBOX_X + 4, y = IBOX_Y + 4, dy = 22;

    TXT_BOX(x, y, IBOX_W, 16, 16, "-CALIBRATION-",   CT_ORANGE);  y += dy;
    TXT_BOX(x, y, IBOX_W, 16, 16, "PA4 -> PA5",      CT_YELLOW);  y += dy + 4;

    TXT_BOX(x, y, IBOX_W, 16, 16, "Expected:",       CT_LTGRAY);  y += dy;
    snprintf(buf, sizeof(buf), " Freq: 1000 Hz");
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_LTGRAY);   y += dy;
    snprintf(buf, sizeof(buf), " Amp : 1.50 Vpp");
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_LTGRAY);   y += dy + 4;

    TXT_BOX(x, y, IBOX_W, 16, 16, "Measured:",       CT_WHITE);   y += dy;

    uint16_t fc = (fabsf(g_cal_meas_freq - CAL_EXPECTED_FREQ) < 50.0f) ? CT_GREEN : CT_RED;
    snprintf(buf, sizeof(buf), " Freq:%.1f Hz", g_cal_meas_freq);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, fc);           y += dy;

    uint16_t vc = (fabsf(g_cal_meas_vpp - CAL_EXPECTED_VPP) < 0.15f) ? CT_GREEN : CT_RED;
    snprintf(buf, sizeof(buf), " Amp :%.3f Vpp", g_cal_meas_vpp);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, vc);           y += dy + 8;

    uint8_t pass = (fc == CT_GREEN) && (vc == CT_GREEN);
    TXT_BOX(x, y, IBOX_W, 24, 24, pass ? "  PASS  " : "  FAIL  ",
            pass ? CT_GREEN : CT_RED);
}

/* 进入校准模式：固定 TB/VD/增益，启动 DAC 输出 */
static void enter_cal_mode(void)
{
    g_cal_mode    = 1;
    g_run_state   = SYS_RUN;
    g_tb          = TB_0_2MS;          /* 100kHz 采样，1kHz 信号每周期 100点 */
    g_cur_nsamp   = CAP_NSAMP[g_tb];
    g_vd          = VD_1V;
    g_coupling    = COUP_ACDC;
    g_cal_meas_freq = 0.0f;
    g_cal_meas_vpp  = 0.0f;

    /* 校准时 PA4 直连 PA5，不经过衰减/放大电路
       total_scale = 1x/1x = 1.0，ADC 直接测量真实电压 */
    g_atten = ATT_NONE;
    g_pga   = PGA_1X;
    frontend_apply();
    set_adc_sample_rate(SRATE[g_tb]);

    cal_dac_start();                   /* PA4 输出 1kHz / 1.5Vpp 方波 */

    lcd_clear(C_BG);
    draw_grid();
    lcd_fill(0, 0, LCD_W, 18, C_IBOX_BG);
    TXT_BOX(4, 1, LCD_W, 16, 16,
            "[CAL] WKUP-Long:Exit  Short PA4->PA5", CT_ORANGE);
    g_first_frame = 1;
}

/* 退出校准模式，恢复正常显示 */
static void exit_cal_mode(void)
{
    cal_dac_stop();
    g_cal_mode = 0;
    auto_set_frontend_gain();   /* 根据当前VD恢复正确的衰减和放大设置 */
    frontend_apply();
    init_screen();
    draw_osd_info();
}

/*===========================================================================
 * 显示函数
 *===========================================================================*/
static void draw_grid(void)
{
    for (int i = 0; i <= VDIV; i++) {
        int y = i * PIX_VDIV; if (y >= LCD_H) y = LCD_H - 1;
        for (int x = 0; x < LCD_W; x += 4) lcd_draw_point(x, y, C_GRID);
    }
    for (int j = 0; j <= HDIV; j++) {
        int x = j * PIX_HDIV; if (x >= LCD_W) x = LCD_W - 1;
        for (int y = 0; y < LCD_H; y += 4) lcd_draw_point(x, y, C_GRID);
    }
    lcd_draw_line(0, WAVE_CY, LCD_W - 1, WAVE_CY, C_CENTER);
    lcd_draw_line(LCD_W / 2, 0, LCD_W / 2, LCD_H - 1, C_CENTER);
}

static void draw_title_overlay(void)
{
    char buf[128];
    lcd_fill(0, 0, LCD_W, 18, C_IBOX_BG);
    const char *ss       = (g_run_state == SYS_RUN) ? "RUN" : "STOP";
    uint16_t    sc       = (g_run_state == SYS_RUN) ? CT_GREEN : CT_RED;
    const char *coup_str = (g_coupling == COUP_AC)  ? "AC" : "AC+DC";
    snprintf(buf, sizeof(buf),
             "[%s] K0:%s/div  K0L:COUP=%s  K1:%s/div  WKP:RUN/STOP",
             ss, TBSTR[g_tb], coup_str, VDSTR[g_vd]);
    TXT_BOX(4, 1, LCD_W, 16, 16, buf, sc);
}

static void draw_osd_info(void)
{
    char buf[64];
    lcd_fill(IBOX_X, IBOX_Y, IBOX_X + IBOX_W, IBOX_Y + IBOX_H, C_IBOX_BG);
    int x = IBOX_X + 4, y = IBOX_Y + 4, dy = 20;

    /* 基本测量值 */
    snprintf(buf, sizeof(buf), "Freq : %.2f Hz",    g_freq_hz);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_CYAN);    y += dy;

    snprintf(buf, sizeof(buf), "Amp  : %.3f Vpp",   g_vpp);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_YELLOW);  y += dy;

    snprintf(buf, sizeof(buf), "TB   : %s/div",     TBSTR[g_tb]);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_WHITE);   y += dy;

    snprintf(buf, sizeof(buf), "VD   : %s/div",     VDSTR[g_vd]);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_WHITE);   y += dy;

    snprintf(buf, sizeof(buf), "SRate: %lu Sps",    (unsigned long)SRATE[g_tb]);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_LTGRAY);  y += dy;

    /* 前端状态（Att/Gain 由代码自动设置，K0长按切换耦合） */
    const char *coup_str = (g_coupling == COUP_AC) ? "AC only" : "AC+DC";
    snprintf(buf, sizeof(buf), "Coup : %s",  coup_str);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_WHITE);   y += dy;

    const char *att_str = (g_atten == ATT_DIV5) ? "1/5" : "1x";
    snprintf(buf, sizeof(buf), "Att  : %s [Auto]", att_str);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_LTGRAY);  y += dy;

    snprintf(buf, sizeof(buf), "Gain : %s [Auto]", PGA_STR[g_pga]);
    TXT_BOX(x, y, IBOX_W, 16, 16, buf, CT_LTGRAY);  y += dy;

    /* FFT 谐波分析
       仅当时域测量的 Vpp 超过 1个V/div 时才显示谐波：
       - 噪声Vpp << 1格（噪声被前端增益折算后远低于量程）
       - 真实信号Vpp按设计可占满量程，必然 ≥ 1格
       这样用独立于FFT的时域指标做门控，从根本上避免空信号误报  */
    TXT_BOX(x, y, IBOX_W, 16, 16, "-FFT Harmonic-",  CT_ORANGE); y += dy;

    uint8_t sig_valid = (g_vpp >= V_PER_DIV[g_vd]);
    for (int h = 0; h < 5; h++) {
        if (sig_valid && g_harm_freq[h] > 0.5f) {
            snprintf(buf, sizeof(buf), "H%d:%.1fHz %.3fV", h + 1,
                     g_harm_freq[h], g_harm_amp[h]);
        } else {
            snprintf(buf, sizeof(buf), "H%d: ---", h + 1);
        }
        uint16_t hc = (h == 0) ? CT_YELLOW : CT_LTGRAY;
        TXT_BOX(x, y, IBOX_W, 16, 16, buf, hc);     y += dy;
    }
}

static void erase_waveform(void)
{
    if (g_first_frame) return;
    for (int i = 0; i < DISP_SAMPLES - 1; i++) {
        int x0 = i * PX_PER_SAMPLE, x1 = x0 + PX_PER_SAMPLE;
        int y0 = g_prev_y[i], y1 = g_prev_y[i + 1];
        if (y0 > y1) { int t = y0; y0 = y1; y1 = t; }
        for (int x = x0; x <= x1; x++)
            for (int y = y0; y <= y1; y++)
                lcd_draw_point(x, y, C_BG);
    }
}

static void draw_waveform(float *vbuf, float v_per_div)
{
    for (int i = 0; i < DISP_SAMPLES; i++)
        g_cur_y[i] = map_volt_to_y(vbuf[i], v_per_div);
    for (int i = 0; i < DISP_SAMPLES - 1; i++)
        lcd_draw_line(i * PX_PER_SAMPLE, g_cur_y[i],
                      (i + 1) * PX_PER_SAMPLE, g_cur_y[i + 1], C_WAVE);
    memcpy(g_prev_y, g_cur_y, sizeof(int) * DISP_SAMPLES);
    g_first_frame = 0;
}

static void init_screen(void)
{
    lcd_clear(C_BG);
    draw_grid();
    draw_title_overlay();
    g_first_frame = 1;
}

/*===========================================================================
 * 按键处理
 *===========================================================================*/
static uint8_t handle_key(void)
{
    uint8_t key = key_scan(0);
    if (!key) return 0;

    switch (key) {
    case KEY0_PRES:
        /* 短按：切换时基 */
        g_tb        = (timebase_t)((g_tb + 1) % 3);
        g_cur_nsamp = CAP_NSAMP[g_tb];
        set_adc_sample_rate(SRATE[g_tb]);
        init_screen();
        g_ui_changed = 1;
        break;

    case KEY0_LONG_PRES:
        /* 长按：切换交直流耦合 (AC+DC <-> 仅AC) */
        g_coupling = (g_coupling == COUP_ACDC) ? COUP_AC : COUP_ACDC;
        frontend_apply();
        draw_title_overlay();
        draw_osd_info();
        g_ui_changed = 1;
        break;

    case KEY1_PRES:
        /* 短按：切换垂直分度，同时自动匹配最优衰减和放大 */
        g_vd = (vdiv_t)((g_vd + 1) % 3);
        auto_set_frontend_gain();   /* 根据新VD计算并写入Att/PGA */
        frontend_apply();
        init_screen();
        g_ui_changed = 1;
        break;

    case WKUP_PRES:
        /* 短按：暂停/继续 */
        g_run_state = (g_run_state == SYS_RUN) ? SYS_STOP : SYS_RUN;
        draw_title_overlay();
        g_ui_changed = 1;
        break;

    case WKUP_LONG_PRES:
        /* 长按：进入/退出自校准模式 */
        if (g_cal_mode) exit_cal_mode();
        else            enter_cal_mode();
        g_ui_changed = 1;
        break;

    default:
        break;
    }
    return 1;
}

/*===========================================================================
 * 主函数
 *===========================================================================*/
int main(void)
{
    sys_cache_enable();
    HAL_Init();
    sys_stm32_clock_init(240, 2, 2, 4);
    delay_init(480);
    usart_init(115200);
    mpu_memory_protection();

    led_init();
    lcd_init();
    lcd_display_dir(1);
    key_init();

    /* 前端硬件初始化 */
    frontend_init();

    /* FFT 实例初始化 */
    arm_rfft_fast_init_f32(&g_fft_inst, FFT_SIZE);

    /* 根据初始VD自动设置衰减和放大 */
    auto_set_frontend_gain();
    frontend_apply();

    g_cur_nsamp = CAP_NSAMP[g_tb];
    adc_dma_tim3_init(SRATE[g_tb]);

    init_screen();
    draw_osd_info();
    LED0(0);
    adc_dma_start_n(g_cur_nsamp);

    static float s_volt_buf[ADC_DMA_BUF_SIZE];

    while (1) {
        g_ui_changed = 0;
        handle_key();

        if (g_run_state == SYS_STOP) { delay_ms(20); continue; }

        uint32_t t0              = HAL_GetTick();
        uint32_t dynamic_timeout = (g_cur_nsamp * 1000UL) / SRATE[g_tb] + 1500;

        while (!g_adc_dma_sta) {
            handle_key();
            if (g_ui_changed) {
                HAL_ADC_Stop_DMA(&g_adc_dma_handle);
                break;
            }
            if ((HAL_GetTick() - t0) > dynamic_timeout) {
                HAL_ADC_Stop_DMA(&g_adc_dma_handle);
                adc_dma_start_n(g_cur_nsamp);
                t0 = HAL_GetTick();
            }
        }

        if (g_ui_changed) {
            if (g_run_state == SYS_RUN) adc_dma_start_n(g_cur_nsamp);
            continue;
        }

        g_adc_dma_sta = 0;
        SCB_InvalidateDCache_by_Addr((uint32_t *)g_adc_buf, sizeof(g_adc_buf));

        process_waveform_data(g_adc_buf, s_volt_buf, g_cur_nsamp);

        g_trig_lv = 0.0f;
        int trig      = find_trigger(s_volt_buf, g_cur_nsamp, g_trig_lv);
        int start_idx = (trig > 0) ? trig : 0;

        if (start_idx + DISP_SAMPLES * DECIMATE[g_tb] > (int)g_cur_nsamp)
            start_idx = (int)g_cur_nsamp - DISP_SAMPLES * DECIMATE[g_tb];
        if (start_idx < 0) start_idx = 0;

        for (int i = 0; i < DISP_SAMPLES; i++)
            g_disp_volt[i] = s_volt_buf[start_idx + i * DECIMATE[g_tb]];

        if (g_run_state == SYS_RUN) adc_dma_start_n(g_cur_nsamp);

        g_freq_hz = measure_freq_zerocross(s_volt_buf, g_cur_nsamp, 0, SRATE[g_tb]);

        /* FFT 谐波分析 */
        compute_fft(s_volt_buf, g_cur_nsamp, SRATE[g_tb]);

        float v_div = V_PER_DIV[g_vd];
        erase_waveform();
        draw_grid();
        draw_waveform(g_disp_volt, v_div);

        if (g_cal_mode) {
            /* 校准模式：更新测量值并显示校准结果 */
            g_cal_meas_freq = g_freq_hz;
            g_cal_meas_vpp  = g_vpp;
            draw_cal_overlay();
            lcd_fill(0, 0, LCD_W, 18, C_IBOX_BG);
            TXT_BOX(4, 1, LCD_W, 16, 16,
                    "[CAL] WKUP-Long:Exit  Short PA4->PA5", CT_ORANGE);
        } else {
            draw_osd_info();
            draw_title_overlay();
        }
    }
}
