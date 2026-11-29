/**
 * @file    freq_core.h
 * @brief   频率计核心算法接口（纯 C，无硬件依赖，可在 PC 上单元测试）
 *
 * 验收表要求覆盖 10 kHz ~ 1 MHz，因此闸门时间定为 50 ms。
 */

#ifndef FREQ_CORE_H
#define FREQ_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 一次测量最多采集的样本数（连测取中位数） */
#define FREQ_MAX_SAMPLES        9

/** 有效测量要求的最少边沿数（低于此值视为信号太弱/太慢） */
#define FREQ_MIN_EDGE_COUNT     10

/** 判定异常点的容差（百分比）：偏离中位数超过该值即丢弃 */
#define FREQ_TOLERANCE_PCT      8

/** DWT 周期计数器的时钟频率（STM32F103 = 72 MHz） */
#define FREQ_CYCCLK_HZ          72000000UL

/**
 * 闸门时间（毫秒）
 *
 * 由验收表第 11 项（需测 1 MHz）倒推：
 *    最高频率 x 闸门时间 <= 65535（16 位计数器上限）
 *    1 MHz x 闸门 <= 65535  =>  闸门 <= 65.5 ms
 *    故取 50 ms：1 MHz 时 N = 50000，安全（余量 31%）
 *
 * 50 ms 下各验收测试点的量化误差：
 *    10 kHz -> N=  500  -> 0.200%   (第10项要求 5%) OK
 *   100 kHz -> N= 5000  -> 0.020%   (第7/9项要求 1%) OK
 *   300 kHz -> N=15000  -> 0.007%   OK
 *   500 kHz -> N=25000  -> 0.004%   OK
 *     1 MHz -> N=50000  -> 0.002%   (第11项要求 5%) OK
 *
 * （100 ms 只能测到 655 kHz，1 MHz 会溢出、读数完全错误）
 */
#define FREQ_GATE_MS            50

/** 晶振精度（ppm）：普通无源晶振 ±20~50 ppm，取保守值 */
#define FREQ_XTAL_PPM           30

/** 取 n 个数的中位数（src 不会被修改） */
uint32_t median_u32(const uint32_t *src, int n);

/**
 * 从 raw[] 中筛出有效样本写入 out[]。
 * @return 有效样本个数（0 表示本次测量无效）
 */
int filter_samples(const uint32_t *raw, int n, uint32_t *out);

/**
 * 频率计算：f = edges / gate_time
 * @param edges        闸门内计到的边沿数
 * @param gate_cycles  实际闸门时间（DWT 周期数）
 * @param cycclk_hz    DWT 时钟频率
 * @return 频率，单位毫赫兹（mHz）
 */
uint64_t freq_millihz(uint32_t edges, uint32_t gate_cycles, uint32_t cycclk_hz);

/**
 * 理论相对误差估计，单位 ppm。
 * 用于显示一个理论误差量级的估计值，不是与标准仪器比对后的实测误差。
 * 这里还包含固定的晶振 ppm 假设；不要当成精度保证。
 */
uint32_t estimate_error_ppm(uint32_t edges, uint32_t gate_cycles, uint32_t xtal_ppm);

/** 把 mHz 格式化成 "123456.789" 字符串 */
void format_hz(uint64_t millihz, char *dst, int dstlen);

#ifdef __cplusplus
}
#endif

#endif /* FREQ_CORE_H */