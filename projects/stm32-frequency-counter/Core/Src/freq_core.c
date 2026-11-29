/**
 * @file    freq_core.c
 * @brief   频率计核心算法（纯 C，无硬件依赖）
 *
 * 与 firmware/main.c 里的算法逐行对应，去掉硬件相关代码后可在 PC 上单元测试。
 */

#include "freq_core.h"

/* ---------- 排序（插入排序：逻辑简单，适合本项目只有 5 次左右的小数组） ---------- */
static void sort_u32(uint32_t *a, int n)
{
    for (int i = 1; i < n; i++) {
        uint32_t key = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > key) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = key;
    }
}

/* 把输入复制到局部数组再排序，避免改变原始测量记录。
 * 如果 n 为偶数，取中间两项的整数平均值（小数部分舍弃）。 */
uint32_t median_u32(const uint32_t *src, int n)
{
    uint32_t buf[FREQ_MAX_SAMPLES];
    if (n <= 0) return 0;
    if (n > FREQ_MAX_SAMPLES) n = FREQ_MAX_SAMPLES;
    for (int i = 0; i < n; i++) buf[i] = src[i];
    sort_u32(buf, n);
    if (n & 1) return buf[n / 2];
    /* 偶数个：取中间两个的平均（先转 64 位避免溢出） */
    return (uint32_t)(((uint64_t)buf[n / 2 - 1] + buf[n / 2]) / 2);
}

/* ---------- 有效样本筛选 ----------
 * 判据：
 *   1) edge_count 至少 FREQ_MIN_EDGE_COUNT，否则是噪声或信号太弱
 *   2) 与中位数的偏差不超过 ±FREQ_TOLERANCE_PCT%，否则视为异常点
 */
/* 先求中位数作为参考，再筛掉过小计数和偏差较大的样本。
 * 例如 [5000, 4990, 5005, 4995, 90000] 会排除 90000。 */
int filter_samples(const uint32_t *raw, int n, uint32_t *out)
{
    uint32_t med;
    int m = 0;

    if (n <= 0) return 0;
    if (n > FREQ_MAX_SAMPLES) n = FREQ_MAX_SAMPLES;

    med = median_u32(raw, n);
    if (med < FREQ_MIN_EDGE_COUNT) return 0;

    for (int i = 0; i < n; i++) {
        uint64_t diff = (raw[i] > med) ? (uint64_t)(raw[i] - med)
                                       : (uint64_t)(med - raw[i]);
        if (raw[i] >= FREQ_MIN_EDGE_COUNT &&
            diff * 100ULL <= (uint64_t)med * FREQ_TOLERANCE_PCT) {
            out[m++] = raw[i];
        }
    }
    return m;
}

/* ---------- 频率计算 ----------
 *   f = 边沿数 N / 实际闸门时间 T
 *   T(s) = gate_cycles / cycclk_hz
 *   f(mHz) = N * 1000 * cycclk_hz / gate_cycles
 */
uint64_t freq_millihz(uint32_t edges, uint32_t gate_cycles, uint32_t cycclk_hz)
{
    uint64_t num;
    if (gate_cycles == 0 || cycclk_hz == 0) return 0;
    /* 使用 64 位乘法防止 edges * 1000 * 72000000 的中间结果溢出。 */
    num = (uint64_t)edges * 1000ULL * (uint64_t)cycclk_hz;
    return (num + gate_cycles / 2) / gate_cycles;   /* 四舍五入 */
}

/* ---------- 理论误差估计 ----------
 *   粗略误差预算 ≈ 1/N + 1/gate_cycles + 估计的时钟误差
 *   返回 ppm（百万分之一）。它不是对真实误差的直接测量，也不是精度保证。
 *   要验证绝对精度，仍需与独立、准确的信号源比较。
 */
uint32_t estimate_error_ppm(uint32_t edges, uint32_t gate_cycles, uint32_t xtal_ppm)
{
    uint64_t e = 0;
    if (edges > 0)       e += 1000000ULL / edges;
    if (gate_cycles > 0) e += 1000000ULL / gate_cycles;
    e += xtal_ppm;
    return (uint32_t)e;
}

/* ---------- 数值格式化：mHz -> "123456.789" ---------- */
void format_hz(uint64_t millihz, char *dst, int dstlen)
{
    uint32_t whole = (uint32_t)(millihz / 1000ULL);
    uint32_t frac  = (uint32_t)(millihz % 1000ULL);
    char tmp[24];
    int i = 0, j = 0, p = 0;

    if (whole == 0) {
        tmp[i++] = '0';
    } else {
        while (whole > 0 && i < (int)sizeof(tmp) - 1) {
            tmp[i++] = (char)('0' + (whole % 10));
            whole /= 10;
        }
    }
    for (j = 0; j < i / 2; j++) {
        char t = tmp[j];
        tmp[j] = tmp[i - 1 - j];
        tmp[i - 1 - j] = t;
    }
    for (j = 0; j < i && p < dstlen - 1; j++) dst[p++] = tmp[j];
    if (p < dstlen - 1) dst[p++] = '.';
    if (p < dstlen - 1) dst[p++] = (char)('0' + (frac / 100) % 10);
    if (p < dstlen - 1) dst[p++] = (char)('0' + (frac / 10) % 10);
    if (p < dstlen - 1) dst[p++] = (char)('0' + frac % 10);
    dst[p] = '\0';
}