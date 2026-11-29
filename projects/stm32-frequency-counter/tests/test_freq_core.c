/** @file test_freq_core.c
 *  @brief 在电脑上用 gcc 测试不依赖 STM32 的算法。
 *  只验证排序、筛选、频率换算和字符串格式化；不能证明硬件测量精度。 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freq_core.h"

static int pass = 0, fail = 0;

static void ck(int cond, const char *msg)
{
    if (cond) { pass++; }
    else { fail++; printf("  [FAIL] %s\n", msg); }
}

int main(void)
{
    char buf[40];

    printf("==== freq_core 单元测试（闸门 %d ms）====\n", FREQ_GATE_MS);

    /* ---- 1. median ---- */
    {
        uint32_t a[] = {5, 1, 9, 3, 7};
        ck(median_u32(a, 5) == 5, "median 奇数个");
        uint32_t b[] = {4, 1, 3, 2};
        ck(median_u32(b, 4) == 2, "median 偶数个");  /* (2+3)/2 = 2 */
        uint32_t c[] = {42};
        ck(median_u32(c, 1) == 42, "median 单元素");
    }

    /* ---- 2. filter ---- */
    {
        uint32_t raw[] = {5000, 4990, 5005, 4995, 90000};  /* 最后一个是异常点 */
        uint32_t out[5];
        int n = filter_samples(raw, 5, out);
        ck(n == 4, "filter 剔除 1 个异常点");
    }
    {
        uint32_t raw[] = {0, 0, 0, 0, 0};
        uint32_t out[5];
        ck(filter_samples(raw, 5, out) == 0, "filter 全零 -> 0 有效");
    }

    /* ---- 3. 频率计算：50 ms 闸门 ---- */
    {
        /* 50 ms @ 72 MHz = 3 600 000 个周期 */
        uint32_t cyc = 3600000UL;
        uint64_t f;

        f = freq_millihz(500,   cyc, FREQ_CYCCLK_HZ); ck(f > 9998ULL*1000 && f < 10002ULL*1000, "10 kHz: 500 边沿");
        printf("  10 kHz  N=500   -> %.3f Hz\n", (double)f/1000.0);
        f = freq_millihz(5000,  cyc, FREQ_CYCCLK_HZ);
        printf(" 100 kHz  N=5000  -> %.3f Hz\n", (double)f/1000.0);
        ck(f > 99900ULL*1000 && f < 100100ULL*1000, "100 kHz 正确");
        f = freq_millihz(15000, cyc, FREQ_CYCCLK_HZ);
        printf(" 300 kHz  N=15000 -> %.3f Hz\n", (double)f/1000.0);
        ck(f > 299800ULL*1000 && f < 300200ULL*1000, "300 kHz 正确");
        f = freq_millihz(25000, cyc, FREQ_CYCCLK_HZ);
        printf(" 500 kHz  N=25000 -> %.3f Hz\n", (double)f/1000.0);
        ck(f > 499800ULL*1000 && f < 500200ULL*1000, "500 kHz 正确");
        f = freq_millihz(50000, cyc, FREQ_CYCCLK_HZ);
        printf("   1 MHz  N=50000 -> %.3f Hz\n", (double)f/1000.0);
        ck(f > 999800ULL*1000 && f < 1000200ULL*1000, "1 MHz 正确");
    }

    /* ---- 4. 溢出边界 ---- */
    {
        uint32_t n_1m = (uint32_t)(1000000UL * FREQ_GATE_MS / 1000UL);
        ck(n_1m == 50000, "1 MHz @ 50 ms -> N=50000");
        ck(n_1m < 65535, "1 MHz 不溢出");
    }

    /* ---- 5. 误差估计 ---- */
    {
        uint32_t ppm = estimate_error_ppm(50000, 3600000UL, 30);
        printf("  1 MHz 理论误差: %lu ppm = %.4f%%\n", (unsigned long)ppm, ppm/10000.0);
        ck(ppm < 10000, "1 MHz 误差 < 1%");
        printf(" 10 kHz 理论误差: %lu ppm = %.4f%%\n",
             (unsigned long)estimate_error_ppm(500, 3600000UL, 30),
             estimate_error_ppm(500, 3600000UL, 30)/10000.0);
    }

    /* ---- 6. 格式化 ---- */
    {
        format_hz(100000156ULL, buf, sizeof(buf));
        ck(strcmp(buf, "100000.156") == 0, "format 100000.156");
        printf("  format: %s\n", buf);
        format_hz(1000000000ULL, buf, sizeof(buf));
        ck(strcmp(buf, "1000000.000") == 0, "format 1MHz");
        printf("  format: %s\n", buf);
        format_hz(10000ULL, buf, sizeof(buf));
        ck(strcmp(buf, "10.000") == 0, "format 10 Hz");
        printf("  format: %s\n", buf);
    }

    printf("==== 结果: %d 项通过, %d 项失败 ====\n", pass, fail);
    return fail == 0 ? 0 : 1;
}