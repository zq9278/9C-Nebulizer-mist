#ifndef __SI5351_TRACK_H__
#define __SI5351_TRACK_H__

/* 按芯片改成相应 HAL 头：stm32g0xx_hal.h / stm32f1xx_hal.h / ... */
#include "stm32g0xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========== 外部符号（工程已存在） ========== */
extern void si5351aSetFrequency(uint32_t frequency, uint8_t Chanal);
extern uint16_t adc1_val_buf[3];   /* 与 CLK0/1/2 对应 */

/* ========== 初始化用的“简化追频”配置与状态（只在上电/初始化时用一次） ========== */
typedef struct {
    uint32_t f_min_hz;      /* 默认 2,000,000 */
    uint32_t f_max_hz;      /* 默认 3,000,000 */
    uint32_t step_hz;       /* 默认 10,000 (10 kHz) */
    uint32_t offset_hz;     /* 工作点 = 峰值 + offset，默认 20,000 */
    uint16_t settle_ms;     /* 设频后等待稳定，建议 3~5 ms */
    uint16_t samples;       /* 每点平均次数，建议 4~16 */
} si5351_track_cfg_t;

typedef struct {
    uint8_t  ch;            /* 0/1/2 */
    uint32_t f_peak;        /* 扫描得到的峰值频率（电流最大） */
    uint32_t f_work;        /* 实际下发频率 = f_peak + offset（钳边） */
    uint16_t a_peak;        /* 峰值点的电流均值 */
} si5351_track_state_t;

/* ========== 缺水保护（组级，一路触发→全关；恢复→全开） ========== */
typedef struct {
    /* 判定与去抖 */
    uint16_t dry_adc_thresh;     /* 低于此值判“缺水趋势” */
    uint16_t wet_adc_release;    /* 探测时高于此值判“恢复”（应 > dry） */
    uint16_t confirm_count;      /* 连续 N 次满足才触发/释放 */

    /* 常规监看 */
    uint16_t samples;            /* 监看平均次数 */
    uint16_t settle_ms;          /* 监看等待 */

    /* 重试与探测 */
    uint32_t retry_ms;           /* 触发后等待多久再探测 */
    uint16_t probe_samples;      /* 探测平均次数 */
    uint16_t probe_settle_ms;    /* 探测等待 */
    uint16_t probe_on_window_ms; /* 探测最多开多久(0=不限制)，避免发热 */
} si5351_wp_cfg_t;

/* 每路状态 */
typedef struct {
    uint8_t  ch;                 /* 0/1/2 */
    uint8_t  tripped;            /* 1=该路处于保护标记（组触发时一并置1） */
    uint16_t dry_streak;         /* 连续低电流计数 */
    uint32_t trip_count;         /* 累计触发次数 */
    uint32_t recover_count;      /* 累计恢复次数（组恢复时+1） */
} si5351_wp_state_t;

/* 组状态 */
typedef struct {
    uint8_t  group_tripped;      /* 1=全组处于保护中（全关） */
    uint8_t  leader;             /* 首个触发的通道号（只对其做探测） */
    uint16_t wet_streak;         /* 释放去抖计数 */
    uint32_t next_probe_ms;      /* 下次允许探测的时刻 */
} si5351_wp_group_t;

/* ========== 初始化追频 API（仅一次） ========== */
/* 1) 2~3MHz 范围内按 10kHz 步进扫频，返回峰值频率（失败返回 0） */
uint32_t SI5351_SimpleSweepFind(uint8_t ch, const si5351_track_cfg_t *cfg);
/* 2) 初始化通道：扫频找峰，并下发工作点 = 峰值 + offset（不做实时追频） */
void SI5351_TrackInit10k(uint8_t ch, const si5351_track_cfg_t *cfg, si5351_track_state_t *st);

/* ========== 缺水保护（组） API（运行期仅调用这个） ========== */
static inline void SI5351_WP_Init(uint8_t ch, si5351_wp_state_t *st) {
    st->ch = ch; st->tripped = 0; st->dry_streak = 0; st->trip_count = 0; st->recover_count = 0;
}
static inline void SI5351_WP_GroupInit(si5351_wp_group_t *grp) {
    grp->group_tripped = 0; grp->leader = 0xFF; grp->wet_streak = 0; grp->next_probe_ms = 0;
}

/* 周期调用：未触发→逐路监看；任一路触发→全关并进入组保护；
   保护中→到时只对 leader 探测，满足释放条件→一次性全开。
   返回：group_tripped（1=全组保护中，0=正常） */
uint8_t SI5351_WP_GroupStep(const si5351_wp_cfg_t *cfg,
                            si5351_wp_group_t *grp,
                            si5351_wp_state_t st_arr[], uint8_t ch_count);

#ifdef __cplusplus
}
#endif
#endif /* __SI5351_TRACK_H__ */
