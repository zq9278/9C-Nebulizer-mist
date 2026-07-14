#include "si5351_track.h"

/* ================== 通道开关优先用你工程已有实现；否则 fallback 到 Reg3 ================== */
#if defined(SI5351_EnableChannel) && defined(SI5351_DisableChannel) && defined(SI5351_DisableAll)
/* 直接使用外部实现 */
#else
/* ---- fallback: 通过 OUTPUT_ENABLE(Reg3) 位控通道 (1=关闭, 0=打开) ---- */
extern uint8_t i2cSendRegister(uint8_t reg, uint8_t data);
extern uint8_t Single_ReadI2C (uint8_t Slave_Address, uint8_t REG_Address);
#ifndef SI5351_ADDR7
#define SI5351_ADDR7        0x60
#endif
#ifndef SI_OUTPUT_ENABLE
#define SI_OUTPUT_ENABLE    3
#endif
static void _en_ch(uint8_t ch) {
    uint8_t m = Single_ReadI2C((SI5351_ADDR7<<1), SI_OUTPUT_ENABLE);
    m &= (uint8_t)~(1u<<ch);
    i2cSendRegister(SI_OUTPUT_ENABLE, m);
}
static void _dis_ch(uint8_t ch) {
    uint8_t m = Single_ReadI2C((SI5351_ADDR7<<1), SI_OUTPUT_ENABLE);
    m |= (uint8_t)(1u<<ch);
    i2cSendRegister(SI_OUTPUT_ENABLE, m);
}
static void _dis_all(void) { i2cSendRegister(SI_OUTPUT_ENABLE, 0xFF); }

#define SI5351_EnableChannel(ch)   _en_ch(ch)
#define SI5351_DisableChannel(ch)  _dis_ch(ch)
#define SI5351_DisableAll()        _dis_all()
#endif

/* ================== 采样工具：多次平均 + 可选等待 ================== */
static uint16_t _avg_adc(uint8_t ch, uint16_t samples, uint16_t settle_ms)
{
    if (settle_ms) HAL_Delay(settle_ms);
    if (samples == 0) samples = 1;
    uint32_t acc = 0;
    for (uint16_t i = 0; i < samples; ++i) {
        acc += (uint32_t)adc1_val_buf[ch];
        __NOP(); __NOP(); __NOP(); __NOP();
    }
    return (uint16_t)(acc / samples);
}

/* ================== 1) 简化追频（仅初始化时调用一次） ================== */
uint32_t SI5351_SimpleSweepFind(uint8_t ch, const si5351_track_cfg_t *cfg)
{
    if (!cfg) return 0;

    uint32_t f0 = cfg->f_min_hz ? cfg->f_min_hz : 2000000u;
    uint32_t f1 = cfg->f_max_hz ? cfg->f_max_hz : 3000000u;
    uint32_t st = cfg->step_hz   ? cfg->step_hz : 10000u;

    if (f0 < 2000000u) f0 = 2000000u;
    if (f1 > 3000000u) f1 = 3000000u;
    if (st == 0)       st = 10000u;

    uint32_t f_best = 0;
    uint16_t a_best = 0;

    for (uint32_t f = f0; f <= f1; f += st) {
        si5351aSetFrequency(f, ch);
        uint16_t a = _avg_adc(ch, cfg->samples, cfg->settle_ms);
        if (a >= a_best) { a_best = a; f_best = f; }  /* 取“最大且靠后”的点，抗台阶 */
    }
    return f_best;
}

void SI5351_TrackInit10k(uint8_t ch, const si5351_track_cfg_t *cfg, si5351_track_state_t *st)
{
    si5351_track_cfg_t C = *cfg;
    if (C.f_min_hz < 2000000u) C.f_min_hz = 2000000u;
    if (C.f_max_hz > 3000000u) C.f_max_hz = 3000000u;
    if (C.step_hz   == 0)      C.step_hz   = 10000u;
    if (C.offset_hz == 0)      C.offset_hz = 20000u;

    st->ch     = ch;
    st->f_peak = SI5351_SimpleSweepFind(ch, &C);
    if (st->f_peak == 0) st->f_peak = (C.f_min_hz + C.f_max_hz) / 2;

    st->a_peak = _avg_adc(ch, C.samples, C.settle_ms);

    /* 计算并下发工作点（钳边）——运行阶段不再实时追频 */
    uint32_t fw = st->f_peak + C.offset_hz;
    if (fw < C.f_min_hz) fw = C.f_min_hz;
    if (fw > C.f_max_hz) fw = C.f_max_hz;
    st->f_work = fw;
    si5351aSetFrequency(fw, ch);
}

/* ================== 2) 仅缺水保护（组级），运行期周期调用 ================== */
uint8_t SI5351_WP_GroupStep(const si5351_wp_cfg_t *cfg,
                            si5351_wp_group_t *grp,
                            si5351_wp_state_t st_arr[], uint8_t ch_count)
{
    if (ch_count == 0) return 0;

    /* ---- 阶段 A：组保护中（全关），到时只对 leader 探测 ---- */
    if (grp->group_tripped) {
        uint32_t now = HAL_GetTick();
        if (now >= grp->next_probe_ms && grp->leader < ch_count) {
            uint8_t lead = grp->leader;

            /* 1) 短暂打开 leader 做探测 */
            SI5351_EnableChannel(lead);
            uint32_t deadline = now + cfg->probe_on_window_ms;

            /* 2) 采样判定 */
            uint16_t a = _avg_adc(lead, cfg->probe_samples, cfg->probe_settle_ms);

            if (a >= cfg->wet_adc_release) {
                if (++grp->wet_streak >= cfg->confirm_count) {
                    /* —— 满足释放：一次性全开，退出保护 —— */
                    for (uint8_t i = 0; i < ch_count; ++i) {
                        SI5351_EnableChannel(i);
                        st_arr[i].tripped = 0;
                        st_arr[i].recover_count++;
                    }
                    grp->group_tripped = 0;
                    grp->leader = 0xFF;
                    grp->wet_streak = 0;
                    grp->next_probe_ms = 0;
                    return 0;
                }
            } else {
                grp->wet_streak = 0;
            }

            /* 3) 未恢复：严格控制探测开通时间并关闭 leader，等待下次重试 */
            if (cfg->probe_on_window_ms) {
                while ((int32_t)(HAL_GetTick() - deadline) < 0) { __NOP(); }
            }
            SI5351_DisableChannel(lead);
            grp->next_probe_ms = HAL_GetTick() + cfg->retry_ms;
        }
        return 1; /* 仍处于组保护 */
    }

    /* ---- 阶段 B：正常监看（未触发）——一路触发 → 全关并进入保护 ---- */
    for (uint8_t ch = 0; ch < ch_count; ++ch) {
        si5351_wp_state_t *s = &st_arr[ch];

        uint16_t a = _avg_adc(ch, cfg->samples, cfg->settle_ms);

        if (a < cfg->dry_adc_thresh) {
            if (++s->dry_streak >= cfg->confirm_count) {
                /* —— 触发：记录 leader，组全关 —— */
                grp->group_tripped = 1;
                grp->leader = ch;
                grp->wet_streak = 0;
                grp->next_probe_ms = HAL_GetTick() + cfg->retry_ms;

                for (uint8_t i = 0; i < ch_count; ++i) {
                    st_arr[i].tripped = 1;
                    st_arr[i].dry_streak = 0;
                    st_arr[i].trip_count++;
                    SI5351_DisableChannel(i);
                }
                return 1;
            }
        } else {
            s->dry_streak = 0;
        }
    }

    return 0; /* 正常 */
}
