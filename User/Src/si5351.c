#include "si5351.h"

#ifndef MIST_HOST_TEST
#include "i2c.h"
#endif

#define SI5351_MAX_DENOM        1048575u
#define SI5351_MIN_FREQ_HZ      1000000u
#define SI5351_MAX_FREQ_HZ      112500000u
#define SI5351_OEN_ALL_OFF      0xFFu
#define SI5351_OEN_ALL_ON       0xF8u
#define SI5351_PLLA_RESET_MASK  0x20u

static void si5351_pack_synth_p(uint32_t p1,
                                uint32_t p2,
                                uint32_t p3,
                                uint8_t r_div,
                                uint8_t regs[8])
{
  regs[0] = (uint8_t)((p3 >> 8) & 0xFFu);
  regs[1] = (uint8_t)(p3 & 0xFFu);
  regs[2] = (uint8_t)(((p1 >> 16) & 0x03u) | (r_div & 0x70u));
  regs[3] = (uint8_t)((p1 >> 8) & 0xFFu);
  regs[4] = (uint8_t)(p1 & 0xFFu);
  regs[5] = (uint8_t)((((p3 >> 16) & 0x0Fu) << 4) | ((p2 >> 16) & 0x0Fu));
  regs[6] = (uint8_t)((p2 >> 8) & 0xFFu);
  regs[7] = (uint8_t)(p2 & 0xFFu);
}

/*
 * Compute independent MultiSynth0/1/2 registers against the fixed 900 MHz PLL A
 * using exact 64-bit integer arithmetic (no soft-float, < 0.01 Hz error at 2-3 MHz).
 * Channels CLK0/CLK1/CLK2 never disturb PLL A or each other.
 */
bool SI5351_PackMultiSynthRegs(uint32_t frequency_hz,
                               uint8_t regs_out[8],
                               uint8_t *clk_ctrl_out)
{
  uint32_t a;
  uint32_t rem;
  uint32_t b;
  uint32_t c;
  uint32_t p1;
  uint32_t p2;
  uint32_t p3;
  uint8_t ctrl;

  if ((regs_out == 0) || (frequency_hz < SI5351_MIN_FREQ_HZ) ||
      (frequency_hz > SI5351_MAX_FREQ_HZ))
  {
    return false;
  }

  a = (uint32_t)(SI5351_PLL_A_FREQ_HZ / frequency_hz);
  rem = (uint32_t)(SI5351_PLL_A_FREQ_HZ % frequency_hz);
  c = SI5351_MAX_DENOM;
  b = (uint32_t)(((uint64_t)rem * (uint64_t)c + (frequency_hz / 2u)) / frequency_hz);

  if (b >= c)
  {
    b = 0u;
    a++;
  }

  if ((a < 8u) || (a > 900u))
  {
    return false;
  }

  if (b == 0u)
  {
    p1 = (128u * a) - 512u;
    p2 = 0u;
    p3 = 1u;
    /* AN619: MSx_INT may only be set for even integer dividers. */
    ctrl = (uint8_t)(SI_CLK_DRIVE_8MA | SI_CLK_SRC_PLL_A |
                     (((a & 1u) == 0u) ? SI_CLK_MS_INT : 0u));
  }
  else
  {
    uint32_t floor_128_bc = (uint32_t)(((uint64_t)128u * (uint64_t)b) / (uint64_t)c);
    p1 = (128u * a) + floor_128_bc - 512u;
    p2 = (128u * b) - (c * floor_128_bc);
    p3 = c;
    ctrl = (uint8_t)(SI_CLK_DRIVE_8MA | SI_CLK_SRC_PLL_A);
  }

  si5351_pack_synth_p(p1, p2, p3, SI_R_DIV_1, regs_out);
  if (clk_ctrl_out != 0)
  {
    *clk_ctrl_out = ctrl;
  }
  return true;
}

#ifndef MIST_HOST_TEST

#ifndef SI5351_I2C_HANDLE
#define SI5351_I2C_HANDLE hi2c2
#endif

static bool g_si5351_pll_ready;
static uint8_t g_si5351_oen_mask = SI5351_OEN_ALL_OFF;
static uint8_t g_si5351_active_ctrl[3] = {
  SI_CLK_DRIVE_8MA | SI_CLK_SRC_PLL_A,
  SI_CLK_DRIVE_8MA | SI_CLK_SRC_PLL_A,
  SI_CLK_DRIVE_8MA | SI_CLK_SRC_PLL_A,
};
static uint8_t g_si5351_hw_ctrl[3] = {
  SI_CLK_PDN,
  SI_CLK_PDN,
  SI_CLK_PDN,
};
static uint32_t g_si5351_i2c_error_count;

static void si5351_recover_i2c(void)
{
  (void)HAL_I2C_DeInit(&SI5351_I2C_HANDLE);
  MX_I2C2_Init();
}

static bool si5351_write_burst(uint8_t start_reg, const uint8_t *data, uint16_t len)
{
  HAL_StatusTypeDef status;

  status = HAL_I2C_Mem_Write(&SI5351_I2C_HANDLE,
                             (uint16_t)(SI5351_ADDR7 << 1),
                             start_reg,
                             I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)data,
                             len,
                             SI5351_I2C_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    return true;
  }

  g_si5351_i2c_error_count++;
  si5351_recover_i2c();

  status = HAL_I2C_Mem_Write(&SI5351_I2C_HANDLE,
                             (uint16_t)(SI5351_ADDR7 << 1),
                             start_reg,
                             I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)data,
                             len,
                             SI5351_I2C_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    g_si5351_i2c_error_count++;
    return false;
  }

  return true;
}

static bool si5351_write_reg(uint8_t reg, uint8_t val)
{
  return si5351_write_burst(reg, &val, 1u);
}

static bool si5351_setup_pll_a_900mhz(void)
{
  uint8_t regs[8];
  const uint32_t p1 = (128u * SI5351_PLL_A_MULT) - 512u;

  /* Integer feedback divider (a = 36, b = 0, c = 1) -> exact 900.000000 MHz VCO. */
  si5351_pack_synth_p(p1, 0u, 1u, 0u, regs);
  if (!si5351_write_burst(SI_SYNTH_PLL_A, regs, sizeof(regs)))
  {
    return false;
  }

  /* Reset PLL A once after programming VCO divider. */
  return si5351_write_reg(SI_PLL_RESET, SI5351_PLLA_RESET_MASK);
}

bool SI5351_Init(void)
{
  g_si5351_pll_ready = false;

  if (!SI5351_ForceDisableAll())
  {
    return false;
  }

  if (!si5351_setup_pll_a_900mhz())
  {
    return false;
  }

  g_si5351_pll_ready = true;
  return true;
}

bool SI5351_SetFrequency(uint32_t frequency_hz, uint8_t ch)
{
  static const uint8_t ms_bases[3] = { SI_SYNTH_MS_0, SI_SYNTH_MS_1, SI_SYNTH_MS_2 };
  uint8_t regs[8];
  uint8_t target_ctrl;

  if (ch > 2u)
  {
    return false;
  }

  if (!g_si5351_pll_ready && !SI5351_Init())
  {
    return false;
  }

  if (!SI5351_PackMultiSynthRegs(frequency_hz, regs, &target_ctrl))
  {
    return false;
  }

  if (!si5351_write_burst(ms_bases[ch], regs, sizeof(regs)))
  {
    return false;
  }

  g_si5351_active_ctrl[ch] = target_ctrl;

  /* Only update CLKx_CONTROL if the channel is currently powered up and mode bits changed. */
  if (((g_si5351_hw_ctrl[ch] & SI_CLK_PDN) == 0u) && (g_si5351_hw_ctrl[ch] != target_ctrl))
  {
    if (!si5351_write_reg((uint8_t)(SI_CLK0_CONTROL + ch), target_ctrl))
    {
      return false;
    }
    g_si5351_hw_ctrl[ch] = target_ctrl;
  }

  return true;
}

void si5351aSetFrequency(uint32_t frequency, uint8_t ch)
{
  (void)SI5351_SetFrequency(frequency, ch);
}

bool SI5351_PowerUpAll(void)
{
  if ((g_si5351_hw_ctrl[0] == g_si5351_active_ctrl[0]) &&
      (g_si5351_hw_ctrl[1] == g_si5351_active_ctrl[1]) &&
      (g_si5351_hw_ctrl[2] == g_si5351_active_ctrl[2]))
  {
    return true;
  }

  if (!si5351_write_burst(SI_CLK0_CONTROL, g_si5351_active_ctrl, 3u))
  {
    return false;
  }

  g_si5351_hw_ctrl[0] = g_si5351_active_ctrl[0];
  g_si5351_hw_ctrl[1] = g_si5351_active_ctrl[1];
  g_si5351_hw_ctrl[2] = g_si5351_active_ctrl[2];
  return true;
}

bool SI5351_EnableChannel(uint8_t ch)
{
  uint8_t next_mask;

  if (ch > 2u)
  {
    return false;
  }

  if (g_si5351_hw_ctrl[ch] != g_si5351_active_ctrl[ch])
  {
    if (!si5351_write_reg((uint8_t)(SI_CLK0_CONTROL + ch), g_si5351_active_ctrl[ch]))
    {
      return false;
    }
    g_si5351_hw_ctrl[ch] = g_si5351_active_ctrl[ch];
  }

  next_mask = (uint8_t)(g_si5351_oen_mask & ~(1u << ch));
  if (!si5351_write_reg(SI_OUTPUT_ENABLE, next_mask))
  {
    return false;
  }

  g_si5351_oen_mask = next_mask;
  return true;
}

bool SI5351_DisableChannel(uint8_t ch)
{
  uint8_t next_mask;

  if (ch > 2u)
  {
    return false;
  }

  next_mask = (uint8_t)(g_si5351_oen_mask | (1u << ch));
  if (!si5351_write_reg(SI_OUTPUT_ENABLE, next_mask))
  {
    return false;
  }
  g_si5351_oen_mask = next_mask;

  if (g_si5351_hw_ctrl[ch] != SI_CLK_PDN)
  {
    if (!si5351_write_reg((uint8_t)(SI_CLK0_CONTROL + ch), SI_CLK_PDN))
    {
      return false;
    }
    g_si5351_hw_ctrl[ch] = SI_CLK_PDN;
  }

  return true;
}

bool SI5351_EnableAll(void)
{
  if (!si5351_write_reg(SI_OUTPUT_ENABLE, SI5351_OEN_ALL_ON))
  {
    return false;
  }
  g_si5351_oen_mask = SI5351_OEN_ALL_ON;
  return true;
}

bool SI5351_DisableAll(void)
{
  if (!si5351_write_reg(SI_OUTPUT_ENABLE, SI5351_OEN_ALL_OFF))
  {
    return false;
  }
  g_si5351_oen_mask = SI5351_OEN_ALL_OFF;
  return true;
}

bool SI5351_ForceDisableAll(void)
{
  static const uint8_t pdn_all[3] = { SI_CLK_PDN, SI_CLK_PDN, SI_CLK_PDN };
  bool ok_oen = si5351_write_reg(SI_OUTPUT_ENABLE, SI5351_OEN_ALL_OFF);
  bool ok_pdn = si5351_write_burst(SI_CLK0_CONTROL, pdn_all, sizeof(pdn_all));

  if (ok_oen)
  {
    g_si5351_oen_mask = SI5351_OEN_ALL_OFF;
  }
  if (ok_pdn)
  {
    g_si5351_hw_ctrl[0] = SI_CLK_PDN;
    g_si5351_hw_ctrl[1] = SI_CLK_PDN;
    g_si5351_hw_ctrl[2] = SI_CLK_PDN;
  }

  return ok_oen && ok_pdn;
}

uint32_t SI5351_GetI2cErrorCount(void)
{
  return g_si5351_i2c_error_count;
}

#endif /* !MIST_HOST_TEST */
