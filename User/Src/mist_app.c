#include "mist_app.h"

#include "main.h"
#include "adc.h"
#include "usart.h"
#include "mist_protocol.h"
#include "si5351.h"
#include "si5351_track.h"

typedef struct {
  uint8_t initialized;
  uint8_t tracking_ready;
  uint8_t desired_level;
  uint8_t running;
  uint16_t fault_code;
} mist_device_state_t;

#define APP_LED_BLINK_PERIOD_MS       250u
#define APP_PROTECTION_PERIOD_MS      20u
#define APP_WATER_LEVEL_DEBOUNCE_CNT  3u
#define APP_OUTPUT_PWM_PERIOD_MS      20u
#define APP_OUTPUT_STARTUP_BOOST_MS   500u
#define APP_TRACK_ADC_WARMUP_MS       20u
#define APP_TRACK_CH_SETTLE_MS        20u
#define APP_TRACK_BOOT_DELAY_MS       2000u
#define APP_UART_LINK_PROBE_ENABLED   0u
#define APP_UART_LINK_PROBE_PERIOD_MS 500u
#define APP_UART_LINK_PROBE_STOP_MS   5000u
#define APP_BRINGUP_BYPASS_PROTECTION 0u
#define APP_LEVEL_LOW_DUTY_PERCENT    35u
#define APP_LEVEL_MID_DUTY_PERCENT    65u
#define APP_LEVEL_HIGH_DUTY_PERCENT   100u

uint16_t adc1_val_buf[3];

static mist_device_state_t g_mist_device;
static uint32_t g_last_led_tick;
static uint32_t g_last_protection_tick;
static uint32_t g_last_pwm_window_tick;
static uint32_t g_output_start_tick;
static uint8_t g_water_low_streak;
static uint8_t g_water_ok_streak;
static uint8_t g_water_low_latched;
static uint8_t g_resume_pending_after_low_water;
static uint8_t g_output_group_enabled;
static uint8_t g_tracking_in_progress;
static uint8_t g_tracking_pending;
static uint32_t g_tracking_start_tick;
static uint32_t g_boot_tick;
static uint32_t g_last_link_probe_tick;
static si5351_track_state_t g_track_state[3];

static void App_InitCommunication(void);
static void App_StartAdcDma(void);
static void App_EnterStandbyAfterPowerOn(void);
static void App_ProcessSerialCommands(void);
static void App_DelayWithProtocol(uint32_t delay_ms);
static void App_ServiceTracking(void);
static void App_ServiceLinkProbe(void);
static void App_InitMistHardware(void);
static uint8_t App_InitTracking(void);
static void App_TrackInit10k(uint8_t ch, const si5351_track_cfg_t *cfg, si5351_track_state_t *st);
static uint32_t App_SweepFind(uint8_t ch, const si5351_track_cfg_t *cfg);
static uint16_t App_AvgAdc(uint8_t ch, uint16_t samples, uint16_t settle_ms);
static void App_ApplyOutputs(void);
static void App_SetFault(uint16_t fault_code);
static void App_SI5351ForceDisableAll(void);
static void App_SI5351EnableGroup(void);
static void App_SI5351EnableSingleChannel(uint8_t ch);
static void App_SI5351DisableSingleChannel(uint8_t ch);
#if !APP_BRINGUP_BYPASS_PROTECTION
static uint8_t App_IsWaterLevelLowRaw(void);
static void App_EnterLowWaterProtection(void);
static void App_ExitLowWaterProtection(void);
static void App_ServiceProtection(void);
#endif
static void App_ServiceOutputPwm(void);
static void App_ServiceStatusLed(void);
static uint8_t App_SetLevel(uint8_t level);
static uint8_t App_Start(void);
static uint8_t App_Stop(void);
static uint8_t App_GetRunning(void);
static uint8_t App_GetActualLevel(void);
static uint16_t App_GetFaultCode(void);
static uint8_t App_GetDutyPercent(uint8_t level);
static uint8_t App_SI5351GetClkCtrlReg(uint8_t ch);
static void App_SI5351SetChannelPowered(uint8_t ch, uint8_t enabled);

static const si5351_track_cfg_t g_init_track_cfg = {
    .f_min_hz = 2000000u,
    .f_max_hz = 3000000u,
    .step_hz = 10000u,
    .offset_hz = 50000u,
    .settle_ms = 5u,
    .samples = 8u,
};

static const mist_protocol_ops_t g_mist_protocol_ops = {
    .set_level = App_SetLevel,
    .start = App_Start,
    .stop = App_Stop,
    .get_running = App_GetRunning,
    .get_actual_level = App_GetActualLevel,
    .get_fault_code = App_GetFaultCode,
};

void MistApp_Init(void)
{
  App_InitMistHardware();
  App_InitCommunication();
  App_StartAdcDma();

  App_EnterStandbyAfterPowerOn();
  g_boot_tick = HAL_GetTick();
  g_last_led_tick = HAL_GetTick();
  g_last_protection_tick = HAL_GetTick() - APP_PROTECTION_PERIOD_MS;
  g_tracking_pending = (uint8_t)(g_mist_device.fault_code == MIST_FAULT_NONE);
  g_tracking_start_tick = HAL_GetTick() + APP_TRACK_BOOT_DELAY_MS;
}

void MistApp_RunTasks(void)
{
#if !APP_BRINGUP_BYPASS_PROTECTION
  App_ServiceProtection();
#endif
  App_ServiceOutputPwm();
  App_ProcessSerialCommands();
  App_ServiceLinkProbe();
  App_ServiceTracking();
  App_ServiceStatusLed();
}

static void App_InitCommunication(void)
{
  MistProtocol_Init(&g_mist_protocol_ops);
  UART_AppStartReception();
}

static void App_StartAdcDma(void)
{
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc1_val_buf, 3u) != HAL_OK)
  {
    App_SetFault(MIST_FAULT_MCU_INTERNAL);
  }
}

static void App_EnterStandbyAfterPowerOn(void)
{
  g_mist_device.desired_level = MIST_LEVEL_OFF;
  g_mist_device.running = 0u;
  g_last_pwm_window_tick = HAL_GetTick();
  g_output_start_tick = 0u;
  g_output_group_enabled = 0u;
  App_SI5351ForceDisableAll();
}

static void App_ProcessSerialCommands(void)
{
  MistProtocol_Process();
}

static void App_DelayWithProtocol(uint32_t delay_ms)
{
  uint32_t start = HAL_GetTick();

  do
  {
    App_ProcessSerialCommands();
    HAL_Delay(1u);
  } while ((uint32_t)(HAL_GetTick() - start) < delay_ms);

  App_ProcessSerialCommands();
}

static void App_ServiceTracking(void)
{
  if ((g_tracking_pending == 0u) || (g_tracking_in_progress != 0u) ||
      (g_mist_device.tracking_ready != 0u) || (g_mist_device.fault_code != MIST_FAULT_NONE))
  {
    return;
  }

  if ((int32_t)(HAL_GetTick() - g_tracking_start_tick) < 0)
  {
    return;
  }

  if (App_InitTracking() == 0u)
  {
    App_SetFault(MIST_FAULT_MCU_INTERNAL);
  }

  App_EnterStandbyAfterPowerOn();
}

static void App_ServiceLinkProbe(void)
{
#if APP_UART_LINK_PROBE_ENABLED
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - g_boot_tick) > APP_UART_LINK_PROBE_STOP_MS)
  {
    return;
  }

  if ((uint32_t)(now - g_last_link_probe_tick) < APP_UART_LINK_PROBE_PERIOD_MS)
  {
    return;
  }

  g_last_link_probe_tick = now;
  MistProtocol_SendLinkProbe();
#endif
}

static uint8_t App_SI5351GetClkCtrlReg(uint8_t ch)
{
  return (uint8_t)(SI_CLK0_CONTROL + ch);
}

static void App_SI5351SetChannelPowered(uint8_t ch, uint8_t enabled)
{
  uint8_t reg;
  uint8_t value;

  if (ch > 2u)
  {
    return;
  }

  reg = App_SI5351GetClkCtrlReg(ch);
  value = Single_ReadI2C((SI5351_ADDR7 << 1), reg);

  if (enabled != 0u)
  {
    if (value == 0xFFu)
    {
      value = (uint8_t)(0x4Fu | SI_CLK_SRC_PLL_A);
    }
    else
    {
      value &= (uint8_t)~0x80u;
    }
  }
  else
  {
    value = (value == 0xFFu) ? 0x80u : (uint8_t)(value | 0x80u);
  }

  (void)i2cSendRegister(reg, value);
}

static void App_SI5351ForceDisableAll(void)
{
  SI5351_DisableAll();
  App_SI5351SetChannelPowered(0u, 0u);
  App_SI5351SetChannelPowered(1u, 0u);
  App_SI5351SetChannelPowered(2u, 0u);
}

static void App_SI5351EnableGroup(void)
{
  App_SI5351SetChannelPowered(0u, 1u);
  App_SI5351SetChannelPowered(1u, 1u);
  App_SI5351SetChannelPowered(2u, 1u);
  SI5351_EnableAll();
}

static void App_SI5351EnableSingleChannel(uint8_t ch)
{
  App_SI5351SetChannelPowered(ch, 1u);
  SI5351_EnableChannel(ch);
}

static void App_SI5351DisableSingleChannel(uint8_t ch)
{
  SI5351_DisableChannel(ch);
  App_SI5351SetChannelPowered(ch, 0u);
}

static void App_InitMistHardware(void)
{
  App_SI5351ForceDisableAll();

  g_mist_device.initialized = 1u;
  g_mist_device.tracking_ready = 0u;
  g_mist_device.desired_level = MIST_LEVEL_OFF;
  g_mist_device.running = 0u;
  g_mist_device.fault_code = MIST_FAULT_NONE;
  g_water_low_streak = 0u;
  g_water_ok_streak = 0u;
  g_water_low_latched = 0u;
  g_resume_pending_after_low_water = 0u;
  g_last_pwm_window_tick = HAL_GetTick();
  g_output_start_tick = 0u;
  g_output_group_enabled = 0u;
  g_tracking_in_progress = 0u;
  g_tracking_pending = 0u;
  g_tracking_start_tick = 0u;
  g_boot_tick = 0u;
  g_last_link_probe_tick = 0u;
}

static uint8_t App_InitTracking(void)
{
  g_tracking_pending = 0u;
  g_tracking_in_progress = 1u;
  App_DelayWithProtocol(APP_TRACK_ADC_WARMUP_MS);

  for (uint8_t ch = 0; ch < 3u; ++ch)
  {
    App_SI5351ForceDisableAll();
    App_SI5351EnableSingleChannel(ch);
    si5351aSetFrequency((g_init_track_cfg.f_min_hz + g_init_track_cfg.f_max_hz) / 2u, ch);
    App_DelayWithProtocol(APP_TRACK_CH_SETTLE_MS);
    App_TrackInit10k(ch, &g_init_track_cfg, &g_track_state[ch]);
    App_SI5351DisableSingleChannel(ch);
  }

  App_SI5351ForceDisableAll();
  g_output_group_enabled = 0u;
  g_mist_device.tracking_ready = 1u;
  g_tracking_in_progress = 0u;
  return 1u;
}

static void App_TrackInit10k(uint8_t ch, const si5351_track_cfg_t *cfg, si5351_track_state_t *st)
{
  si5351_track_cfg_t cfg_local = *cfg;
  uint32_t work_freq;

  if (cfg_local.f_min_hz < 2000000u)
  {
    cfg_local.f_min_hz = 2000000u;
  }
  if (cfg_local.f_max_hz > 3000000u)
  {
    cfg_local.f_max_hz = 3000000u;
  }
  if (cfg_local.step_hz == 0u)
  {
    cfg_local.step_hz = 10000u;
  }
  if (cfg_local.offset_hz == 0u)
  {
    cfg_local.offset_hz = 20000u;
  }

  st->ch = ch;
  st->f_peak = App_SweepFind(ch, &cfg_local);
  if (st->f_peak == 0u)
  {
    st->f_peak = (cfg_local.f_min_hz + cfg_local.f_max_hz) / 2u;
  }

  st->a_peak = App_AvgAdc(ch, cfg_local.samples, cfg_local.settle_ms);
  work_freq = st->f_peak + cfg_local.offset_hz;
  if (work_freq < cfg_local.f_min_hz)
  {
    work_freq = cfg_local.f_min_hz;
  }
  if (work_freq > cfg_local.f_max_hz)
  {
    work_freq = cfg_local.f_max_hz;
  }

  st->f_work = work_freq;
  si5351aSetFrequency(work_freq, ch);
  App_ProcessSerialCommands();
}

static uint32_t App_SweepFind(uint8_t ch, const si5351_track_cfg_t *cfg)
{
  uint32_t f_min = (cfg->f_min_hz != 0u) ? cfg->f_min_hz : 2000000u;
  uint32_t f_max = (cfg->f_max_hz != 0u) ? cfg->f_max_hz : 3000000u;
  uint32_t step = (cfg->step_hz != 0u) ? cfg->step_hz : 10000u;
  uint32_t best_freq = 0u;
  uint16_t best_adc = 0u;

  if (f_min < 2000000u)
  {
    f_min = 2000000u;
  }
  if (f_max > 3000000u)
  {
    f_max = 3000000u;
  }

  for (uint32_t freq = f_min; freq <= f_max; freq += step)
  {
    uint16_t adc;

    si5351aSetFrequency(freq, ch);
    adc = App_AvgAdc(ch, cfg->samples, cfg->settle_ms);
    if (adc >= best_adc)
    {
      best_adc = adc;
      best_freq = freq;
    }
  }

  return best_freq;
}

static uint16_t App_AvgAdc(uint8_t ch, uint16_t samples, uint16_t settle_ms)
{
  uint32_t acc = 0u;

  App_DelayWithProtocol(settle_ms);
  if (samples == 0u)
  {
    samples = 1u;
  }

  for (uint16_t i = 0u; i < samples; ++i)
  {
    acc += (uint32_t)adc1_val_buf[ch];
    App_ProcessSerialCommands();
  }

  return (uint16_t)(acc / samples);
}

static uint8_t App_GetDutyPercent(uint8_t level)
{
  switch (level)
  {
    case MIST_LEVEL_LOW:
      return APP_LEVEL_LOW_DUTY_PERCENT;
    case MIST_LEVEL_MID:
      return APP_LEVEL_MID_DUTY_PERCENT;
    case MIST_LEVEL_HIGH:
      return APP_LEVEL_HIGH_DUTY_PERCENT;
    default:
      return 0u;
  }
}

static void App_ApplyOutputs(void)
{
  uint8_t duty_percent = App_GetDutyPercent(g_mist_device.desired_level);

  App_SI5351ForceDisableAll();
  g_output_group_enabled = 0u;
  g_last_pwm_window_tick = HAL_GetTick();
  g_output_start_tick = 0u;

  if ((g_mist_device.running == 0u) || (g_mist_device.fault_code != MIST_FAULT_NONE) ||
      (duty_percent == 0u))
  {
    return;
  }

  g_output_start_tick = HAL_GetTick();

  if (duty_percent >= 100u)
  {
    App_SI5351EnableGroup();
    g_output_group_enabled = 1u;
  }
}

static void App_SetFault(uint16_t fault_code)
{
  if (g_mist_device.fault_code == fault_code)
  {
    return;
  }

  g_mist_device.fault_code = fault_code;

  if (fault_code != MIST_FAULT_NONE)
  {
    g_mist_device.running = 0u;
    App_SI5351ForceDisableAll();
    g_output_group_enabled = 0u;
    g_output_start_tick = 0u;
  }

  MistProtocol_RequestAsyncFaultReport();
}

#if !APP_BRINGUP_BYPASS_PROTECTION
static uint8_t App_IsWaterLevelLowRaw(void)
{
  return (uint8_t)(HAL_GPIO_ReadPin(liquidlevel_GPIO_Port, liquidlevel_Pin) == GPIO_PIN_SET);
}

static void App_EnterLowWaterProtection(void)
{
  if (g_water_low_latched != 0u)
  {
    return;
  }

  g_water_low_latched = 1u;
  /* Preserve whether low water interrupted an active run so the main board can
   * resume the previous treatment state after it has entered PAUSED and the
   * cover-close condition is satisfied.
   */
  g_resume_pending_after_low_water = g_mist_device.running;

  if ((g_mist_device.fault_code == MIST_FAULT_NONE) ||
      (g_mist_device.fault_code == MIST_FAULT_LOW_WATER))
  {
    App_SetFault(MIST_FAULT_LOW_WATER);
  }
}

static void App_ExitLowWaterProtection(void)
{
  if (g_water_low_latched == 0u)
  {
    return;
  }

  g_water_low_latched = 0u;

  /* Only clear the fault we raised for low water. Other faults must remain
   * latched so the main board does not resume into an unsafe state.
   */
  if (g_mist_device.fault_code == MIST_FAULT_LOW_WATER)
  {
    App_SetFault(MIST_FAULT_NONE);
  }
}

static void App_ServiceProtection(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t water_low;

  if ((uint32_t)(now - g_last_protection_tick) < APP_PROTECTION_PERIOD_MS)
  {
    return;
  }

  g_last_protection_tick = now;
  water_low = App_IsWaterLevelLowRaw();

  if (water_low != 0u)
  {
    if (g_water_low_streak < APP_WATER_LEVEL_DEBOUNCE_CNT)
    {
      g_water_low_streak++;
    }
    g_water_ok_streak = 0u;

    if (g_water_low_streak >= APP_WATER_LEVEL_DEBOUNCE_CNT)
    {
      App_EnterLowWaterProtection();
    }
  }
  else
  {
    if (g_water_ok_streak < APP_WATER_LEVEL_DEBOUNCE_CNT)
    {
      g_water_ok_streak++;
    }
    g_water_low_streak = 0u;

    if ((g_water_ok_streak >= APP_WATER_LEVEL_DEBOUNCE_CNT) &&
        (g_water_low_latched != 0u))
    {
      App_ExitLowWaterProtection();
    }
  }
}
#endif

static void App_ServiceOutputPwm(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  uint32_t on_time_ms;
  uint8_t duty_percent = App_GetDutyPercent(g_mist_device.desired_level);

  if ((g_mist_device.running == 0u) || (g_mist_device.fault_code != MIST_FAULT_NONE) ||
      (duty_percent == 0u))
  {
    if (g_output_group_enabled != 0u)
    {
      App_SI5351ForceDisableAll();
      g_output_group_enabled = 0u;
    }
    g_last_pwm_window_tick = now;
    return;
  }

  if (duty_percent >= 100u)
  {
    if (g_output_group_enabled == 0u)
    {
      App_SI5351EnableGroup();
      g_output_group_enabled = 1u;
    }
    g_last_pwm_window_tick = now;
    return;
  }

  if ((uint32_t)(now - g_output_start_tick) < APP_OUTPUT_STARTUP_BOOST_MS)
  {
    if (g_output_group_enabled == 0u)
    {
      App_SI5351EnableGroup();
      g_output_group_enabled = 1u;
    }
    g_last_pwm_window_tick = now;
    return;
  }

  if ((uint32_t)(now - g_last_pwm_window_tick) >= APP_OUTPUT_PWM_PERIOD_MS)
  {
    g_last_pwm_window_tick = now;
  }

  elapsed = (uint32_t)(now - g_last_pwm_window_tick);
  on_time_ms = ((uint32_t)duty_percent * APP_OUTPUT_PWM_PERIOD_MS) / 100u;

  if (elapsed < on_time_ms)
  {
    if (g_output_group_enabled == 0u)
    {
      App_SI5351EnableGroup();
      g_output_group_enabled = 1u;
    }
  }
  else if (g_output_group_enabled != 0u)
  {
    App_SI5351ForceDisableAll();
    g_output_group_enabled = 0u;
  }
}

static void App_ServiceStatusLed(void)
{
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - g_last_led_tick) < APP_LED_BLINK_PERIOD_MS)
  {
    return;
  }

  g_last_led_tick = now;
  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
}

static uint8_t App_SetLevel(uint8_t level)
{
  if (level > MIST_LEVEL_HIGH)
  {
    return MIST_ERR_INVALID_LEVEL;
  }

  g_mist_device.desired_level = level;

  if (level == MIST_LEVEL_OFF)
  {
    g_mist_device.running = 0u;
    g_resume_pending_after_low_water = 0u;
  }

  if (g_tracking_in_progress == 0u)
  {
    App_ApplyOutputs();
  }
  return MIST_ERR_OK;
}

static uint8_t App_Start(void)
{
  if (g_mist_device.initialized == 0u)
  {
    return MIST_ERR_NOT_READY;
  }

  if (g_mist_device.fault_code != MIST_FAULT_NONE)
  {
    return MIST_ERR_SAFETY_LOCKED;
  }
  if (g_tracking_in_progress != 0u)
  {
    return MIST_ERR_BUSY;
  }
#if !APP_BRINGUP_BYPASS_PROTECTION
  if (App_IsWaterLevelLowRaw() != 0u)
  {
    return MIST_ERR_SAFETY_LOCKED;
  }
#endif

  if (g_mist_device.desired_level == MIST_LEVEL_OFF)
  {
    return MIST_ERR_INVALID_LEVEL;
  }

  if (g_mist_device.tracking_ready == 0u)
  {
    if (App_InitTracking() == 0u)
    {
      App_SetFault(MIST_FAULT_MCU_INTERNAL);
      return MIST_ERR_INTERNAL_ERROR;
    }
  }

  if (g_mist_device.running != 0u)
  {
    g_resume_pending_after_low_water = 0u;
    return MIST_ERR_OK;
  }

  g_mist_device.running = 1u;
  g_resume_pending_after_low_water = 0u;
  App_ApplyOutputs();
  return MIST_ERR_OK;
}

static uint8_t App_Stop(void)
{
  g_mist_device.running = 0u;
  g_resume_pending_after_low_water = 0u;
  if (g_tracking_in_progress == 0u)
  {
    App_SI5351ForceDisableAll();
  }
  g_output_group_enabled = 0u;
  g_output_start_tick = 0u;
  return MIST_ERR_OK;
}

static uint8_t App_GetRunning(void)
{
  return (uint8_t)((g_mist_device.running != 0u) && (g_mist_device.fault_code == MIST_FAULT_NONE));
}

static uint8_t App_GetActualLevel(void)
{
  if ((g_mist_device.running == 0u) || (g_mist_device.fault_code != MIST_FAULT_NONE))
  {
    return MIST_LEVEL_OFF;
  }

  return g_mist_device.desired_level;
}

static uint16_t App_GetFaultCode(void)
{
  return g_mist_device.fault_code;
}
