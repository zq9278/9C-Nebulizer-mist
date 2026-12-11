#include "mist_app.h"

#ifndef MIST_HOST_TEST
#include "main.h"
#include "adc.h"
#include "usart.h"
#endif

#include "mist_protocol.h"
#include "si5351.h"
#include "si5351_track.h"

#include <string.h>

typedef struct {
  uint8_t initialized;
  uint8_t tracking_ready;
  uint8_t desired_level;
  uint8_t running;
  uint16_t fault_code;
} mist_device_state_t;

typedef enum {
  MIST_SWEEP_IDLE = 0u,
  MIST_SWEEP_WARMUP = 1u,
  MIST_SWEEP_CH_SETTLE = 2u,
  MIST_SWEEP_POINT_SETTLE = 3u,
} mist_sweep_phase_t;

typedef struct {
  mist_sweep_phase_t phase;
  uint8_t ch;
  uint32_t freq_hz;
  uint32_t best_freq_hz;
  uint16_t best_adc;
  uint32_t deadline_ms;
} mist_sweep_ctx_t;

#define APP_LED_BLINK_PERIOD_MS       250u
#define APP_PROTECTION_PERIOD_MS      20u
#define APP_WATER_LEVEL_DEBOUNCE_CNT  3u
#define APP_LOW_WATER_REPORT_DELAY_MS 5000u
#define APP_HOST_COMMS_TIMEOUT_MS     6000u
#define APP_OUTPUT_PWM_PERIOD_MS      20u
#define APP_OUTPUT_STARTUP_BOOST_MS   500u
#define APP_TRACK_ADC_WARMUP_MS       20u
#define APP_TRACK_CH_SETTLE_MS        20u
#define APP_BRINGUP_BYPASS_PROTECTION 0u
#define APP_LEVEL_LOW_DUTY_PERCENT    80u
#define APP_LEVEL_MID_DUTY_PERCENT    90u
#define APP_LEVEL_HIGH_DUTY_PERCENT   100u

/* Written continuously by circular ADC1 DMA; must be volatile for -Os/-O2 reads. */
volatile uint16_t adc1_val_buf[3];

static mist_device_state_t g_mist_device;
static mist_sweep_ctx_t g_sweep;
static si5351_track_state_t g_track_state[3];

static uint32_t g_last_led_tick;
static uint32_t g_last_protection_tick;
static uint32_t g_last_pwm_window_tick;
static uint32_t g_output_start_tick;
static uint8_t g_water_low_streak;
static uint8_t g_water_ok_streak;
static uint8_t g_water_low_latched;
static uint8_t g_water_low_report_pending;
static uint32_t g_water_low_report_deadline_tick;
static uint8_t g_output_group_enabled;
static uint8_t g_output_powered_up;

static const si5351_track_cfg_t g_init_track_cfg = {
  .f_min_hz = 2000000u,
  .f_max_hz = 3000000u,
  .step_hz = 10000u,
  .offset_hz = 50000u,
  .settle_ms = 5u,
  .samples = 8u,
};

static uint8_t App_SetLevel(uint8_t level);
static uint8_t App_Start(void);
static uint8_t App_Stop(void);
static uint8_t App_GetRunning(void);
static uint8_t App_GetActualLevel(void);
static uint16_t App_GetFaultCode(void);
static void App_SetFault(uint16_t fault_code);
static void App_ApplyOutputs(void);
static void App_AbortSweep(void);
#if !APP_BRINGUP_BYPASS_PROTECTION
static void App_EnterLowWaterProtection(void);
#endif

static const mist_protocol_ops_t g_mist_protocol_ops = {
  .set_level = App_SetLevel,
  .start = App_Start,
  .stop = App_Stop,
  .get_running = App_GetRunning,
  .get_actual_level = App_GetActualLevel,
  .get_fault_code = App_GetFaultCode,
};

static void App_DelayUsApprox(uint32_t us)
{
#ifndef MIST_HOST_TEST
  /* 64 MHz Cortex-M0+: ~4 cycles per loop iteration -> ~16 iterations per us. */
  volatile uint32_t count = us * 16u;
  while (count-- > 0u)
  {
    __NOP();
  }
#else
  (void)us;
#endif
}

static uint16_t App_SampleAdcChannel(uint8_t ch, uint16_t samples)
{
  uint32_t acc = 0u;

  if (samples == 0u)
  {
    samples = 1u;
  }

  /* ADC circular DMA completes all 3 channels every ~16.2 us; spacing reads by
   * ~25 us ensures every averaged sample comes from a distinct conversion. */
  for (uint16_t i = 0u; i < samples; ++i)
  {
    if (i > 0u)
    {
      App_DelayUsApprox(25u);
    }
    acc += (uint32_t)adc1_val_buf[ch];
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

static bool App_IsWaterLevelLowRaw(void)
{
#if APP_BRINGUP_BYPASS_PROTECTION
  return false;
#else
  return HAL_GPIO_ReadPin(liquidlevel_GPIO_Port, liquidlevel_Pin) == GPIO_PIN_SET;
#endif
}

static void App_ForceOutputsOff(void)
{
  (void)SI5351_ForceDisableAll();
  g_output_group_enabled = 0u;
  g_output_powered_up = 0u;
  g_output_start_tick = 0u;
}

static void App_AbortSweep(void)
{
  if (g_sweep.phase != MIST_SWEEP_IDLE)
  {
    g_sweep.phase = MIST_SWEEP_IDLE;
    App_ForceOutputsOff();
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
    g_sweep.phase = MIST_SWEEP_IDLE;
    App_ForceOutputsOff();
  }

  MistProtocol_RequestAsyncFaultReport();
}

static void App_StartAdcDma(void)
{
#ifndef MIST_HOST_TEST
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_val_buf, 3u) != HAL_OK)
  {
    App_SetFault(MIST_FAULT_MCU_INTERNAL);
    return;
  }

  /* Circular ADC DMA runs at ~61.6 kHz (3 channels / 16.2 us). No HT/TC callbacks
   * are used; masking HT/TC saves ~123,000 empty IRQs/s and eliminates UART jitter. */
  if (hadc1.DMA_Handle != NULL)
  {
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
  }
#endif
}

static void App_EnterStandbyAfterPowerOn(void)
{
  g_mist_device.desired_level = MIST_LEVEL_OFF;
  g_mist_device.running = 0u;
  g_sweep.phase = MIST_SWEEP_IDLE;
  g_last_pwm_window_tick = HAL_GetTick();
  App_ForceOutputsOff();
}

static void App_InitMistHardware(void)
{
  memset(&g_mist_device, 0, sizeof(g_mist_device));
  memset(&g_sweep, 0, sizeof(g_sweep));
  memset(g_track_state, 0, sizeof(g_track_state));

  g_water_low_streak = 0u;
  g_water_ok_streak = 0u;
  g_water_low_latched = 0u;
  g_water_low_report_pending = 0u;
  g_water_low_report_deadline_tick = 0u;
  g_output_group_enabled = 0u;
  g_output_powered_up = 0u;
  g_output_start_tick = 0u;
  g_last_pwm_window_tick = HAL_GetTick();

  g_mist_device.initialized = 1u;
  if (!SI5351_Init())
  {
#ifndef MIST_HOST_TEST
    HAL_Delay(20u);
#endif
    if (!SI5351_Init())
    {
      App_SetFault(MIST_FAULT_MCU_INTERNAL);
    }
  }
}

void MistApp_Init(void)
{
  App_InitMistHardware();
  MistProtocol_Init(&g_mist_protocol_ops);
#ifndef MIST_HOST_TEST
  UART_AppStartReception();
#endif
  App_StartAdcDma();

  if (g_mist_device.fault_code == MIST_FAULT_NONE)
  {
    App_EnterStandbyAfterPowerOn();
  }

  uint32_t now = HAL_GetTick();
  g_last_led_tick = now;
  g_last_protection_tick = now - APP_PROTECTION_PERIOD_MS;
}

static void App_SweepStartChannel(uint8_t ch, uint32_t now_ms)
{
  uint32_t mid_hz = (g_init_track_cfg.f_min_hz + g_init_track_cfg.f_max_hz) / 2u;

  g_sweep.ch = ch;
  g_sweep.freq_hz = g_init_track_cfg.f_min_hz;
  g_sweep.best_freq_hz = 0u;
  g_sweep.best_adc = 0u;

  if (!SI5351_ForceDisableAll() ||
      !SI5351_SetFrequency(mid_hz, ch) ||
      !SI5351_EnableChannel(ch))
  {
    App_SetFault(MIST_FAULT_MCU_INTERNAL);
    return;
  }

  g_sweep.phase = MIST_SWEEP_CH_SETTLE;
  g_sweep.deadline_ms = now_ms + APP_TRACK_CH_SETTLE_MS;
}

static void App_ServiceSweep(void)
{
  uint32_t now = HAL_GetTick();

  if (g_sweep.phase == MIST_SWEEP_IDLE)
  {
    return;
  }

  /* Abort immediately if STOP, OFF, or any fault arrived while sweeping. */
  if ((g_mist_device.running == 0u) ||
      (g_mist_device.fault_code != MIST_FAULT_NONE) ||
      (g_mist_device.desired_level == MIST_LEVEL_OFF))
  {
    App_AbortSweep();
    return;
  }

  if ((int32_t)(now - g_sweep.deadline_ms) < 0)
  {
    return;
  }

  switch (g_sweep.phase)
  {
    case MIST_SWEEP_WARMUP:
      App_SweepStartChannel(0u, now);
      break;

    case MIST_SWEEP_CH_SETTLE:
      g_sweep.freq_hz = g_init_track_cfg.f_min_hz;
      if (!SI5351_SetFrequency(g_sweep.freq_hz, g_sweep.ch))
      {
        App_SetFault(MIST_FAULT_MCU_INTERNAL);
        return;
      }
      g_sweep.phase = MIST_SWEEP_POINT_SETTLE;
      g_sweep.deadline_ms = now + g_init_track_cfg.settle_ms;
      break;

    case MIST_SWEEP_POINT_SETTLE:
    {
      uint16_t adc = App_SampleAdcChannel(g_sweep.ch, g_init_track_cfg.samples);

      /* Tie-break with >= preserves "max and rightmost point" anti-step behavior. */
      if (adc >= g_sweep.best_adc)
      {
        g_sweep.best_adc = adc;
        g_sweep.best_freq_hz = g_sweep.freq_hz;
      }

      uint32_t next_freq = g_sweep.freq_hz + g_init_track_cfg.step_hz;
      if (next_freq <= g_init_track_cfg.f_max_hz)
      {
        g_sweep.freq_hz = next_freq;
        if (!SI5351_SetFrequency(g_sweep.freq_hz, g_sweep.ch))
        {
          App_SetFault(MIST_FAULT_MCU_INTERNAL);
          return;
        }
        g_sweep.deadline_ms = HAL_GetTick() + g_init_track_cfg.settle_ms;
        break;
      }

      /* Current channel sweep finished: commit independent MSx working frequency. */
      uint8_t ch = g_sweep.ch;
      uint32_t f_peak = (g_sweep.best_freq_hz != 0u)
                          ? g_sweep.best_freq_hz
                          : ((g_init_track_cfg.f_min_hz + g_init_track_cfg.f_max_hz) / 2u);
      uint32_t f_work = f_peak + g_init_track_cfg.offset_hz;
      if (f_work < g_init_track_cfg.f_min_hz)
      {
        f_work = g_init_track_cfg.f_min_hz;
      }
      if (f_work > g_init_track_cfg.f_max_hz)
      {
        f_work = g_init_track_cfg.f_max_hz;
      }

      g_track_state[ch].ch = ch;
      g_track_state[ch].f_peak = f_peak;
      g_track_state[ch].a_peak = g_sweep.best_adc;
      g_track_state[ch].f_work = f_work;

      if (!SI5351_SetFrequency(f_work, ch) || !SI5351_DisableChannel(ch))
      {
        App_SetFault(MIST_FAULT_MCU_INTERNAL);
        return;
      }

      if ((ch + 1u) < 3u)
      {
        App_SweepStartChannel((uint8_t)(ch + 1u), HAL_GetTick());
      }
      else
      {
        g_sweep.phase = MIST_SWEEP_IDLE;
        if (!SI5351_ForceDisableAll())
        {
          App_SetFault(MIST_FAULT_MCU_INTERNAL);
          return;
        }
        g_output_group_enabled = 0u;
        g_output_powered_up = 0u;
        g_mist_device.tracking_ready = 1u;

        /* Re-verify safety before energizing all 3 channels simultaneously. */
        if (App_IsWaterLevelLowRaw())
        {
#if !APP_BRINGUP_BYPASS_PROTECTION
          App_EnterLowWaterProtection();
#else
          App_SetFault(MIST_FAULT_LOW_WATER);
#endif
          return;
        }

        if ((g_mist_device.running != 0u) && (g_mist_device.fault_code == MIST_FAULT_NONE))
        {
          App_ApplyOutputs();
        }
      }
      break;
    }

    default:
      g_sweep.phase = MIST_SWEEP_IDLE;
      break;
  }
}

static void App_ApplyOutputs(void)
{
  uint8_t duty_percent = App_GetDutyPercent(g_mist_device.desired_level);
  uint32_t now = HAL_GetTick();

  g_last_pwm_window_tick = now;

  if ((g_mist_device.running == 0u) ||
      (g_mist_device.fault_code != MIST_FAULT_NONE) ||
      (duty_percent == 0u))
  {
    App_ForceOutputsOff();
    return;
  }

  /* Sweep owns Si5351 until tracking completes. */
  if (g_sweep.phase != MIST_SWEEP_IDLE)
  {
    return;
  }

  if (!SI5351_PowerUpAll() || !SI5351_EnableAll())
  {
    App_SetFault(MIST_FAULT_MCU_INTERNAL);
    return;
  }

  g_output_powered_up = 1u;
  g_output_group_enabled = 1u;
  g_output_start_tick = now;
}

#if !APP_BRINGUP_BYPASS_PROTECTION
static void App_EnterLowWaterProtection(void)
{
  if (g_water_low_latched != 0u)
  {
    return;
  }

  g_water_low_latched = 1u;
  g_water_low_report_pending = 0u;
  g_water_low_report_deadline_tick = 0u;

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
  if (g_mist_device.fault_code == MIST_FAULT_LOW_WATER)
  {
    App_SetFault(MIST_FAULT_NONE);
  }
}

static void App_StartLowWaterReportDelay(void)
{
  if (g_water_low_report_pending != 0u)
  {
    return;
  }

  g_water_low_report_pending = 1u;
  g_water_low_report_deadline_tick = HAL_GetTick() + APP_LOW_WATER_REPORT_DELAY_MS;
}

static void App_CancelLowWaterReportDelay(void)
{
  g_water_low_report_pending = 0u;
  g_water_low_report_deadline_tick = 0u;
}

static void App_ServiceProtection(void)
{
  uint32_t now = HAL_GetTick();
  bool water_low;

  if ((uint32_t)(now - g_last_protection_tick) < APP_PROTECTION_PERIOD_MS)
  {
    return;
  }

  g_last_protection_tick = now;
  water_low = App_IsWaterLevelLowRaw();

  if (water_low)
  {
    if (g_water_low_streak < APP_WATER_LEVEL_DEBOUNCE_CNT)
    {
      g_water_low_streak++;
    }
    g_water_ok_streak = 0u;

    if (g_water_low_streak >= APP_WATER_LEVEL_DEBOUNCE_CNT)
    {
      if ((g_mist_device.running != 0u) && (g_water_low_latched == 0u))
      {
        App_StartLowWaterReportDelay();
      }
      else
      {
        App_EnterLowWaterProtection();
      }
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

    if (g_water_ok_streak >= APP_WATER_LEVEL_DEBOUNCE_CNT)
    {
      App_CancelLowWaterReportDelay();
    }
  }

  if ((g_water_low_report_pending != 0u) &&
      ((int32_t)(now - g_water_low_report_deadline_tick) >= 0))
  {
    App_EnterLowWaterProtection();
  }
}
#endif

static void App_ServiceHostTimeout(void)
{
#if APP_HOST_COMMS_TIMEOUT_MS > 0u
  if ((g_mist_device.running == 0u) || !MistProtocol_HasHostActivity())
  {
    return;
  }

  if ((uint32_t)(HAL_GetTick() - MistProtocol_GetLastRxTick()) >= APP_HOST_COMMS_TIMEOUT_MS)
  {
    /* Fail-safe stop if main board goes silent; do not latch permanent fault. */
    (void)App_Stop();
  }
#endif
}

static void App_ServiceOutputPwm(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  uint32_t on_time_ms;
  uint8_t duty_percent = App_GetDutyPercent(g_mist_device.desired_level);

  /* Do not fight with single-channel frequency sweep. */
  if (g_sweep.phase != MIST_SWEEP_IDLE)
  {
    return;
  }

  if ((g_mist_device.running == 0u) ||
      (g_mist_device.fault_code != MIST_FAULT_NONE) ||
      (duty_percent == 0u))
  {
    if ((g_output_group_enabled != 0u) || (g_output_powered_up != 0u))
    {
      App_ForceOutputsOff();
    }
    g_last_pwm_window_tick = now;
    return;
  }

  if (g_output_powered_up == 0u)
  {
    if (!SI5351_PowerUpAll())
    {
      App_SetFault(MIST_FAULT_MCU_INTERNAL);
      return;
    }
    g_output_powered_up = 1u;
  }

  if ((duty_percent >= 100u) ||
      ((uint32_t)(now - g_output_start_tick) < APP_OUTPUT_STARTUP_BOOST_MS))
  {
    if (g_output_group_enabled == 0u)
    {
      if (!SI5351_EnableAll())
      {
        App_SetFault(MIST_FAULT_MCU_INTERNAL);
        return;
      }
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

  /* Fast 1-register OEN toggle (~0.25 ms vs ~2.5 ms previously) for crisp 20 ms PWM. */
  if (elapsed < on_time_ms)
  {
    if (g_output_group_enabled == 0u)
    {
      if (!SI5351_EnableAll())
      {
        App_SetFault(MIST_FAULT_MCU_INTERNAL);
        return;
      }
      g_output_group_enabled = 1u;
    }
  }
  else if (g_output_group_enabled != 0u)
  {
    if (!SI5351_DisableAll())
    {
      App_SetFault(MIST_FAULT_MCU_INTERNAL);
      return;
    }
    g_output_group_enabled = 0u;
  }
}

static void App_ServiceStatusLed(void)
{
#ifndef MIST_HOST_TEST
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - g_last_led_tick) < APP_LED_BLINK_PERIOD_MS)
  {
    return;
  }

  g_last_led_tick = now;
  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
#endif
}

void MistApp_RunTasks(void)
{
#if !APP_BRINGUP_BYPASS_PROTECTION
  App_ServiceProtection();
#endif
  MistProtocol_Process();
  App_ServiceHostTimeout();
  App_ServiceSweep();
  App_ServiceOutputPwm();
  App_ServiceStatusLed();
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
    App_AbortSweep();
    App_ForceOutputsOff();
    return MIST_ERR_OK;
  }

  if ((g_mist_device.running != 0u) && (g_sweep.phase == MIST_SWEEP_IDLE))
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

  if (App_IsWaterLevelLowRaw())
  {
    return MIST_ERR_SAFETY_LOCKED;
  }

  if (g_mist_device.desired_level == MIST_LEVEL_OFF)
  {
    return MIST_ERR_INVALID_LEVEL;
  }

  /* Idempotent if already sweeping or actively outputting. */
  if (g_mist_device.running != 0u)
  {
    return MIST_ERR_OK;
  }

  if (!SI5351_ForceDisableAll())
  {
    App_SetFault(MIST_FAULT_MCU_INTERNAL);
    return MIST_ERR_INTERNAL_ERROR;
  }

  g_output_group_enabled = 0u;
  g_output_powered_up = 0u;
  g_mist_device.tracking_ready = 0u;
  g_mist_device.running = 1u;

  /* Kick off non-blocking sweep; ACK returns in < 2 ms and STOP can abort anytime. */
  g_sweep.phase = MIST_SWEEP_WARMUP;
  g_sweep.ch = 0u;
  g_sweep.deadline_ms = HAL_GetTick() + APP_TRACK_ADC_WARMUP_MS;
  return MIST_ERR_OK;
}

static uint8_t App_Stop(void)
{
  g_mist_device.running = 0u;
  g_sweep.phase = MIST_SWEEP_IDLE;
  App_ForceOutputsOff();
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
