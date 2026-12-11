#ifndef __SI5351_H__
#define __SI5351_H__

#include <stdbool.h>
#include <stdint.h>

#ifndef MIST_HOST_TEST
#include "stm32g0xx_hal.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifndef TRUE
#define TRUE  1
#define FALSE 0
#endif

/* 25 MHz crystal, fixed 900 MHz integer PLL A (36 * 25 MHz) shared cleanly across CLK0/1/2. */
#ifndef XTAL_FREQ
#define XTAL_FREQ              (25000000UL)
#endif

#define SI5351_PLL_A_MULT      36u
#define SI5351_PLL_A_FREQ_HZ   (XTAL_FREQ * SI5351_PLL_A_MULT)
#define SI5351_ADDR7           0x60u
#define SI5351_I2C_TIMEOUT_MS  10u

/* Si5351 register addresses (AN619). */
#define SI_DEV_STATUS          0u
#define SI_INT_STATUS          1u
#define SI_OUTPUT_ENABLE       3u
#define SI_OEB_PIN_ENABLE      9u
#define SI_PLL_SRC             15u
#define SI_CLK0_CONTROL        16u
#define SI_CLK1_CONTROL        17u
#define SI_CLK2_CONTROL        18u
#define SI_SYNTH_PLL_A         26u
#define SI_SYNTH_PLL_B         34u
#define SI_SYNTH_MS_0          42u
#define SI_SYNTH_MS_1          50u
#define SI_SYNTH_MS_2          58u
#define SI_PLL_RESET           177u
#define SI_XTAL_LOAD_CAP       183u

/* Output R divider field (MS byte 2 bits[6:4]). */
#define SI_R_DIV_1             (0u << 4)
#define SI_R_DIV_2             (1u << 4)
#define SI_R_DIV_4             (2u << 4)
#define SI_R_DIV_8             (3u << 4)
#define SI_R_DIV_16            (4u << 4)
#define SI_R_DIV_32            (5u << 4)
#define SI_R_DIV_64            (6u << 4)
#define SI_R_DIV_128           (7u << 4)

/* CLKx_CONTROL bits (AN619 Table 14). */
#define SI_CLK_PDN             0x80u
#define SI_CLK_MS_INT          0x40u
#define SI_CLK_SRC_PLL_A       (0u << 5)
#define SI_CLK_SRC_PLL_B       (1u << 5)
#define SI_CLK_DRIVE_8MA       0x0Fu /* Powered up, fractional MS, PLLA, MSx source, 8 mA */

/* Pure math helper for 8-byte MultiSynth register packing (host-testable). */
bool SI5351_PackMultiSynthRegs(uint32_t frequency_hz,
                               uint8_t regs_out[8],
                               uint8_t *clk_ctrl_out);

#ifndef MIST_HOST_TEST
extern I2C_HandleTypeDef hi2c2;

bool SI5351_Init(void);
bool SI5351_SetFrequency(uint32_t frequency_hz, uint8_t ch);
void si5351aSetFrequency(uint32_t frequency, uint8_t ch);

bool SI5351_PowerUpAll(void);
bool SI5351_EnableChannel(uint8_t ch);
bool SI5351_DisableChannel(uint8_t ch);
bool SI5351_EnableAll(void);
bool SI5351_DisableAll(void);
bool SI5351_ForceDisableAll(void);
uint32_t SI5351_GetI2cErrorCount(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __SI5351_H__ */
