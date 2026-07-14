#ifndef __SI5351_H__
#define __SI5351_H__

// 按芯片改其中一个头
#include "stm32g0xx_hal.h"   // 或: #include "stm32f1xx_hal.h"

#include <stdint.h>
#include <stdbool.h>

/* 兼容你源文件里用到的别名类型 */

#ifndef TRUE
#define TRUE  1
#define FALSE 0
#endif

/* ===== 基本常量 ===== */
#ifndef XTAL_FREQ
#define XTAL_FREQ              (25000000UL)   // 你的 25 MHz 晶体
#endif

#define SI5351_ADDR7           0x60           // 7-bit I2C 地址

/* ===== 寄存器地址（与你代码一致） ===== */
#define SI_OEB_PIN_ENABLE      9
#define SI_OUTPUT_ENABLE       3
#define SI_PLL_SRC             15
#define SI_XTAL_LOAD_CAP       183
#define SI_DEV_STATUS          0
#define SI_INT_STATUS          1

#define SI_CLK0_CONTROL        16
#define SI_CLK1_CONTROL        17
#define SI_CLK2_CONTROL        18

#define SI_SYNTH_PLL_A         26             // 26..33
#define SI_SYNTH_PLL_B         34             // 34..41
#define SI_SYNTH_MS_0          42             // 42..49
#define SI_SYNTH_MS_1          50             // 50..57
#define SI_SYNTH_MS_2          58             // 58..65

#define SI_PLL_RESET           177

/* R 分频编码（写在 MS 的第3字节 bit6..4） */
#define SI_R_DIV_1             (0u<<4)
#define SI_R_DIV_2             (1u<<4)
#define SI_R_DIV_4             (2u<<4)
#define SI_R_DIV_8             (3u<<4)
#define SI_R_DIV_16            (4u<<4)
#define SI_R_DIV_32            (5u<<4)
#define SI_R_DIV_64            (6u<<4)
#define SI_R_DIV_128           (7u<<4)

/* 时钟源选择位（和你代码匹配：0=PLLA，1=PLLB） */
#define SI_CLK_SRC_PLL_A       (0u<<5)
#define SI_CLK_SRC_PLL_B       (1u<<5)

/* ===== 供硬件I2C改造所需的对外句柄与函数声明 ===== */
extern I2C_HandleTypeDef SI5351_I2C_HANDLE;   // 在 main.c 里绑定到 hi2c1/hi2c2

/* 这三个函数名保持不变（你原代码会调用），内部已改为 HAL 硬件I2C实现 */
bool    Single_WriteI2C(uint8_t Slave_Address, uint8_t REG_Address, uint8_t REG_data);
uint8_t Single_ReadI2C (uint8_t Slave_Address, uint8_t REG_Address);
uint8_t i2cSendRegister(uint8_t reg, uint8_t data);
void SI5351_SetFreq_Clk0(uint32_t frequency);
void si5351aSetFrequency(uint32_t frequency , u8 Chanal );

void SI5351_EnableChannel(uint8_t ch);   // ch=0/1/2
void SI5351_DisableChannel(uint8_t ch);  // ch=0/1/2
void SI5351_EnableAll(void);
void SI5351_DisableAll(void);

#endif /* __SI5351A_H__ */

