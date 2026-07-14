#include "si5351.h"
/* Si5351 7-bit 地址 */
#define SI5351_ADDR7           0x60

/* 选择你工程中实际用的 I2C 句柄名（CubeMX 生成的） */
#ifndef SI5351_I2C_HANDLE
#define SI5351_I2C_HANDLE      hi2c2        // <— 如果你用的是 I2C1，这里改成 hi2c1
#endif

/* 由 main.c 实际提供；这里只声明，便于本文件直接使用 */
extern I2C_HandleTypeDef SI5351_I2C_HANDLE;

/* 写单个寄存器（硬件 I2C 版） */
bool Single_WriteI2C(uint8_t Slave_Address, uint8_t REG_Address, uint8_t REG_data)
{
    /* 兼容你传 8bit 地址(0xC0) 或 7bit<<1(0xC0) 的写法：HAL 也用“左移一位后的地址” */
    HAL_StatusTypeDef s = HAL_I2C_Mem_Write(&SI5351_I2C_HANDLE,
                                            Slave_Address,              // 你原来传 0xC0 就直接用
                                            REG_Address,
                                            I2C_MEMADD_SIZE_8BIT,
                                            &REG_data, 1, HAL_MAX_DELAY);
    return (s == HAL_OK) ? 1 : 0;
}

/* 读单个寄存器（硬件 I2C 版）
   返回寄存器的值；若失败，返回 0xFF（你原函数签名是 u8，不好返回布尔错误码）
*/
uint8_t Single_ReadI2C(uint8_t Slave_Address, uint8_t REG_Address)
{
    uint8_t val = 0xFF;
    HAL_StatusTypeDef s = HAL_I2C_Mem_Read(&SI5351_I2C_HANDLE,
                                           Slave_Address,               // 读也只需一次 Mem_Read
                                           REG_Address,
                                           I2C_MEMADD_SIZE_8BIT,
                                           &val, 1, HAL_MAX_DELAY);
    if (s != HAL_OK) {
        return 0xFF;  // 失败返回 0xFF（如需区分，可自行改为带错误码的版本）
    }
    return val;
}

/* 写寄存器（固定用 Si5351 地址），与你原型保持一致 */
uint8_t i2cSendRegister(uint8_t reg, uint8_t data)
{
    /* 这里直接使用 7-bit 地址左移后的格式（0x60<<1 = 0xC0） */
    HAL_StatusTypeDef s = HAL_I2C_Mem_Write(&SI5351_I2C_HANDLE,
                                            (SI5351_ADDR7 << 1),
                                            reg,
                                            I2C_MEMADD_SIZE_8BIT,
                                            &data, 1, HAL_MAX_DELAY);
    return (s == HAL_OK) ? 0 : 1;
}



void setupPLL(uint8_t pll, uint8_t mult, uint32_t num, uint32_t denom)
{
  uint32_t P1;					// PLL config register P1
  uint32_t P2;					// PLL config register P2
  uint32_t P3;					// PLL config register P3

  P1 = (uint32_t)(128 * ((float)num / (float)denom));
  P1 = (uint32_t)(128 * (uint32_t)(mult) + P1 - 512);
  P2 = (uint32_t)(128 * ((float)num / (float)denom));
  P2 = (uint32_t)(128 * num - denom * P2);
  P3 = denom;

  i2cSendRegister(pll + 0, (P3 & 0x0000FF00) >> 8);
  i2cSendRegister(pll + 1, (P3 & 0x000000FF));
  i2cSendRegister(pll + 2, (P1 & 0x00030000) >> 16);
  i2cSendRegister(pll + 3, (P1 & 0x0000FF00) >> 8);
  i2cSendRegister(pll + 4, (P1 & 0x000000FF));
  i2cSendRegister(pll + 5, ((P3 & 0x000F0000) >> 12) | ((P2 & 0x000F0000) >> 16));
  i2cSendRegister(pll + 6, (P2 & 0x0000FF00) >> 8);
  i2cSendRegister(pll + 7, (P2 & 0x000000FF));
}


void setupMultisynth(uint8_t synth,uint32_t divider,uint8_t rDiv)
{
  uint32_t P1;					// Synth config register P1
  uint32_t P2;					// Synth config register P2
  uint32_t P3;					// Synth config register P3

  P1 = 128 * divider - 512;
  P2 = 0;							// P2 = 0, P3 = 1 forces an integer value for the divider
  P3 = 1;

  i2cSendRegister(synth + 0,   (P3 & 0x0000FF00) >> 8);
  i2cSendRegister(synth + 1,   (P3 & 0x000000FF));
  i2cSendRegister(synth + 2,   ((P1 & 0x00030000) >> 16) | rDiv);
  i2cSendRegister(synth + 3,   (P1 & 0x0000FF00) >> 8);
  i2cSendRegister(synth + 4,   (P1 & 0x000000FF));
  i2cSendRegister(synth + 5,   ((P3 & 0x000F0000) >> 12) | ((P2 & 0x000F0000) >> 16));
  i2cSendRegister(synth + 6,   (P2 & 0x0000FF00) >> 8);
  i2cSendRegister(synth + 7,   (P2 & 0x000000FF));
}


void si5351aSetFrequency(uint32_t frequency , u8 Chanal )
{
  uint32_t freq_temp;
  uint32_t pllFreq;
  uint32_t xtalFreq = XTAL_FREQ;// Crystal frequency
  uint32_t l;
  float f;
  uint8_t mult;
  uint32_t num;
  uint32_t denom;
  uint32_t divider;
	
  freq_temp = frequency * 1;   //分频系数
  divider = 900000000 / freq_temp;// Calculate the division ratio. 900,000,000 is the maximum internal 
                                                                  // PLL frequency: 900MHz
  if (divider % 2) divider--;		// Ensure an even integer division ratio

  pllFreq = divider * freq_temp;	// Calculate the pllFrequency: the divider * desired output frequency
	
  mult = pllFreq / xtalFreq;		// Determine the multiplier to get to the required pllFrequency  36 0 0
  l = pllFreq % xtalFreq;			// It has three parts:
  f = l;							// mult is an integer that must be in the range 15..90
  f *= 1048575;					// num and denom are the fractional parts, the numerator and denominator
  f /= xtalFreq;					// each is 20 bits (range 0..1048575)
  num = f;						// the actual multiplier is  mult + num / denom
  denom = 1048575;				// For simplicity we set the denominator to the maximum 1048575
  // Set up PLL A with the calculated multiplication ratio
  setupPLL(SI_SYNTH_PLL_A, mult, num, denom);
                                                           // Set up MultiSynth divider 0, with the calculated divider. 
                                                                  // The final R division stage can divide by a power of two, from 1..128. 
                                                                  // reprented by constants SI_R_DIV1 to SI_R_DIV128 (see si5351a.h header file)
                                                                  // If you want to output frequencies below 1MHz, you have to use the 
                                                                  // final R division stage
  if( Chanal == 0 ){
		setupMultisynth(SI_SYNTH_MS_0,divider,SI_R_DIV_1);		//设置分频后，设置频率的系数也需要更改
                                                                  // Reset the PLL. This causes a glitch in the output. For small changes to 
                                                                  // the parameters, you don't need to reset the PLL, and there is no glitch
		i2cSendRegister(SI_PLL_RESET,0xAC);	
                                                                  // Finally switch on the CLK0 output (0x4F)
                                                                  // and set the MultiSynth0 input to be PLL A
		i2cSendRegister(SI_CLK0_CONTROL, 0x4F|SI_CLK_SRC_PLL_A);
	}
	else if ( Chanal == 1 ){
		setupMultisynth(SI_SYNTH_MS_1,divider,SI_R_DIV_1);
		i2cSendRegister(SI_PLL_RESET,0xAC);	
		i2cSendRegister(SI_CLK1_CONTROL, 0x4F|SI_CLK_SRC_PLL_A);
	}
		else if ( Chanal == 2 ){
		setupMultisynth(SI_SYNTH_MS_2,divider,SI_R_DIV_1);
		i2cSendRegister(SI_PLL_RESET,0xAC);	
		i2cSendRegister(SI_CLK2_CONTROL, 0x4F|SI_CLK_SRC_PLL_A);
		}
}

void SI5351_SetFreq_Clk0(uint32_t frequency)
{
	uint32_t freq_temp;
	uint8_t div_factor, R_diV;
	uint32_t pllFreq;
	uint32_t xtalFreq = XTAL_FREQ;// Crystal frequency
	uint32_t l;
	float f;
	uint8_t mult;
	uint32_t num;
	uint32_t denom;
	uint32_t divider;

	if(frequency < 500000)
	{
		div_factor = 64;
		R_diV = SI_R_DIV_64;
	}else{
		div_factor = 1;
		R_diV = SI_R_DIV_1;
	}
	
	freq_temp = frequency * div_factor;  //fout * R
	divider = 900000000 / freq_temp;// OMD = 900M /（fout * R）
																  
	if (divider % 2) divider--;		// VCO = 600M - 900M, 取偶，整数模式
	pllFreq = divider * freq_temp;	// VCO = OMD * fout * R

	mult = pllFreq / xtalFreq;		// 取整数a，VCO = fref * （a + b/c）
	l = pllFreq % xtalFreq;			// 取小数：b/c
	f = l;							
	f *= 1048575;					// b放大
	f /= xtalFreq;					// 获取b
	num = f;						 
	denom = 1048575;				
	setupPLL(SI_SYNTH_PLL_A, mult, num, denom);
	
	setupMultisynth(SI_SYNTH_MS_0,divider,R_diV);
	i2cSendRegister(SI_PLL_RESET,0xA0);	
	i2cSendRegister(SI_CLK1_CONTROL, 0x4F|SI_CLK_SRC_PLL_A);
}

/* 仅打开指定通道（保持其它通道不变）
   注意：Reg3 的 bit0/1/2 分别对应 CLK0/1/2，位=0 打开，位=1 关闭 */
void SI5351_EnableChannel(uint8_t ch)
{
    if (ch > 2) return;
    /* 读当前输出掩码 */
    uint8_t mask = Single_ReadI2C((SI5351_ADDR7<<1), SI_OUTPUT_ENABLE);
    /* 清除对应位 = 使能该通道 */
    mask &= (uint8_t)~(1u << ch);
    i2cSendRegister(SI_OUTPUT_ENABLE, mask);
}

/* 仅关闭指定通道（保持其它通道不变） */
void SI5351_DisableChannel(uint8_t ch)
{
    if (ch > 2) return;
    uint8_t mask = Single_ReadI2C((SI5351_ADDR7<<1), SI_OUTPUT_ENABLE);
    /* 置位对应位 = 关闭该通道 */
    mask |= (uint8_t)(1u << ch);
    i2cSendRegister(SI_OUTPUT_ENABLE, mask);
}

/* 三路全开：bit2..bit0 全清零，其它高位保持 1 */
void SI5351_EnableAll(void)
{
    /* 0xF8 = 1111 1000b → CLK2/1/0 全开 */
    i2cSendRegister(SI_OUTPUT_ENABLE, 0xF8);
}

/* 三路全关：bit2..bit0 全置 1 */
void SI5351_DisableAll(void)
{
    i2cSendRegister(SI_OUTPUT_ENABLE, 0xFF);
}
