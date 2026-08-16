/*************  技术支持与购买说明    **************
产品主页：http://twen51.com
淘宝搜索：天问51，可购买。
技术支持QQ群二：915765308
******************************************/

#ifndef _PWM_H_
#define _PWM_H_

#include "GPIO.h"

#ifndef PWM_DUTY_MAX
#define PWM_DUTY_MAX  1000
#endif

#define PWMA_CCMR1_ADDR  0x7efec8	//CCMR2_ADDR = CCMR1_ADDR + 1
#define PWMA_CCR1_ADDR   0x7efed5 	//CCR2_ADDR = CCR1_ADDR + 2
#define PWMA_CCER1_ADDR  0x7efecc 	//CCER2_ADDR = CCER1_ADDR + 1

#define PWMB_CCMR1_ADDR  0x7efee8 	//CCMR2_ADDR = CCMR1_ADDR + 1
#define PWMB_CCR1_ADDR   0x7efef5	//CCR2_ADDR = CCR1_ADDR + 2
#define	PWMB_CCER1_ADDR  0x7efeec	//CCER2_ADDR = CCER1_ADDR + 1

#define  HSPWMA_CFG   (*(unsigned char volatile far *)0x7EFBF0)
#define  HSPWMA_ADR   (*(unsigned char volatile far *)0x7EFBF1)
#define  HSPWMA_DAT   (*(unsigned char volatile far *)0x7EFBF2)

#define  HSPWMB_CFG   (*(unsigned char volatile far *)0x7EFBF4)
#define  HSPWMB_ADR   (*(unsigned char volatile far *)0x7EFBF5)
#define  HSPWMB_DAT   (*(unsigned char volatile far *)0x7EFBF6)

typedef enum
{
	PWM1P_P10 = 0x00, PWM1N_P11,
	PWM1P_P20, PWM1N_P21,
	PWM1P_P60, PWM1N_P61,

	PWM2P_P12 = 0x10, PWM2N_P13,
	PWM2P_P22, PWM2N_P23,
	PWM2P_P62, PWM2N_P63,

	PWM3P_P14 = 0x20, PWM3N_P15,
	PWM3P_P24, PWM3N_P25,
	PWM3P_P64, PWM3N_P65,

	PWM4P_P16 = 0x30, PWM4N_P17,
	PWM4P_P26, PWM4N_P27,
	PWM4P_P66, PWM4N_P67,
	PWM4P_P34, PWM4N_P33,

	PWM5_P20 = 0x40,
	PWM5_P17,
	PWM5_P00,
	PWM5_P74,

	PWM6_P21 = 0x50,
	PWM6_P54,
	PWM6_P01,
	PWM6_P75,

	PWM7_P22 = 0x60,
	PWM7_P33,
	PWM7_P02,
	PWM7_P76,

	PWM8_P23 = 0x70,
	PWM8_P34,
	PWM8_P03,
	PWM8_P77,
}PWM_CH;

//========================================================================
// 描述: PWM_gpio配置.
// 参数: pwmch,PWM通道.
// 返回: none.
//========================================================================
void pwm_set_gpio(PWM_CH pwmch)
{
	switch (pwmch)
	{
		case PWM1P_P10:
		{
			pinMode(P10, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x01; //端口电平转换速度控制
#endif
			break;
		}
		case PWM1N_P11:
		{
			pinMode(P11, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x02; //端口电平转换速度控制
#endif
			break;
		}
		case PWM1P_P20:
		{
			pinMode(P20, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x01; //端口电平转换速度控制
#endif
			break;
		}
		case PWM1N_P21:
		{
			pinMode(P21, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x02; //端口电平转换速度控制
#endif
			break;
		}
		case PWM1P_P60:
		{
			pinMode(P60, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x01; //端口电平转换速度控制
#endif
			break;
		}
		case PWM1N_P61:
		{
			pinMode(P61, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x02; //端口电平转换速度控制
#endif
			break;
		}
		case PWM2P_P12:
		{
			pinMode(P12, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x04; //端口电平转换速度控制
#endif
			break;
		}
		case PWM2N_P13:
		{
			pinMode(P13, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM2P_P22:
		{
			pinMode(P22, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x04; //端口电平转换速度控制
#endif
			break;
		}
		case PWM2N_P23:
		{
			pinMode(P23, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM2P_P62:
		{
			pinMode(P62, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x04; //端口电平转换速度控制
#endif
			break;
		}
		case PWM2N_P63:
		{
			pinMode(P63, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM3P_P14:
		{
			pinMode(P14, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM3N_P15:
		{
			pinMode(P15, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x20; //端口电平转换速度控制
#endif
			break;
		}
		case PWM3P_P24:
		{
			pinMode(P24, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM3N_P25:
		{
			pinMode(P25, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x20; //端口电平转换速度控制
#endif
			break;
		}
		case PWM3P_P64:
		{
			pinMode(P64, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM3N_P65:
		{
			pinMode(P65, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x20; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4P_P16:
		{
			pinMode(P16, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x40; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4N_P17:
		{
			pinMode(P17, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x80; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4P_P26:
		{
			pinMode(P26, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x40; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4N_P27:
		{
			pinMode(P27, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x80; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4P_P66:
		{
			pinMode(P66, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x40; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4N_P67:
		{
			pinMode(P67, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x80; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4P_P34:
		{
			pinMode(P34, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P3SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM4N_P33:
		{
			pinMode(P33, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P3SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM5_P20:
		{
			pinMode(P20, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x01; //端口电平转换速度控制
#endif
			break;
		}
		case PWM5_P17:
		{
			pinMode(P17, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P1SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM5_P00:
		{
			pinMode(P00, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P0SR &= ~0x00; //端口电平转换速度控制
#endif
			break;
		}
		case PWM5_P74:
		{
			pinMode(P74, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P7SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM6_P21:
		{
			pinMode(P21, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x02; //端口电平转换速度控制
#endif
			break;
		}
		case PWM6_P54:
		{
			pinMode(P54, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P5SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM6_P01:
		{
			pinMode(P01, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P0SR &= ~0x02; //端口电平转换速度控制
#endif
			break;
		}
		case PWM6_P75:
		{
			pinMode(P75, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P7SR &= ~0x20; //端口电平转换速度控制
#endif
			break;
		}
		case PWM7_P22:
		{
			pinMode(P22, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x04; //端口电平转换速度控制
#endif
			break;
		}
		case PWM7_P33:
		{
			pinMode(P33, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P3SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM7_P02:
		{
			pinMode(P02, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P0SR &= ~0x04; //端口电平转换速度控制
#endif
			break;
		}
		case PWM7_P76:
		{
			pinMode(P76, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P6SR &= ~0x40; //端口电平转换速度控制
#endif
			break;
		}
		case PWM8_P23:
		{
			pinMode(P23, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P2SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM8_P34:
		{
			pinMode(P34, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P3SR &= ~0x10; //端口电平转换速度控制
#endif
			break;
		}
		case PWM8_P03:
		{
			pinMode(P03, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P0SR &= ~0x08; //端口电平转换速度控制
#endif
			break;
		}
		case PWM8_P77:
		{
			pinMode(P77, GPIO_PP);
#if defined (PLL_144M) || defined (PLL_96M)
			P7SR &= ~0x80; //端口电平转换速度控制
#endif
			break;
		}
	}
}

//========================================================================
// 描述: 写数据到高级PWMA特殊功能寄存器.
// 参数: addr,特殊功能寄存器地址;dat:数据.
// 返回: none.
//========================================================================
void HSPWMA_Write(char addr,char dat)
{
	while(HSPWMA_ADR&0x80);	//处于忙状态则等待
	HSPWMA_DAT = dat; //写数据到特殊功能寄存器
	HSPWMA_ADR = addr&0x7f; //写特殊功能寄存器地址
}

//========================================================================
// 描述: 从高级PWMA特殊功能寄存器读数据.
// 参数: addr,特殊功能寄存器地址.
// 返回: 读到的数据.
//========================================================================
char HSPWMA_Read(char addr)
{
	char dat;
	while(HSPWMA_ADR&0x80);
	HSPWMA_ADR = addr|0x80;
	while(HSPWMA_ADR&0x80);
	dat = HSPWMA_DAT;
	return dat;
}

//========================================================================
// 描述: 写数据到高级PWMB特殊功能寄存器.
// 参数: addr,特殊功能寄存器地址;dat:数据.
// 返回: none.
//========================================================================
void HSPWMB_Write(char addr,char dat)
{
	while(HSPWMB_ADR&0x80);
	HSPWMB_DAT=dat;
	HSPWMB_ADR=addr&0x7f;
}

//========================================================================
// 描述: 从高级PWMB特殊功能寄存器读数据.
// 参数: addr,特殊功能寄存器地址.
// 返回: 读到的数据.
//========================================================================
char HSPWMB_Read(char addr)
{
	char dat;
	while(HSPWMB_ADR&0x80);
	HSPWMB_ADR = addr|0x80;
	while(HSPWMB_ADR&0x80);
	dat = HSPWMB_DAT;
	return dat;
}

//========================================================================
// 描述: PWM初始化.
// 参数: pwmch,PWM通道;freq:PWM频率;duty:PWM占空比.
// 返回: none.
//========================================================================
void pwm_init(PWM_CH pwmch, uint32 freq, uint16 duty)
{
	uint16 match_temp;
	uint16 period_temp;
	uint16 freq_div = 0;
	char temp;

	P_SW2 |= 0x80;
	HSCKDIV = 0x00; //高速时钟分频寄存器
	
	//GPIO端口配置
	pwm_set_gpio(pwmch);
#if defined (PLL_144M)
	freq_div = ((uint32)(144000000 / freq)) >> 16;				//分频
	period_temp = (144000000 / freq) / (freq_div + 1) - 1;		//周期时间
#elif defined (PLL_96M)
	freq_div = ((uint32)(96000000 / freq)) >> 16;				//分频
	period_temp = (96000000 / freq) / (freq_div + 1) - 1;		//周期时间
#else
	freq_div = ((uint32)(sys_clk / freq)) >> 16;				//分频
	period_temp = (sys_clk / freq) / (freq_div + 1) - 1;		//周期时间
#endif

	match_temp = period_temp * ((float)duty / PWM_DUTY_MAX);	//占空比

#if defined (PLL_144M) || defined (PLL_96M)
	if (PWM5_P20 <= pwmch)				//PWM5-8
	{
		HSPWMB_CFG = 0x03; //使能异步控制模式
		//使能输出
		temp = HSPWMB_Read((char)&PWMB_ENO);
	  	temp |= (1 << ((2 * ((pwmch >> 4) - 4))));
	  	HSPWMB_Write((char)&PWMB_ENO,temp);
		//输出脚选择
		PWMB_PS |= ((pwmch & 0x03) << ((2 * ((pwmch >> 4) - 4))));		
		//配置通道输出使能和极性	
		PWMB_PS |= ((pwmch & 0x03) << ((2 * ((pwmch >> 4) - 4))));		
    	temp = HSPWMB_Read((char)&(*(unsigned char volatile far*)(PWMB_CCER1_ADDR + (((pwmch >> 4) - 4) >> 1))));
    	temp |= (1 << (((pwmch >> 4) & 0x01) * 4));
    	HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCER1_ADDR + (((pwmch >> 4) - 4) >> 1))),temp);
		//通道模式配置
		temp=HSPWMB_Read((char)&(*(unsigned char volatile far*)(PWMB_CCMR1_ADDR + ((pwmch >> 4) - 4))));
		temp|= 0x06 << 4;
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCMR1_ADDR + ((pwmch >> 4) - 4))),temp);
		temp=HSPWMB_Read((char)&(*(unsigned char volatile far*)(PWMB_CCMR1_ADDR + ((pwmch >> 4) - 4))));
		temp|= 1 << 3;
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCMR1_ADDR + ((pwmch >> 4) - 4))),temp); //PWM模式2		

		//设置周期时间（高字节先写入）
		HSPWMB_Write((char)&PWMB_ARRH,period_temp >> 8);
		HSPWMB_Write((char)&PWMB_ARRL,period_temp);	

		//PWM预分频（高字节先写入）
		HSPWMB_Write((char)&PWMB_PSCRH,freq_div >> 8);
		HSPWMB_Write((char)&PWMB_PSCRL,freq_div);

		//设置占空比（高字节先写入）
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4))),match_temp >> 8);	
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4) + 1)),match_temp);		

		//使能主输出,PWM开始计时
		HSPWMB_Write((char)&PWMB_BKR,0x80);	
		HSPWMB_Write((char)&PWMB_CR1,0x01);
	}
	else
	{
		HSPWMA_CFG=0x03;	//使能异步控制模式
		//使能输出
		temp=HSPWMA_Read((char)&PWMA_ENO);
		temp|=(1 << (pwmch & 0x01)) << ((pwmch >> 4) * 2);
		HSPWMA_Write((char)&PWMA_ENO,temp);
		//输出脚选择
		PWMA_PS |= ((pwmch & 0x07) >> 1) << ((pwmch >> 4) * 2);   
		//配置通道输出使能和极性	
		temp=HSPWMA_Read((char)&(*(unsigned char volatile far*)(PWMA_CCER1_ADDR + (pwmch >> 5))));
		temp|= (1 << ((pwmch & 0x01) * 2 + ((pwmch >> 4) & 0x01) * 0x04));
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCER1_ADDR + (pwmch >> 5))),temp);
		//通道模式配置
		temp=HSPWMA_Read((char)&(*(unsigned char volatile far*)(PWMA_CCMR1_ADDR + (pwmch >> 4))));
		temp|= 0x06 << 4;
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCMR1_ADDR + (pwmch >> 4))),temp);
		temp=HSPWMA_Read((char)&(*(unsigned char volatile far*)(PWMA_CCMR1_ADDR + (pwmch >> 4))));
		temp|= 1 << 3;
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCMR1_ADDR + (pwmch >> 4))),temp); //PWM模式2

		//设置周期时间（高字节先写入）
		HSPWMA_Write((char)&PWMA_ARRH,period_temp >> 8);
		HSPWMA_Write((char)&PWMA_ARRL,period_temp);	

		//PWM预分频（高字节先写入）
		HSPWMA_Write((char)&PWMA_PSCRH,freq_div >> 8);
		HSPWMA_Write((char)&PWMA_PSCRL,freq_div);

		//设置占空比（高字节先写入）
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4))),match_temp >> 8);
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4) + 1)),match_temp);	

		//使能主输出,PWM开始计时
		HSPWMA_Write((char)&PWMA_BKR,0X80);
		HSPWMA_Write((char)&PWMA_CR1,0X01);		
	}
#else
	if (PWM5_P20 <= pwmch)				//PWM5-8
	{
		//使能输出
		PWMB_ENO |= (1 << ((2 * ((pwmch >> 4) - 4))));	
		//输出脚选择				
		PWMB_PS |= ((pwmch & 0x03) << ((2 * ((pwmch >> 4) - 4))));		
		// 配置通道输出使能和极性	
		(*(unsigned char volatile far*)(PWMB_CCER1_ADDR + (((pwmch >> 4) - 4) >> 1))) |= (1 << (((pwmch >> 4) & 0x01) * 4));
		//通道模式配置
		(*(unsigned char volatile far*)(PWMB_CCMR1_ADDR + ((pwmch >> 4) - 4))) |= 0x06 << 4;	//
		(*(unsigned char volatile far*)(PWMB_CCMR1_ADDR + ((pwmch >> 4) - 4))) |= 1 << 3;		//PWM模式2

		//设置周期时间（高字节先写入）
		PWMB_ARRH = period_temp >> 8;
		PWMB_ARRL = period_temp;

		//PWM预分频（高字节先写入）
		PWMB_PSCRH = freq_div >> 8;
		PWMB_PSCRL = freq_div;

		//设置占空比（高字节先写入）
		(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4))) = match_temp >> 8;
		(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4) + 1)) = match_temp;

		//使能主输出,PWM开始计时
		PWMB_BKR = 0x80; 
		PWMB_CR1 = 0x01;
	}
	else
	{
		//使能输出	
		PWMA_ENO |= (1 << (pwmch & 0x01)) << ((pwmch >> 4) * 2);
		//输出脚选择	
		PWMA_PS |= ((pwmch & 0x07) >> 1) << ((pwmch >> 4) * 2);    
		// 配置通道输出使能和极性
		(*(unsigned char volatile far*)(PWMA_CCER1_ADDR + (pwmch >> 5))) |= (1 << ((pwmch & 0x01) * 2 + ((pwmch >> 4) & 0x01) * 0x04));
		(*(unsigned char volatile far*)(PWMA_CCMR1_ADDR + (pwmch >> 4))) |= 0x06 << 4;	
		(*(unsigned char volatile far*)(PWMA_CCMR1_ADDR + (pwmch >> 4))) |= 1 << 3;		//PWM模式2

		//设置周期时间（高字节先写入）
		PWMA_ARRH = period_temp >> 8;
		PWMA_ARRL = period_temp;

		//PWM预分频（高字节先写入）
		PWMA_PSCRH = freq_div >> 8;
		PWMA_PSCRL = freq_div;

		//设置占空比（高字节先写入）
		(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4))) = match_temp >> 8;
		(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4) + 1)) = match_temp;

		//使能主输出,PWM开始计时
		PWMA_BKR = 0x80; 
		PWMA_CR1 = 0x01;
	}
#endif
    // P_SW2 &= 0x7F;
}

//========================================================================
// 描述: PWM调整占空比.
// 参数: pwmch,PWM通道;duty:PWM占空比.
// 返回: none.
//========================================================================
void pwm_duty(PWM_CH pwmch, uint16 duty)
{
	uint16 match_temp;

    P_SW2 |= 0x80;
#if defined (PLL_144M) || defined (PLL_96M)
	if (PWM5_P20 <= pwmch)				//PWM5-8
	{
		match_temp = HSPWMB_Read((char)&PWMB_ARRH);
		match_temp = match_temp << 8;
		HSPWMB_Read((char)&PWMB_ARRL);
		match_temp = match_temp + HSPWMB_Read((char)&PWMB_ARRL);
		match_temp = match_temp * ((float)duty / PWM_DUTY_MAX);	
		//设置占空比（高字节先写入）
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4))),match_temp >> 8);
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4) + 1)),match_temp);
	}
	else
	{
		match_temp = HSPWMA_Read((char)&PWMA_ARRH);
		match_temp = match_temp << 8;
		match_temp = match_temp + HSPWMB_Read((char)&PWMA_ARRL);
		match_temp = match_temp * ((float)duty / PWM_DUTY_MAX);
		//设置占空比（高字节先写入）
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4))),match_temp >> 8);
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4) + 1)),match_temp);
	}
#else
	if (PWM5_P20 <= pwmch)				//PWM5-8
	{
		match_temp = PWMB_ARRH;
		match_temp = match_temp << 8;
		match_temp = match_temp + PWMB_ARRL;
		match_temp = match_temp * ((float)duty / PWM_DUTY_MAX);
		//设置占空比（高字节先写入）
		(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4))) = match_temp >> 8;
		(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4) + 1)) = match_temp;
	}
	else
	{
		match_temp = PWMA_ARRH;
		match_temp = match_temp << 8;
		match_temp = match_temp + PWMA_ARRL;
		match_temp = match_temp *((float)duty / PWM_DUTY_MAX);
		//设置占空比（高字节先写入）
		(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4))) = match_temp >> 8;
		(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4) + 1)) = match_temp;
	}
#endif
	// P_SW2 &= ~0x80;
}

//========================================================================
// 描述: PWM调整频率和占空比.
// 参数: pwmch,PWM通道;freq,PWM频率;duty:PWM占空比.
// 返回: none.
//========================================================================
void pwm_freq_duty(PWM_CH pwmch, uint16 freq, uint16 duty)
{
	uint16 match_temp;
	uint16 period_temp;
	uint16 freq_div = 0;

#if defined (PLL_144M)
	freq_div = ((uint32)(144000000 / freq)) >> 16;				//分频
	period_temp = (144000000 / freq) / (freq_div + 1) - 1;		//周期时间
#elif defined (PLL_96M)
	freq_div = ((uint32)(96000000 / freq)) >> 16;				//分频
	period_temp = (96000000 / freq) / (freq_div + 1) - 1;		//周期时间
#else
	freq_div = (sys_clk / freq) >> 15;								//分频
	period_temp = sys_clk / freq / (freq_div + 1);					//频率
#endif
	match_temp = period_temp * ((float)duty / PWM_DUTY_MAX);	//占空比

    P_SW2 |= 0x80;
#if defined (PLL_144M) || defined (PLL_96M)
	if (PWM5_P20 <= pwmch)				//PWM5-8
	{
		//周期（高字节先写入）
		HSPWMB_Write((char)&PWMB_ARRH,period_temp >> 8);
		HSPWMB_Write((char)&PWMB_ARRL,period_temp);

		//PWM预分频（高字节先写入）
		HSPWMB_Write((char)&PWMB_PSCRH,freq_div>>8);
		HSPWMB_Write((char)&PWMB_PSCRL,freq_div);

		//占空比（高字节先写入）
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4))),match_temp >> 8);
		HSPWMB_Write((char)&(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4) + 1)),match_temp);
	}
	else
	{
		//周期（高字节先写入）
		HSPWMA_Write((char)&PWMA_ARRH,period_temp >> 8);
		HSPWMA_Write((char)&PWMA_ARRL,period_temp);

		//PWM预分频（高字节先写入）
		HSPWMA_Write((char)&PWMA_PSCRH,freq_div>>8);
		HSPWMA_Write((char)&PWMA_PSCRL,freq_div);

		//占空比（高字节先写入）
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4))),match_temp >> 8);
		HSPWMA_Write((char)&(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4) + 1)),match_temp);
	}
#else
	if (PWM5_P20 <= pwmch)				//PWM5-8
	{
		//周期（高字节先写入）
		PWMB_ARRH = period_temp >> 8;
		PWMB_ARRL = period_temp;

		//PWM预分频（高字节先写入）
		PWMB_PSCRH = freq_div>>8;
		PWMB_PSCRL = freq_div;

		//占空比（高字节先写入）
		(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4))) = match_temp >> 8;
		(*(unsigned char volatile far*)(PWMB_CCR1_ADDR + 2 * ((pwmch >> 4) - 4) + 1)) = match_temp;
	}
	else
	{
		//周期（高字节先写入）
		PWMA_ARRH = period_temp >> 8;
		PWMA_ARRL = period_temp;

		//PWM预分频（高字节先写入）
		PWMA_PSCRH = freq_div;

		//占空比（高字节先写入）
		(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4))) = match_temp >> 8;
		(*(unsigned char volatile far*)(PWMA_CCR1_ADDR + 2 * (pwmch >> 4) + 1)) = match_temp;
	}
#endif
	// P_SW2 &= ~0x80;
}
#endif
