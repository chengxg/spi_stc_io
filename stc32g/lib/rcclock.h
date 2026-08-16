/*************  技术支持与购买说明    **************
产品主页：http://twen51.com
淘宝搜索：天问51，可购买。基础版，带彩屏标准版，旗舰版
技术支持QQ群二：915765308
******************************************/

#ifndef _RCCLOCK_H
#define _RCCLOCK_H

#ifdef _STC32G
#include <STC32G.h>
#endif

#ifdef _STC8
#include <STC8HX.h>
__sfr __at(0x9d) IRCBAND;
__sfr __at(0x9e) LIRTRIM;
__sfr __at(0x9f) IRTRIM;
__sfr __at(0xa6) VRTRIM;

#define CLKSEL CKSEL
#define IRC24MCR  HIRCCR

#define     CHIPID                  ( (unsigned char volatile xdata *)0xfde0)

#define     CHIPID0                 (*(unsigned char volatile xdata *)0xfde0)
#define     CHIPID1                 (*(unsigned char volatile xdata *)0xfde1)
#define     CHIPID2                 (*(unsigned char volatile xdata *)0xfde2)
#define     CHIPID3                 (*(unsigned char volatile xdata *)0xfde3)
#define     CHIPID4                 (*(unsigned char volatile xdata *)0xfde4)
#define     CHIPID5                 (*(unsigned char volatile xdata *)0xfde5)
#define     CHIPID6                 (*(unsigned char volatile xdata *)0xfde6)
#define     CHIPID7                 (*(unsigned char volatile xdata *)0xfde7)
#define     CHIPID8                 (*(unsigned char volatile xdata *)0xfde8)
#define     CHIPID9                 (*(unsigned char volatile xdata *)0xfde9)
#define     CHIPID10                (*(unsigned char volatile xdata *)0xfdea)
#define     CHIPID11                (*(unsigned char volatile xdata *)0xfdeb)
#define     CHIPID12                (*(unsigned char volatile xdata *)0xfdec)
#define     CHIPID13                (*(unsigned char volatile xdata *)0xfded)
#define     CHIPID14                (*(unsigned char volatile xdata *)0xfdee)
#define     CHIPID15                (*(unsigned char volatile xdata *)0xfdef)
#define     CHIPID16                (*(unsigned char volatile xdata *)0xfdf0)
#define     CHIPID17                (*(unsigned char volatile xdata *)0xfdf1)
#define     CHIPID18                (*(unsigned char volatile xdata *)0xfdf2)
#define     CHIPID19                (*(unsigned char volatile xdata *)0xfdf3)
#define     CHIPID20                (*(unsigned char volatile xdata *)0xfdf4)
#define     CHIPID21                (*(unsigned char volatile xdata *)0xfdf5)
#define     CHIPID22                (*(unsigned char volatile xdata *)0xfdf6)
#define     CHIPID23                (*(unsigned char volatile xdata *)0xfdf7)
#define     CHIPID24                (*(unsigned char volatile xdata *)0xfdf8)
#define     CHIPID25                (*(unsigned char volatile xdata *)0xfdf9)
#define     CHIPID26                (*(unsigned char volatile xdata *)0xfdfa)
#define     CHIPID27                (*(unsigned char volatile xdata *)0xfdfb)
#define     CHIPID28                (*(unsigned char volatile xdata *)0xfdfc)
#define     CHIPID29                (*(unsigned char volatile xdata *)0xfdfd)
#define     CHIPID30                (*(unsigned char volatile xdata *)0xfdfe)
#define     CHIPID31                (*(unsigned char volatile xdata *)0xfdff)
#endif




//========================================================================
// 描述: 设置系统内部高速时钟.
// 参数: clkdiv:时钟分频系数（0~255）.
// 返回: none.
//========================================================================
void rcclock_set_irc(uint8 div)
{
	uint8 i=255;
	P_SW2 |= 0x80;
	CLKDIV=0x04;


#ifdef IRC_22M_1184
		IRTRIM=CHIPID11;
		VRTRIM=CHIPID23;
		IRCBAND=0x02;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif
#ifdef IRC_24M
		IRTRIM=CHIPID12;
		VRTRIM=CHIPID23;
		IRCBAND=0x02;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
		
#ifdef PLL_96M
        USBCLK&=0x1f;
		USBCLK|=0xA0;
		while(--i);
		CLKSEL=0x04;
#endif
#ifdef PLL_144M
        USBCLK&=0x1f;
		USBCLK|=0xA0;
		while(--i);
		CLKSEL=0x84;
#endif

#endif

#ifdef IRC_27M
		IRTRIM=CHIPID13;
		VRTRIM=CHIPID23;
		IRCBAND=0x02;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif

#ifdef IRC_30M
		IRTRIM=CHIPID14;
		VRTRIM=CHIPID23;
		IRCBAND=0x02;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif
#ifdef IRC_33M_1776
		IRTRIM=CHIPID15;
		VRTRIM=CHIPID23;
		IRCBAND=0x02;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif

#ifdef IRC_35M
		IRTRIM=CHIPID16;
		VRTRIM=CHIPID24;
		IRCBAND=0x03;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif

#ifdef IRC_36M_864
		IRTRIM=CHIPID17;
		VRTRIM=CHIPID24;
		IRCBAND=0x03;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif

#ifdef IRC_40M
		IRTRIM=CHIPID18;
		VRTRIM=CHIPID24;
		IRCBAND=0x03;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif

#ifdef IRC_44M_2368
		IRTRIM=CHIPID19;
		VRTRIM=CHIPID24;
		IRCBAND=0x03;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#endif

#ifdef IRC_48M
		IRTRIM=CHIPID20;
		VRTRIM=CHIPID24;
		IRCBAND=0x03;
        IRC24MCR = 0x80; //启动内部 IRC
        while (!(IRC24MCR & 1)); //等待时钟稳定
        CLKDIV = div;
        CLKSEL = 0x00; //选择内部 IRC ( 默认 )
#ifdef PLL_96M
        USBCLK&=0x1f;
		USBCLK|=0xC0;
		while(--i);
		CLKSEL=0x04;
#endif
#ifdef PLL_144M
        USBCLK&=0x1f;
		USBCLK|=0xC0;
		while(--i);
		CLKSEL=0x84;
#endif

#endif

#ifdef X_11M_0592
	XOSCCR = 0xc0; //启动外部晶振
	while (!(XOSCCR & 1)); //等待时钟稳定
	CLKDIV = div; //时钟分频
	CLKSEL = 0x01; //选择外部晶振
#endif

#ifdef X_12M
	XOSCCR = 0xc0; //启动外部晶振
	while (!(XOSCCR & 1)); //等待时钟稳定
	CLKDIV = div; //时钟分频
	CLKSEL = 0x01; //选择外部晶振
#ifdef PLL_96M
        USBCLK&=0x1f;
		USBCLK|=0x80;
		while(--i);
		CLKSEL=0x05;
#endif
#ifdef PLL_144M
        USBCLK&=0x1f;
		USBCLK|=0x80;
		while(--i);
		CLKSEL=0x85;
#endif
#endif



#ifdef X_24M
	XOSCCR = 0xc0; //启动外部晶振
	while (!(XOSCCR & 1)); //等待时钟稳定
	CLKDIV = div; //时钟分频
	CLKSEL = 0x01; //选择外部晶振
#ifdef PLL_96M
        USBCLK&=0x1f;
		USBCLK|=0xA0;
		while(--i);
		CLKSEL=0x05;
#endif
#ifdef PLL_144M
        USBCLK&=0x1f;
		USBCLK|=0xA0;
		while(--i);
		CLKSEL=0x85;
#endif
#endif
#ifdef X_32K
	XOSCCR = 0xc0; //启动外部晶振
	while (!(XOSCCR & 1)); //等待时钟稳定
	CLKDIV = div; //时钟分频
	CLKSEL = 0x01; //选择外部晶振
#endif
#ifdef IRC_32K
    IRC32KCR = 0x80; //启动内部 IRC
    while (!(IRC32KCR & 1)); //等待时钟稳定
    CLKDIV = div;
    CLKSEL = 0x03; //选择内部32K
 
#endif


}



#endif 