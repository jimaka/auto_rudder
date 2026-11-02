/***********************************************************************************************
    \file    Bsp_Gpio.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_GPIO_H_
#define _BSP_GPIO_H_

#include "CommLib.h"

// 定义Gpio引脚通道
typedef enum {
	GPIO_SPI_M_CS = 0,  //O
//	GPIO_DEV_PERI, //O
//	GPIO_CPU_3V3_ON, 	//O
//	GPIO_CPU_PERI,  //O
//	GPIO_PMIC_RESIN,   //O
//	
//	GPIO_PMIC_KPD_PWR, //O
//	GPIO_CPU_3V3_PG, //I
//	GPIO_CPU_PERI_PG, //I
//	GPIO_DBG_PWR, //O
//	GPIO_WDG_EN, //O
//	
//	GPIO_DBG_EN, //O
//	GPIO_DMS_PWR, //O
//	GPIO_USB_PWR, //O
//	GPIO_USB_SYNC, //O
//	GPIO_PMIC_SYNC, //O
//	
//	GPIO_MAIN_SYNC, //O
//	GPIO_USB_DET1, //O
//	GPIO_USB_DET2, //O
//	GPIO_CAN_PWR, //O
//	GPIO_TUNER_PWR, //O
//	
//	GPIO_A2B_PWR, //O
//	GPIO_PHTM_PWR, //O
//	GPIO_PHTM_DIAG, //O
//	GPIO_SW_RST, //O
//	GPIO_SPI_M_REQ, //O
//	
//	GPIO_SPI_M_CS, //I
//	GPIO_SPI_S_REQ, //I
//	GPIO_SPI_S_CS, //O
//	GPIO_DISP3_DIAG_EN,
//	GPIO_DISP12_DIAG_EN,
//	
//	GPIO_DISP3_SNS_SEL,
//	GPIO_DISP12_SNS_SEL,
//	GPIO_BMS_DIAG_EN,
//	GPIO_USB_SNS_SEL,
//	GPIO_BMS_SNS_SEL,
//	
//	GPIO_BMS_LATCH,
//	GPIO_DISP1_PWR,
//	GPIO_DISP2_PWR,
//	GPIO_DISP3_PWR,
//	GPIO_DISP_LATCH,
//	
//	GPIO_A_CAN_STB,
//	GPIO_B_CAN_STB,
//	GPIO_C_CAN_STB,
//	GPIO_CAN_EN,
//	GPIO_MIC_RST,
//	
//	GPIO_AMP_MUTE,
//	GPIO_EXT_AMP_EN,
//	GPIO_FAN_ON,
//	GPIO_KEY_IN, //I
//	GPIO_RESET_REQ, //I
//	
//	GPIO_DBG_IN, //I
//	GPIO_CPU_RESET, //I
//	GPIO_MCU_WUP,
//	GPIO_BIST_RESET,
//	GPIO_STR_ENTER,
//	
//	GPIO_STR_CLR,
//	GPIO_STR_SET,
//	GPIO_STR_WAKEUP,  //O
//	GPIO_MCU_RST_REQ,
//	GPIO_RST_WARN,
//	
//	GPIO_PWR_AMP_EN,
//	GPIO_WAKEUP_ACC,
//	GPIO_SOC_MODE0,
//	GPIO_SOC_MODE1,
//	GPIO_UDROP40,
//	
//	GPIO_UDROP60,
//	GPIO_AUX_MIC_RST,
	
	GPIO_MAX,
} enBspGpioType;

// 定义外部中断引脚通道
typedef enum {
	EXIT_CAN_B_INT,
	EXIT_SPI_M_CS_INT,
	EXIT_EXT_RTC_INT,
	EXIT_SPI_S_REQ_INT,
	EXIT_CAN_INT,
	
	EXIT_MAX,
} enBspExitType;

/*==============================================*
 *      constants or macros define              *
 *----------------------------------------------*/
//BAT主电源  HI高有效
#define POWER_BAT_ON()					Bsp_Gpio_WriteOutPut(GPIO_VBAT_ON, GPIO_HIG)
#define POWER_BAT_OFF()					Bsp_Gpio_WriteOutPut(GPIO_VBAT_ON, GPIO_LOW)

//SOC主电源  HI高有效
#define POWER_CPU_ON()					Bsp_Gpio_WriteOutPut(GPIO_CPU_3V3_ON, GPIO_HIG)
#define POWER_CPU_OFF()					Bsp_Gpio_WriteOutPut(GPIO_CPU_3V3_ON, GPIO_LOW)

//PMIC复位 低有效
#define PMM_RST_ON()					Bsp_Gpio_WriteOutPut(GPIO_PMIC_RESIN, GPIO_HIG)
#define PMM_RST_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_PMIC_RESIN, GPIO_LOW)

//PMIC复位 HIG高有效
#define PMM_KPD_ON()					Bsp_Gpio_WriteOutPut(GPIO_PMIC_KPD_PWR, GPIO_HIG)
#define PMM_KPD_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_PMIC_KPD_PWR, GPIO_LOW)

//CPU外设电源  HI高有效
#define POWER_PERI_ON()					Bsp_Gpio_WriteOutPut(GPIO_CPU_PERI, GPIO_HIG)
#define POWER_PERI_OFF()				Bsp_Gpio_WriteOutPut(GPIO_CPU_PERI, GPIO_LOW)

//其他外设电源  HI高有效
#define POWER_DEV_ON()					Bsp_Gpio_WriteOutPut(GPIO_DEV_PERI, GPIO_HIG)
#define POWER_DEV_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_DEV_PERI, GPIO_LOW)

//DBG电源  低有效
#define POWER_DBG_ON()					Bsp_Gpio_WriteOutPut(GPIO_DBG_PWR, GPIO_LOW)
#define POWER_DBG_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_DBG_PWR, GPIO_HIG)

//外部WDG  高关闭，低开启
#define WDG_EN_ON()					    Bsp_Gpio_WriteOutPut(GPIO_WDG_EN, GPIO_LOW)
#define WDG_EN_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_WDG_EN, GPIO_HIG)

//DBG EN  HI高有效
#define DBG_EN_ON()					    Bsp_Gpio_WriteOutPut(GPIO_DBG_EN, GPIO_HIG)
#define DBG_EN_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_DBG_EN, GPIO_LOW)

//DMS PWR HI高有效
#define POWER_DMS_ON()					Bsp_Gpio_WriteOutPut(GPIO_DMS_PWR, GPIO_HIG)
#define POWER_DMS_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_DMS_PWR, GPIO_LOW)

//USB PWR HI高有效
#define POWER_USB_ON()					Bsp_Gpio_WriteOutPut(GPIO_USB_PWR, GPIO_HIG)
#define POWER_USB_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_USB_PWR, GPIO_LOW)

//USB SYNC HI高有效
#define SYNC_USB_ON()					Bsp_Gpio_WriteOutPut(GPIO_USB_SYNC, GPIO_HIG)
#define SYNC_USB_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_USB_SYNC, GPIO_LOW)

//CAN PWR HI高有效
#define POWER_CAN_ON()					Bsp_Gpio_WriteOutPut(GPIO_CAN_PWR, GPIO_HIG)
#define POWER_CAN_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_CAN_PWR, GPIO_LOW)

//TUNER PWR HI高有效
#define POWER_TUNER_ON()				Bsp_Gpio_WriteOutPut(GPIO_TUNER_PWR, GPIO_HIG)
#define POWER_TUNER_OFF()				Bsp_Gpio_WriteOutPut(GPIO_TUNER_PWR, GPIO_LOW)

//A2B PWR HI高有效
#define POWER_A2B_ON()					Bsp_Gpio_WriteOutPut(GPIO_A2B_PWR, GPIO_HIG)
#define POWER_A2B_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_A2B_PWR, GPIO_LOW)

//PHTM PWR HI高有效
#define POWER_PHTM_ON()					Bsp_Gpio_WriteOutPut(GPIO_PHTM_PWR, GPIO_HIG)
#define POWER_PHTM_OFF()				Bsp_Gpio_WriteOutPut(GPIO_PHTM_PWR, GPIO_LOW)

//SWITCH RST LOW有效
#define SW_RST_ON()					    Bsp_Gpio_WriteOutPut(GPIO_SW_RST, GPIO_LOW)
#define SW_RST_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_SW_RST, GPIO_HIG)

//MIC RST LOW有效
#define MIC_RST_ON()					Bsp_Gpio_WriteOutPut(GPIO_MIC_RST, GPIO_LOW)
#define MIC_RST_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_MIC_RST, GPIO_HIG)

//AMP MUTE LOW有效
#define AMP_MUTE_ON()					Bsp_Gpio_WriteOutPut(GPIO_AMP_MUTE, GPIO_LOW)
#define AMP_MUTE_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_AMP_MUTE, GPIO_HIG)

//AMP EN HI高有效
#define AMP_EN_ON()					    Bsp_Gpio_WriteOutPut(GPIO_EXT_AMP_EN, GPIO_HIG)
#define AMP_EN_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_EXT_AMP_EN, GPIO_LOW)

//FAN EN HI高有效
#define FAN_EN_ON()					    Bsp_Gpio_WriteOutPut(GPIO_FAN_ON, GPIO_HIG)
#define FAN_EN_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_FAN_ON, GPIO_LOW)

//DISP12 LATCH 2路诊断切换选择
#define DISP12_DIAG_1()					Bsp_Gpio_WriteOutPut(GPIO_DISP_LATCH, GPIO_LOW)
#define DISP12_DIAG_2()					Bsp_Gpio_WriteOutPut(GPIO_DISP_LATCH, GPIO_HIG)

//DISP12 DIAG HI高有效
#define DISP12_DIAG_ON()				Bsp_Gpio_WriteOutPut(GPIO_DISP12_DIAG_EN, GPIO_HIG)
#define DISP12_DIAG_OFF()				Bsp_Gpio_WriteOutPut(GPIO_DISP12_DIAG_EN, GPIO_LOW)

//DISP3 DIAG HI高有效
#define DISP3_DIAG_ON()					Bsp_Gpio_WriteOutPut(GPIO_DISP3_DIAG_EN, GPIO_HIG)
#define DISP3_DIAG_OFF()				Bsp_Gpio_WriteOutPut(GPIO_DISP3_DIAG_EN, GPIO_LOW)

//CAN EN HI高有效
#define CAN_EN_ON()					    Bsp_Gpio_WriteOutPut(GPIO_CAN_EN, GPIO_HIG)
#define CAN_EN_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_CAN_EN, GPIO_LOW)

//CAN1 STB 低有效
#define CAN1_STB_ON()					Bsp_Gpio_WriteOutPut(GPIO_A_CAN_STB, GPIO_LOW)
#define CAN1_STB_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_A_CAN_STB, GPIO_HIG)

//CAN2 STB 低有效
#define CAN2_STB_ON()					Bsp_Gpio_WriteOutPut(GPIO_B_CAN_STB, GPIO_LOW)
#define CAN2_STB_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_B_CAN_STB, GPIO_HIG)

//CAN3 STB 低有效
#define CAN3_STB_ON()					Bsp_Gpio_WriteOutPut(GPIO_C_CAN_STB, GPIO_LOW)
#define CAN3_STB_OFF()				    Bsp_Gpio_WriteOutPut(GPIO_C_CAN_STB, GPIO_HIG)

//PWR_AMP_EN HI高有效
#define PWR_AMP_EN_ON()					Bsp_Gpio_WriteOutPut(GPIO_PWR_AMP_EN, GPIO_HIG)
#define PWR_AMP_EN_OFF()				Bsp_Gpio_WriteOutPut(GPIO_PWR_AMP_EN, GPIO_LOW)

//SOC设置启动模式，运行模式或烧写模式
#define SOC_MODE0_HI()					Bsp_Gpio_WriteOutPut(GPIO_SOC_MODE0, GPIO_HIG)
#define SOC_MODE0_LO()					Bsp_Gpio_WriteOutPut(GPIO_SOC_MODE0, GPIO_LOW)

#define SOC_MODE1_HI()					Bsp_Gpio_WriteOutPut(GPIO_SOC_MODE1, GPIO_HIG)
#define SOC_MODE1_LO()					Bsp_Gpio_WriteOutPut(GPIO_SOC_MODE1, GPIO_LOW)

//GPIO_STR_WAKEUP 拉高通知SOC进入休眠或唤醒SOC
#define STR_WAKEUP_HIG()				Bsp_Gpio_WriteOutPut(GPIO_STR_WAKEUP, GPIO_HIG)
#define STR_WAKEUP_LOW()				Bsp_Gpio_WriteOutPut(GPIO_STR_WAKEUP, GPIO_LOW)

#define Is_MPU_SPI_MCS_Active()			(GPIO_LOW == Bsp_Gpio_ReadInPut(GPIO_SPI_M_CS))

#define Is_MPU_SPI_SREQ_Active()		(GPIO_LOW == Bsp_Gpio_ReadOutPut(GPIO_SPI_S_REQ))

#endif /* END */
