/***********************************************************************************************
    \file    Bsp_Gpio_Cfg.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_GPIO_CFG_H_
#define _BSP_GPIO_CFG_H_

#include "r_port.h"
#include "r_intc.h"

#include "Bsp_Gpio_Api.h"

/***********************************************************************************************/
typedef struct {
	enIoPort Port;
	uint8_t Pin;
	stIoModeType Mode;
} stGpioDevice;

static const stGpioDevice g_GpioList[GPIO_MAX] = {
	{Port4, 4, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, // GPIO_SPI_M_CS
//	{Port20, 3, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DEV_PERI
//	{Port8,	10, {R_IoOutput, R_Io_Hig, R_LowDrive, R_Out_PP, NULL}}, //GPIO_CPU_3V3_ON
//	{Port2, 0, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_CPU_PERI
//	{Port11, 0, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_PMIC_RESIN
//	
//	{Port20, 2, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_PMIC_KPD_PWR
//	{Port18, 9,	{R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_CPU_3V3_PG
//	{Port18, 10, {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_CPU_PERI_PG
//	{Port0, 0, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DBG_PWR
//	{Port0, 7, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_WDG_EN
//	
//	{Port10, 8, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DBG_EN
//	{Port10, 6, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DMS_PWR
//	{Port10, 7, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_USB_PWR
//	{Port12, 3, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_USB_SYNC
//	{Port2, 10, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_PMIC_SYNC
//	
//	{Port2, 11, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_MAIN_SYNC
//	{Port0, 3,  {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_USB_DET1
//	{Port1, 8, {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_USB_DET2
//	{Port2, 2, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_CAN_PWR
//	{Port2, 3, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_TUNER_PWR
//	
//	{Port2, 4, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_A2B_PWR
//	{Port1, 15, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_PHTM_PWR
//	{Port0, 9, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_PHTM_DIAG
//	{Port0, 1, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_SW_RST
//	{Port9, 3, {R_IoOutput, R_Io_Hig, R_LowDrive, R_Out_PP, NULL}}, //GPIO_SPI_M_REQ
//	
//	{Port11, 7, {R_IoInput,  NULL, NULL, NULL, R_In_Float}}, //GPIO_SPI_M_CS
//	{Port1, 0, {R_IoInput,  NULL, NULL, NULL, R_In_Float}}, //GPIO_SPI_S_REQ
//	{Port8, 11, {R_IoOutput, R_Io_Hig, R_LowDrive, R_Out_PP, NULL}}, //GPIO_SPI_S_CS
//	{Port8, 0, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP3_DIAG_EN
//	{Port8, 3, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP12_DIAG_EN
//	
//	{Port8, 7, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP3_SNS_SEL
//	{Port8, 12, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP12_SNS_SEL
//	{Port10, 5, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_BMS_DIAG_EN
//	{Port2, 12, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_USB_SNS_SEL
//	{Port2, 13, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_BMS_SNS_SEL
//	
//	{Port10, 4, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_BMS_LATCH
//	{Port0, 13, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP1_PWR
//	{Port0, 14, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP2_PWR
//	{Port20, 4, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP3_PWR
//	{Port1, 10, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_DISP_LATCH
//	
//	{Port11, 11, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_A_CAN_STB
//	{Port9, 4, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_B_CAN_STB
//	{Port2, 9, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_C_CAN_STB
//	{Port8, 4, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_CAN_EN
//	{Port18, 15, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_MIC_RST
//	
//	{Port19, 2, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_AMP_MUTE
//	{Port2, 6, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_EXT_AMP_EN
//	{Port11, 6, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_FAN_ON
//	{Port2, 7, {R_IoInput,  NULL, NULL, NULL, R_In_Float}}, //GPIO_KEY_IN
//	{Port0, 10, {R_IoInput,  NULL, NULL, NULL, R_In_Float}}, //GPIO_RESET_REQ
//	
//	{Port11, 9, {R_IoInput,  NULL, NULL, NULL, R_In_Float}}, //GPIO_DBG_IN
//	{Port19, 3, {R_IoInput,  NULL, NULL, NULL, R_In_Float}}, //GPIO_CPU_RESET
//	{Port8, 6, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_MCU_WUP
//	{Port2, 15, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_BIST_RESET
//	{Port8, 2, {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_STR_ENTER
//	
//	{Port10, 2, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_STR_CLR
//	{Port10, 1, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_STR_SET
//	{Port13, 0, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_STR_WAKEUP
//	{Port0, 10, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_MCU_RST_REQ
//	{Port0, 2, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_RST_WARN
//	
//	{Port1, 14, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_PWR_AMP_EN
//	{Port0, 8,  {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_WAKEUP_ACC
//	{Port13, 7, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_SOC_MODE0
//	{Port13, 6, {R_IoOutput, R_Io_Low, R_LowDrive, R_Out_PP, NULL}}, //GPIO_SOC_MODE1
//	{Port1, 2, {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_UDROP40
//	
//	{Port8, 1, {R_IoInput, NULL, NULL, NULL, R_In_Float}}, //GPIO_UDROP60
//	{Port18, 15, {R_IoOutput, R_Io_Hig, R_LowDrive, R_Out_PP, NULL}}, //GPIO_AUX_MIC_RST
};

static const enIntcType g_ExitList[EXIT_MAX] = {
//	RS_INTP4, //EXIT_CAN_B_INT
//	RS_INTP5, //EXIT_SPI_M_CS_INT
//	RS_INTP9, //EXIT_EXT_RTC_INT
//	RS_INTP13, //EXIT_SPI_S_REQ_INT
//	RS_INTP14, //EXIT_CAN_INT
};

#endif /* END */
