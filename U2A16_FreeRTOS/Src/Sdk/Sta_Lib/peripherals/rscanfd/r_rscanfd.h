/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_rscanfd.h                                                     */
/* Version:  V1.00                                                           */
/*===========================================================================*/
/*                                  COPYRIGHT                                */
/*===========================================================================*/
/* Copyright (c) 2016 by Renesas Electronics Europe GmbH,                    */
/*               a company of the Renesas Electronics Corporation            */
/*===========================================================================*/
/* In case of any question please do not hesitate to contact:                */
/*                                                                           */
/*        ABG Software Tool Support                                          */
/*                                                                           */
/*        Renesas Electronics Europe GmbH                                    */
/*        Arcadiastrasse 10                                                  */
/*        D-40472 Duesseldorf, Germany                                       */
/*                                                                           */
/*        e-mail: software_support-eu@lm.renesas.com                         */
/*        FAX:   +49 - (0)211 / 65 03 - 11 31                                */
/*                                                                           */
/*===========================================================================*/
/* Warranty Disclaimer                                                       */
/*                                                                           */
/* Because the Product(s) is licensed free of charge, there is no warranty   */
/* of any kind whatsoever and expressly disclaimed and excluded by Renesas,  */
/* either expressed or implied, including but not limited to those for       */
/* non-infringement of intellectual property, merchantability and/or         */
/* fitness for the particular purpose.                                       */
/* Renesas shall not have any obligation to maintain, service or provide bug */
/* fixes for the supplied Product(s) and/or the Application.                 */
/*                                                                           */
/* Each User is solely responsible for determining the appropriateness of    */
/* using the Product(s) and assumes all risks associated with its exercise   */
/* of rights under this Agreement, including, but not limited to the risks   */
/* and costs of program errors, compliance with applicable laws, damage to   */
/* or loss of data, programs or equipment, and unavailability or             */
/* interruption of operations.                                               */
/*                                                                           */
/* Limitation of Liability                                                   */
/*                                                                           */
/* In no event shall Renesas be liable to the User for any incidental,       */
/* consequential, indirect, or punitive damage (including but not limited    */
/* to lost profits) regardless of whether such liability is based on breach  */
/* of contract, tort, strict liability, breach of warranties, failure of     */
/* essential purpose or otherwise and even if advised of the possibility of  */
/* such damages. Renesas shall not be liable for any services or products    */
/* provided by third party vendors, developers or consultants identified or  */
/* referred to the User by Renesas in connection with the Product(s) and/or  */
/* the Application.                                                          */
/*                                                                           */
/*===========================================================================*/
/* History:                                                                  */
/*              V1.00: Initial version                                       */
/*                                                                           */
/*===========================================================================*/
#ifndef R_RSCANFD_H
#define R_RSCANFD_H

#include "r_device.h"

/*
*******************************************************************************
**  Register bit define
*******************************************************************************
*/
/************************************************************************************************
*                       Can 模块时钟源说明
*       规格书命名               Smart Configurator中命名                   实际作用
*       pclk                     RS-CANFD-Clock(C-ISO_CAN)                  Module 时钟，必须配置，否则Can模块无法启动，最好配置为80M
*       clkc                     Peripheral Clock(C_ISO_PERI2)              作为通讯时钟，配置为40M，可以和clk_xincan二选一，在RCFDCnCFDGCFG中配置
*       clk_xincan               RS-CANFD Closck(C-ISO_CANOSC)              作为通讯时钟，可以和clkc二选一，在RCFDCnCFDGCFG中配置
*       更多详细介绍请参阅规格书 24.1.3 Clock Supply节
***************************************************************************************************/

/**************************Details of Channel-related Registers************************************/
//=====================RCFDCnCFDCmNCFG=====================================================
//Nominal Bit Rate Time Segment 2 Control
#define _CANFD_NTSEG2_PROHIBITED		(0x00000000UL)
#define _CANFD_NTSEG2_2_TQ				(0x01000000UL)
#define _CANFD_NTSEG2_3_TQ				(0x02000000UL)
#define _CANFD_NTSEG2_4_TQ				(0x03000000UL)
#define _CANFD_NTSEG2_5_TQ				(0x04000000UL)
#define _CANFD_NTSEG2_6_TQ				(0x05000000UL)
#define _CANFD_NTSEG2_7_TQ				(0x06000000UL)
#define _CANFD_NTSEG2_8_TQ				(0x07000000UL)
#define _CANFD_NTSEG2_9_TQ				(0x08000000UL)
#define _CANFD_NTSEG2_10_TQ				(0x09000000UL)
#define _CANFD_NTSEG2_11_TQ				(0x0A000000UL)
#define _CANFD_NTSEG2_12_TQ				(0x0B000000UL)
#define _CANFD_NTSEG2_13_TQ				(0x0C000000UL)
#define _CANFD_NTSEG2_14_TQ				(0x0D000000UL)
#define _CANFD_NTSEG2_15_TQ				(0x0E000000UL)
#define _CANFD_NTSEG2_16_TQ				(0x0F000000UL)
#define _CANFD_NTSEG2_17_TQ				(0x10000000UL)
#define _CANFD_NTSEG2_18_TQ				(0x11000000UL)
#define _CANFD_NTSEG2_19_TQ				(0x12000000UL)
#define _CANFD_NTSEG2_20_TQ				(0x13000000UL)
#define _CANFD_NTSEG2_21_TQ				(0x14000000UL)
#define _CANFD_NTSEG2_22_TQ				(0x15000000UL)
#define _CANFD_NTSEG2_23_TQ				(0x16000000UL)
#define _CANFD_NTSEG2_24_TQ				(0x17000000UL)
#define _CANFD_NTSEG2_25_TQ				(0x18000000UL)
#define _CANFD_NTSEG2_26_TQ				(0x19000000UL)
#define _CANFD_NTSEG2_27_TQ				(0x1A000000UL)
#define _CANFD_NTSEG2_28_TQ				(0x1B000000UL)
#define _CANFD_NTSEG2_29_TQ				(0x1C000000UL)
#define _CANFD_NTSEG2_30_TQ				(0x1D000000UL)
#define _CANFD_NTSEG2_31_TQ				(0x1E000000UL)
#define _CANFD_NTSEG2_32_TQ				(0x1F000000UL)

#define _CANFD_NTSEG2_TQ(n)				((n - 1)<<24) //2~32

//Nominal Bit Rate Time Segment 1 Control
#define _CANFD_NTSEG1_PROHIBITED		(0x00000000UL)
#define _CANFD_NTSEG1_4_TQ				(0x00030000UL)
#define _CANFD_NTSEG1_5_TQ				(0x00040000UL)
#define _CANFD_NTSEG1_6_TQ				(0x00050000UL)
#define _CANFD_NTSEG1_7_TQ				(0x00060000UL)
#define _CANFD_NTSEG1_8_TQ				(0x00070000UL)
#define _CANFD_NTSEG1_9_TQ				(0x00080000UL)
#define _CANFD_NTSEG1_10_TQ				(0x00090000UL)
#define _CANFD_NTSEG1_11_TQ				(0x000A0000UL)
#define _CANFD_NTSEG1_12_TQ				(0x000B0000UL)
#define _CANFD_NTSEG1_13_TQ				(0x000C0000UL)
#define _CANFD_NTSEG1_14_TQ				(0x000D0000UL)
#define _CANFD_NTSEG1_15_TQ				(0x000E0000UL)
#define _CANFD_NTSEG1_16_TQ				(0x000F0000UL)
#define _CANFD_NTSEG1_17_TQ				(0x00100000UL)
#define _CANFD_NTSEG1_18_TQ				(0x00110000UL)
#define _CANFD_NTSEG1_19_TQ				(0x00120000UL)
#define _CANFD_NTSEG1_20_TQ				(0x00130000UL)
#define _CANFD_NTSEG1_21_TQ				(0x00140000UL)
#define _CANFD_NTSEG1_22_TQ				(0x00150000UL)
#define _CANFD_NTSEG1_23_TQ				(0x00160000UL)
#define _CANFD_NTSEG1_24_TQ				(0x00170000UL)
#define _CANFD_NTSEG1_25_TQ				(0x00180000UL)
#define _CANFD_NTSEG1_26_TQ				(0x00190000UL)
#define _CANFD_NTSEG1_27_TQ				(0x001A0000UL)
#define _CANFD_NTSEG1_28_TQ				(0x001B0000UL)
#define _CANFD_NTSEG1_29_TQ				(0x001C0000UL)
#define _CANFD_NTSEG1_30_TQ				(0x001D0000UL)
#define _CANFD_NTSEG1_31_TQ				(0x001E0000UL)
#define _CANFD_NTSEG1_32_TQ				(0x001F0000UL)
#define _CANFD_NTSEG1_32_TQ				(0x001F0000UL)
#define _CANFD_NTSEG1_32_TQ				(0x001F0000UL)

#define _CANFD_NTSEG1_TQ(n)				((n - 1)<<16) //3~128			

//Nominal Bit Rate Resynchronization Jump Width Control
#define _CANFD_NSJW_1_TQ				(0x00000000UL)
#define _CANFD_NSJW_2_TQ				(0x01<<11)
#define _CANFD_NSJW_3_TQ				(0x02<<11)
#define _CANFD_NSJW_4_TQ				(0x03<<11)
#define _CANFD_NSJW_5_TQ				(0x04<<11)
#define _CANFD_NSJW_6_TQ				(0x05<<11)
#define _CANFD_NSJW_7_TQ				(0x06<<11)
#define _CANFD_NSJW_8_TQ				(0x07<<11)
#define _CANFD_NSJW_9_TQ				(0x08<<11)
#define _CANFD_NSJW_10_TQ				(0x09<<11)
#define _CANFD_NSJW_11_TQ				(0x0a<<11)
#define _CANFD_NSJW_12_TQ				(0x0b<<11)
#define _CANFD_NSJW_13_TQ				(0x0c<<11)
#define _CANFD_NSJW_14_TQ				(0x0d<<11)
#define _CANFD_NSJW_15_TQ				(0x0e<<11)
#define _CANFD_NSJW_16_TQ				(0x0f<<11)
#define _CANFD_NSJW_17_TQ				(0x10<<11)
#define _CANFD_NSJW_18_TQ				(0x11<<11)
#define _CANFD_NSJW_19_TQ				(0x12<<11)
#define _CANFD_NSJW_20_TQ				(0x13<<11)
#define _CANFD_NSJW_21_TQ				(0x14<<11)
#define _CANFD_NSJW_22_TQ				(0x15<<11)
#define _CANFD_NSJW_23_TQ				(0x16<<11)
#define _CANFD_NSJW_24_TQ				(0x17<<11)
#define _CANFD_NSJW_25_TQ				(0x18<<11)
#define _CANFD_NSJW_26_TQ				(0x19<<11)
#define _CANFD_NSJW_27_TQ				(0x1a<<11)
#define _CANFD_NSJW_28_TQ				(0x1b<<11)
#define _CANFD_NSJW_29_TQ				(0x1c<<11)
#define _CANFD_NSJW_30_TQ				(0x1d<<11)
#define _CANFD_NSJW_31_TQ				(0x1e<<11)
#define _CANFD_NSJW_32_TQ				(0x1f<<11)

#define _CANFD_NSJW_TQ(n)				((n - 1)<<11) //2~32
//Nominal Bit Rate Prescaler Division Ratio Setting
#define _CANFD_NBRP(m)					(m)//0~1023

//===========RCFDCnCFDCmCTR===================================================

//Restricted Operation Mode Enable
#define _CANFD_ROM_DISABLE				(0x7FFFFFFFUL)
#define _CANFD_ROM_ENABLE				(0x80000000UL)

//CRC Error Test Enable
#define _CANFD_CRCT_DISABLE				(0xBFFFFFFFUL)
#define _CANFD_CRCT_ENABLE				(0x40000000UL)

//Communication Test Mode Select
#define _CANFD_CTMS_STD					(0x00000000UL)
#define _CANFD_CTMS_LISTEN_ONLY			(0x02000000UL)
#define _CANFD_CTMS_EXT_LOOP			(0x04000000UL)
#define _CANFD_CTMS_INT_LOOP			(0x06000000UL)

//Communication Test Mode Enable
#define _CANFD_CTME_DISABLE				(0xFEFFFFFFUL)
#define _CANFD_CTME_ENABLE				(0x01000000UL)
//Error Display Mode Select
#define _CANFD_ERRD_SELECT				(0x00800000UL)
//Bus Off Recovery Mode Select
#define _CANFD_BOM_SELECT0				(0x00000000UL) //ISO11898-1 compliant
#define _CANFD_BOM_SELECT1				(0x00200000UL) //Entry to channel halt mode automatically at bus-off entry
#define _CANFD_BOM_SELECT2				(0x00400000UL) //Entry to channel halt mode automatically at bus-off end
#define _CANFD_BOM_SELECT3				(0x00600000UL) //Entry to channel halt mode (in bus-off state) by program request
//Transmitter Delay Compensation Violation Interrupt Enable
#define _CANFD_TDCVFIE_DISABLE			(0xFFF7FFFFUL)
#define _CANFD_TDCVFIE_ENABLE			(0x00080000UL)
//Successful Occurrence Counter Overflow Interrupt Enable
#define _CANFD_SOCOIE_DISABLE			(0xFFFBFFFFUL)
#define _CANFD_SOCOIE_ENABLE			(0x00040000UL)
//Error Occurrence Counter Overflow Interrupt Enable
#define _CANFD_EOCOIE_DISABLE			(0xFFFDFFFFUL)
#define _CANFD_EOCOIE_ENABLE			(0x00020000UL)
//Transmit Abort Interrupt Enable
#define _CANFD_TAIE_DISABLE				(0xFFFEFFFFUL)
#define _CANFD_TAIE_ENABLE				(0x00010000UL)
//Arbitration Lost Interrupt Enable
#define _CANFD_ALIE_DISABLE				(0xFFFF7FFFUL)
#define _CANFD_ALIE_ENABLE				(0x00008000UL)
//Bus Lock Interrupt Enable
#define _CANFD_BLIE_DISABLE				(0xFFFFBFFFUL)
#define _CANFD_BLIE_ENABLE				(0x00004000UL)
//Overload Frame Transmit Interrupt Enable
#define _CANFD_OLIE_DISABLE				(0xFFFFDFFFUL)
#define _CANFD_OLIE_ENABLE				(0x00002000UL)
//Bus Off Recovery Interrupt Enable
#define _CANFD_BORIE_DISABLE			(0xFFFFEFFFUL)
#define _CANFD_BORIE_ENABLE				(0x00001000UL)
//Bus Off Entry Interrupt Enable
#define _CANFD_BOEIE_DISABLE			(0xFFFFF7FFUL)
#define _CANFD_BOEIE_ENABLE				(0x00000800UL)
//Error Passive Interrupt Enable
#define _CANFD_EPIE_DISABLE				(0xFFFFFBFFUL)
#define _CANFD_EPIE_ENABLE				(0x00000400UL)
//Error Warning Interrupt Enable
#define _CANFD_EWIE_DISABLE				(0xFFFFFDFFUL)
#define _CANFD_EWIE_ENABLE				(0x00000200UL)
//Bus Error Interrupt Enable
#define _CANFD_BEIE_DISABLE				(0xFFFFFEFFUL)
#define _CANFD_BEIE_ENABLE				(0x00000100UL)
//Forcible Return from Bus-off
#define _CANFD_RTBO_SET					(0x00000008UL)
//Channel Stop Mode
#define _CANFD_CHMDC_STOP				(0xFFFFFFFDUL)//_CANFD_CSLPR_SET				(0xFFFFFFFBUL)
//Mode Select
#define _CANFD_CHMDC_COMMUNICATION		(0xFFFFFFF8UL)
#define _CANFD_CHMDC_RESET				(0xFFFFFFF9UL)
#define _CANFD_CHMDC_HALT				(0xFFFFFFFAUL)
#define _CANFD_CHMDC_PROHIBITED			(0x00000003UL)

//==========================RCFDCnCFDCmSTS========================================

#define _CANFD_COMSTS					(0x00000080UL) //Communication Status Flag
#define _CANFD_RECSTS					(0x00000040UL) //Receive Status Flag
#define _CANFD_TRMSTS					(0x00000020UL) //Transmit Status Flag
#define _CANFD_BOSTS					(0x00000010UL) //Bus Off Status Flag
#define _CANFD_EPSTS					(0x00000008UL) //Error Passive Status Flag
#define _CANFD_CSLPSTS					(0x00000004UL) //Channel Stop Status Flag
#define _CANFD_CHLTSTS					(0x00000002UL) //Channel Halt Status Flag
#define _CANFD_CRSTSTS					(0x00000001UL) //Channel Reset Status Flag

//==========================RCFDCnCFDCmERFL=======================================

#define _CANFD_ADERR					(0x00004000UL)//ACK Delimiter Error Flag
#define _CANFD_B0ERR					(0x00002000UL)//Dominant Bit Error Flag
#define _CANFD_B1ERR					(0x00001000UL)//Recessive Bit Error Flag
#define _CANFD_CERR						(0x00000800UL)//CRC Error Flag
#define _CANFD_AERR						(0x00000400UL)//ACK Error Flag
#define _CANFD_FERR						(0x00000200UL)//FROM Error Flag
#define _CANFD_SERR						(0x00000100UL)//Stuff Error Flag
#define _CANFD_ALF						(0x00000080UL)//Arbitration-lost Flag
#define _CANFD_BLF						(0x00000040UL)//Bus Lock Flag
#define _CANFD_OVLF						(0x00000020UL)//Overload Flag
#define _CANFD_BORF						(0x00000010UL)//Bus Off Recovery Flag
#define _CANFD_BOEF						(0x00000008UL)//Bus Off Entry Flag
#define _CANFD_EPF						(0x00000004UL)//Error Passive Flag
#define _CANFD_EWF						(0x00000002UL)//Error Warning Flag
#define _CANFD_BEF						(0x00000001UL)//Bus Error Flag

//============================RCFDCnCFDCmDCFG - Channel Data Bit Rate Configuration Register

//Data Bit Rate Resynchronization Jump Width Control
#define _CANFD_DSJW_1_TQ				(0x00000000UL)
#define _CANFD_DSJW_2_TQ				(0x01000000UL)
#define _CANFD_DSJW_3_TQ				(0x02000000UL)
#define _CANFD_DSJW_4_TQ				(0x03000000UL)
#define _CANFD_DSJW_5_TQ				(0x04000000UL)
#define _CANFD_DSJW_6_TQ				(0x05000000UL)
#define _CANFD_DSJW_7_TQ				(0x06000000UL)
#define _CANFD_DSJW_8_TQ				(0x07000000UL)

#define _CANFD_DSJW_TQ(n)               ((n - 1)<<24)

//Data Bit Rate Time Segment 2 Control
#define _CANFD_DTSEG2_PROHIBITED		(0x00000000UL)
#define _CANFD_DTSEG2_2_TQ				(0x00100000UL)
#define _CANFD_DTSEG2_3_TQ				(0x00200000UL)
#define _CANFD_DTSEG2_4_TQ				(0x00300000UL)
#define _CANFD_DTSEG2_5_TQ				(0x00400000UL)
#define _CANFD_DTSEG2_6_TQ				(0x00500000UL)
#define _CANFD_DTSEG2_7_TQ				(0x00600000UL)
#define _CANFD_DTSEG2_8_TQ				(0x00700000UL)

#define _CANFD_DTSEG2_TQ(n)             ((n - 1)<<20)

//Data Bit Rate Time Segment 1 Control
#define _CANFD_DTSEG1_PROHIBITED		(0x00000000UL)
#define _CANFD_DTSEG1_2_TQ				(0x00010000UL)
#define _CANFD_DTSEG1_3_TQ				(0x00020000UL)
#define _CANFD_DTSEG1_4_TQ				(0x00030000UL)
#define _CANFD_DTSEG1_5_TQ				(0x00040000UL)
#define _CANFD_DTSEG1_6_TQ				(0x00050000UL)
#define _CANFD_DTSEG1_7_TQ				(0x00060000UL)
#define _CANFD_DTSEG1_8_TQ				(0x00070000UL)
#define _CANFD_DTSEG1_9_TQ				(0x00080000UL)
#define _CANFD_DTSEG1_10_TQ				(0x00090000UL)
#define _CANFD_DTSEG1_11_TQ				(0x000A0000UL)
#define _CANFD_DTSEG1_12_TQ				(0x000B0000UL)
#define _CANFD_DTSEG1_13_TQ				(0x000C0000UL)
#define _CANFD_DTSEG1_14_TQ				(0x000D0000UL)
#define _CANFD_DTSEG1_15_TQ				(0x000E0000UL)
#define _CANFD_DTSEG1_16_TQ				(0x000F0000UL)

#define _CANFD_DTSEG1_TQ(n)             ((n - 1)<<16)

//Data Bit Rate Prescaler Division Ratio Setting
#define _CANFD_DBRP(m)					(m) //0~0xFF

//=================================RCFDCnCFDCmFDCFG - Channel CAN FD Configuration Register
//Classical CAN only mode enable bit
#define _CANFD_CLOE_DISABLE				(0xBFFFFFFFUL)
#define _CANFD_CLOE_ENABLE				(0x40000000UL)
//Reception data edge filter enable bit
#define _CANFD_REFE_DISABLE				(0xDFFFFFFFUL)
#define _CANFD_REFE_ENABLE				(0x20000000UL)
//FD-only mode enable bit
#define _CANFD_FDOE_DISABLE				(0xEFFFFFFFUL)
#define _CANFD_FDOE_ENABLE				(0x10000000UL)
//Gateway BRS
#define _CANFD_GWBRS_SET_0				(0x00000000UL)//A frame is transmitted with the BRS bit in the received frame set to 0.
#define _CANFD_GWBRS_SET_1				(0x04000000UL)//A frame is transmitted with the BRS bit in the received frame set to 1.
//Gateway FDF
#define _CANFD_GWFDF_CLASSIC_CAN		(0x00000000UL)// A frame is transmitted regarding the received frame as a classical CAN frame.
#define _CANFD_GWFDF_CAN_FD				(0x02000000UL)//A frame is transmitted regarding the received frame as a CAN FD frame
//CAN-CAN FD Gateway Enable
#define _CANFD_GWEN_DISABLE				(0xFEFFFFFFUL)
#define _CANFD_GWEN_ENABLE				(0x01000000UL)
//Transmitter Delay Compensation Offset
#define _CANFD_TDCO_SET(n)				(n<<16) //0~0x7f
//Error State Display Mode Select
#define _CANFD_ESIC_SET					(0x00000400UL)
//Transmitter Delay Compensation Enable
#define _CANFD_TDCE_DISABLE				(0xFFFFFDFFUL)
#define _CANFD_TDCE_ENABLE				(0x00000200UL)
//Transmitter Delay Compensation Measurement Select
#define _CANFD_TDCOC_MEASURE_AND_OFFSET			(0x00000000UL)
#define _CANFD_TDCOC_ONLY_OFFSET				(0x00000100UL)
//Error Occurrence Counting Method Select
#define _CANFD_EOCCFG_ALL_MSG			(0x00000000UL)
#define _CANFD_EOCCFG_TRANSMIT_MSG		(0x00000001UL)
#define _CANFD_EOCCFG_RECEIVE_MSG		(0x00000002UL)
//#define _CANFD_EOCCFG_PROHIBITED		(0x00000003UL)
#define _CANFD_EOCCFG_DATA_CANFD		(0x00000004UL)
#define _CANFD_EOCCFG_TRANSMIT_CANFD	(0x00000005UL)
#define _CANFD_EOCCFG_RECEIVE_CANFD		(0x00000006UL)

//===============================RCFDCnCFDCmFDCTR - Channel CAN FD Control Register
//===============================RCFDCnCFDCmFDSTS - Channel CAN FD Status Register
//===============================RCFDCnCFDCmFDCRC - Channel CAN FD CRC Register

/**************************Details of Global-related Registers************************************/

//===============================RCFDCnCFDGCFG - Global Configuration Register
#define _CANFD_ITRCP_SET(n)				(n<<16)//0~0xFFFF
//Timestamp Clock Source Select
#define _CANFD_TSBTCS_CH0				(0x00000000UL)
#define _CANFD_TSBTCS_CH1				(0x00002000UL)
#define _CANFD_TSBTCS_CH2				(0x00004000UL)
#define _CANFD_TSBTCS_CH3				(0x00006000UL)
#define _CANFD_TSBTCS_CH4				(0x00008000UL)
#define _CANFD_TSBTCS_CH5				(0x0000A000UL)
#define _CANFD_TSBTCS_CH6				(0x0000C000UL)
#define _CANFD_TSBTCS_CH7				(0x0000E000UL)
//Timestamp Source Select
#define _CANFD_TSSS_0					(0x00000000UL) //pclk/2*1
#define _CANFD_TSSS_1					(0x00001000UL) //Nominal bit time clock
//Timestamp Clock Source Division
#define _CANFD_TSP_NOT_DIVIDED			(0x00000000UL)
#define _CANFD_TSP_DIVIDED_2			(0x00000100UL)
#define _CANFD_TSP_DIVIDED_4			(0x00000200UL)
#define _CANFD_TSP_DIVIDED_8			(0x00000300UL)
#define _CANFD_TSP_DIVIDED_16			(0x00000400UL)
#define _CANFD_TSP_DIVIDED_32			(0x00000500UL)
#define _CANFD_TSP_DIVIDED_64			(0x00000600UL)
#define _CANFD_TSP_DIVIDED_128			(0x00000700UL)
#define _CANFD_TSP_DIVIDED_256			(0x00000800UL)
#define _CANFD_TSP_DIVIDED_512			(0x00000900UL)
#define _CANFD_TSP_DIVIDED_1024			(0x00000A00UL)
#define _CANFD_TSP_DIVIDED_2048			(0x00000B00UL)
#define _CANFD_TSP_DIVIDED_4096			(0x00000C00UL)
#define _CANFD_TSP_DIVIDED_8192			(0x00000D00UL)
#define _CANFD_TSP_DIVIDED_16384		(0x00000E00UL)
#define _CANFD_TSP_DIVIDED_32768		(0x00000F00UL)
//Payload Overflow Mode Select
#define _CANFD_CMPOC_0					(0x00000000UL) //No message is stored.
#define _CANFD_CMPOC_1					(0x00000020UL) //Messages are stored and payloads exceeding the buffer size are discarded.
//CAN Clock Source Select*2
#define _CANFD_DCS_0					(0x00000000UL) //clkc->Peripheral Clock(C_ISO_PERI2)
#define _CANFD_DCS_1					(0x00000010UL) //clk_xincan->RS-CANFD Closck(C-ISO_CANOSC)
//Mirror Function Enable
#define _CANFD_MME_DISABLE				(0xFFFFFFF7UL)
#define _CANFD_MME_ENABLE				(0x00000008UL)
//DLC Replacement Enable
#define _CANFD_DRE_DISABLE				(0xFFFFFFFBUL)
#define _CANFD_DRE_ENABLE				(0x00000004UL)
//DLC Check Enable
#define _CANFD_DCE_DISABLE				(0xFFFFFFFDUL)
#define _CANFD_DCE_ENABLE				(0x00000002UL)
//Transmit Priority Select
#define _CANFD_TPRI_ID_PRIORITY			(0x00000000UL)
#define _CANFD_TPRI_BUFFER_NUM_PRIORITY	(0x00000001UL)

//===============================RCFDCnCFDGCTR - Global Control Register
//Payload Overflow Interrupt Enable
#define _CANFD_CMPOFIE_DISABLE			(0xFFFFF7FFUL)
#define _CANFD_CMPOFIE_ENABLE			(0x00000800UL)
//Transmit History Buffer Overflow Interrupt Enable
#define _CANFD_THLEIE_DISABLE			(0xFFFFFBFFUL)
#define _CANFD_THLEIE_ENABLE			(0x00000400UL)
//FIFO Message Lost Interrupt Enable
#define _CANFD_MEIE_DISABLE				(0xFFFFFDFFUL)
#define _CANFD_MEIE_ENABLE				(0x00000200UL)
//DLC Error Interrupt Enable
#define _CANFD_DEIE_DISABLE				(0xFFFFFEFFUL)
#define _CANFD_DEIE_ENABLE				(0x00000100UL)
//Global Stop Mode
#define _CANFD_GSLPR_0					(0x00000000UL)//Other than global stop mode
#define _CANFD_GSLPR_GLOBAL_STOP		(0x00000004UL)//Global stop mode
//Global Mode Select
#define _CANFD_GMDC_GLOBAL_OPERATE		(0x00000000UL)
#define _CANFD_GMDC_GLOBAL_RESET		(0x00000001UL)
#define _CANFD_GMDC_GLOBAL_TEST			(0x00000002UL)

//===============================RCFDCnCFDGSTS - Global Status Register
#define _CANFD_GRAMINIT_COMPLETED		(0x00000000UL)
#define _CANFD_GRAMINIT_ONGOING			(0x00000008UL)
//#define _CANFD_GRAMINIT					(0x00000008UL)
#define _CANFD_GSLPSTS_STOP				(0x00000004UL)
#define _CANFD_GHLTSTS_TEST				(0x00000002UL)
#define _CANFD_GRSTSTS_RESET			(0x00000001UL)

//===============================RCFDCnCFDGTINTSTS0 - Global TX Interrupt Status Register 0
#define _CANFD_THIF3_REQ				(0x10000000UL)//Channel 3 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF3_REQ				(0x08000000UL)//Channel 3 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF3_REQ				(0x04000000UL)//Channel 3 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF3_REQ				(0x02000000UL)//Channel 3 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF3_REQ				(0x01000000UL)//Channel 3 Transmit Buffer Transmit Complete Interrupt Status Flag

#define _CANFD_THIF2_REQ				(0x00100000UL)//Channel 2 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF2_REQ				(0x00080000UL)//Channel 2 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF2_REQ				(0x00040000UL)//Channel 2 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF2_REQ				(0x00020000UL)//Channel 2 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF2_REQ				(0x00010000UL)//Channel 2 Transmit Buffer Interrupt Status Flag

#define _CANFD_THIF1_REQ				(0x00001000UL)//Channel 1 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF1_REQ				(0x00000800UL)//Channel 1 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF1_REQ				(0x00000400UL)//Channel 1 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF1_REQ				(0x00000200UL)//Channel 1 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF1_REQ				(0x00000100UL)//Channel 1 Transmit Buffer Interrupt Status Flag

#define _CANFD_THIF0_REQ				(0x00000010UL)//Channel 0 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF0_REQ				(0x00000008UL)//Channel 0 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF0_REQ				(0x00000004UL)//Channel 0 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF0_REQ				(0x00000002UL)//Channel 0 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF0_REQ				(0x00000001UL)//Channel 0 Transmit Buffer Interrupt Status Flag

//===============================RCFDCnCFDGTINTSTS1 - Global TX Interrupt Status Register 1
#define _CANFD_THIF7_REQ				(0x10000000UL)//Channel 7 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF7_REQ				(0x08000000UL)//Channel 7 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF7_REQ				(0x04000000UL)//Channel 7 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF7_REQ				(0x02000000UL)//Channel 7 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF7_REQ				(0x01000000UL)//Channel 7 Transmit Buffer Transmit Complete Interrupt Status Flag

#define _CANFD_THIF6_REQ				(0x00100000UL)//Channel 6 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF6_REQ				(0x00080000UL)//Channel 6 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF6_REQ				(0x00040000UL)//Channel 6 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF6_REQ				(0x00020000UL)//Channel 6 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF6_REQ				(0x00010000UL)//Channel 6 Transmit Buffer Interrupt Status Flag

#define _CANFD_THIF5_REQ				(0x00001000UL)//Channel 5 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF5_REQ				(0x00000800UL)//Channel 5 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF5_REQ				(0x00000400UL)//Channel 5 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF5_REQ				(0x00000200UL)//Channel 5 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF5_REQ				(0x00000100UL)//Channel 5 Transmit Buffer Interrupt Status Flag

#define _CANFD_THIF4_REQ				(0x00000010UL)//Channel 4 Transmit History Interrupt Status Flag
#define _CANFD_CFTIF4_REQ				(0x00000008UL)//Channel 4 Transmit/receive FIFO Transmit Interrupt Status Flag
#define _CANFD_TQIF4_REQ				(0x00000004UL)//Channel 4 Transmit Queue Interrupt Status Flag
#define _CANFD_TAIF4_REQ				(0x00000002UL)//Channel 4 Transmit Buffer Abort Interrupt Status Flag
#define _CANFD_TSIF4_REQ				(0x00000001UL)//Channel 4 Transmit Buffer Interrupt Status Flag

//================================RCFDCnCFDGFDCFG - Global FD Configuration Register

/**************************Details of Receive Rule-related Registers************************************/

//================================RCFDCnCFDGAFLECTR - Receive Rule Entry Control Register
//Receive Rule Table Write Enable
#define _CANFD_AFLDAE_DISABLE			(0xFFFFFEFFUL)
#define _CANFD_AFLDAE_ENABLE			(0x00000100UL)
//Receive Rule Table Page Number Configuration
#define _CANFD_AFLPN_SET(n)				(n)//page 0 ~ page 63

//================================RCFDCnCFDGAFLCFG0 - Receive Rule Configuration Register 0
#define _CANFD_RNC0_SET(n)				(n<<24) // 0~255, Number of Rules for Channel 0
#define _CANFD_RNC1_SET(n)				(n<<16) // 0~255, Number of Rules for Channel 1
#define _CANFD_RNC2_SET(n)				(n<<8) // 0~255, Number of Rules for Channel 2
#define _CANFD_RNC3_SET(n)				(n) // 0~255, Number of Rules for Channel 3
//================================RCFDCnCFDGAFLCFG1 - Receive Rule Configuration Register 1
#define _CANFD_RNC4_SET(n)				(n<<24) // 0~255, Number of Rules for Channel 4
#define _CANFD_RNC5_SET(n)				(n<<16) // 0~255, Number of Rules for Channel 5
#define _CANFD_RNC6_SET(n)				(n<<8) // 0~255, Number of Rules for Channel 6
#define _CANFD_RNC7_SET(n)				(n) // 0~255, Number of Rules for Channel 7

//================================RCFDCnCFDGAFLIDj Receive Rule ID Register
//IDE Select
#define _CANFD_GAFLIDE_STD_ID			(0x00000000UL)//Standard ID
#define _CANFD_GAFLIDE_EXT_ID			(0x80000000UL)//Extended ID
//RTR Select
#define _CANFD_GAFLRTR_DATA				(0x00000000UL)//Data frame
#define _CANFD_GAFLRTR_REMOTE			(0x40000000UL)//Remote frame
//Receive Rule Target Message Select
#define _CANFD_GAFLLB_OTHER				(0x00000000UL)//When a message transmitted from another CAN node is received
#define _CANFD_GAFLLB_OWN				(0x20000000UL)//When the own transmitted message is received
//Set the ID of the receive rule.
#define _CANFD_GAFLID_SET(ID)			(ID)// 0~28 bit For the standard ID, set the ID in bits b10 to b0 and set bits b28 to b11 to 0.

//================================RCFDCnCFDGAFLMj Receive Rule Mask Register
//IDE Mask
#define _CANFD_GAFLIDEM_IDE_CMP			(0x80000000UL)//The IDE bit is compared
//RTR Mask
#define _CANFD_GAFLRTRM_RTR_CMP			(0x40000000UL)//The RTR bit is compared.
//ID Mask
#define _CANFD_GAFLIDM_SET(ID)			(ID)// 0~28 bit,0: The corresponding ID bit is not compared. 1: The corresponding ID bit is compared.

//================================RCFDCnCFDGAFLP0_j - Receive Rule Pointer 0 Register
#define GAFLDLC_CHECK_DISABLE			(0x0UL)
#define GAFLDLC_1_BYTE					(0x1UL)
#define GAFLDLC_2_BYTE					(0x2UL)
#define GAFLDLC_3_BYTE					(0x3UL)
#define GAFLDLC_4_BYTE					(0x4UL)
#define GAFLDLC_5_BYTE					(0x5UL)
#define GAFLDLC_6_BYTE					(0x6UL)
#define GAFLDLC_7_BYTE					(0x7UL)
#define GAFLDLC_8_BYTE					(0x8UL)
#define GAFLDLC_12_BYTE					(0x9UL)
#define GAFLDLC_16_BYTE					(0xAUL)
#define GAFLDLC_20_BYTE					(0xBUL)
#define GAFLDLC_24_BYTE					(0xCUL)
#define GAFLDLC_32_BYTE					(0xDUL)
#define GAFLDLC_48_BYTE					(0xEUL)
#define GAFLDLC_64_BYTE					(0xFUL)

//================================RCFDCnCFDGAFLP1_j - Receive Rule Pointer 1 Register

/**************************Details of Receive Buffer-related Registers************************************/

//================================RCFDCnCFDRMNB - Receive Buffer Number Register
//Receive Buffer Payload Storage Size Select
#define _CANFD_RMPLS_8_BYTE				(0x00000000UL)
#define _CANFD_RMPLS_12_BYTE			(0x00000100UL)
#define _CANFD_RMPLS_16_BYTE			(0x00000200UL)
#define _CANFD_RMPLS_20_BYTE			(0x00000300UL)
#define _CANFD_RMPLS_24_BYTE			(0x00000400UL)
#define _CANFD_RMPLS_32_BYTE			(0x00000500UL)
#define _CANFD_RMPLS_48_BYTE			(0x00000600UL)
#define _CANFD_RMPLS_64_BYTE			(0x00000700UL)
//Receive Buffer Number Configuration
#define _CANFD_NRXMB_SET(m)				(m)//Set the number of receive buffers. Set a value of 0 to 128.

//================================RCFDCnCFDRMNDy - Receive Buffer New Data Register

//================================RCFDCnCFDRMIDq - Receive Buffer ID Register
//================================RCFDCnCFDRMPTRq - Receive Buffer Pointer Register
//================================RCFDCnCFDRMFDSTSq - Receive Buffer CAN FD Status Register
//--------------USE Canfd_REC_FrameType---------------------------------

//================================RCFDCnCFDRMDFb_q - Receive Buffer Data Field Register

/**************************Details of Receive FIFO Buffer-related Registers************************************/
//================================RCFDCnCFDRFCCx - Receive FIFO Buffer Configuration and Control Register
//Receive FIFO Interrupt Request Timing Selec
#define _CANFD_FIFO_INT_1_8				(0x00000000UL)//When FIFO is 1/8 full.
#define _CANFD_FIFO_INT_2_8				(0x00002000UL)//When FIFO is 2/8 full.
#define _CANFD_FIFO_INT_3_8				(0x00004000UL)//When FIFO is 3/8 full.
#define _CANFD_FIFO_INT_4_8				(0x00006000UL)//When FIFO is 4/8 full.
#define _CANFD_FIFO_INT_5_8				(0x00008000UL)//When FIFO is 5/8 full.
#define _CANFD_FIFO_INT_6_8				(0x0000A000UL)//When FIFO is 6/8 full.
#define _CANFD_FIFO_INT_7_8				(0x0000C000UL)//When FIFO is 7/8 full.
#define _CANFD_FIFO_INT_FULL			(0x0000E000UL)//When FIFO is full.
#define _CANFD_FIFO_INT_A_MSG			(0x00001000UL)//An interrupt occurs each time a message has been received.		
//Receive FIFO Buffer Depth Configuration
#define _CANFD_FIFO_BUF_DEP_0			(0x00000000UL)//0 messages
#define _CANFD_FIFO_BUF_DEP_4			(0x00000100UL)//4 messages
#define _CANFD_FIFO_BUF_DEP_8			(0x00000200UL)//8 messages
#define _CANFD_FIFO_BUF_DEP_16			(0x00000300UL)//16 messages
#define _CANFD_FIFO_BUF_DEP_32			(0x00000400UL)//32 messages
#define _CANFD_FIFO_BUF_DEP_48			(0x00000500UL)//48 messages
#define _CANFD_FIFO_BUF_DEP_64			(0x00000600UL)//64 messages
#define _CANFD_FIFO_BUF_DEP_128			(0x00000700UL)//128 messages
//Receive FIFO Buffer Payload Storage Size Select
#define _CANFD_RFPLS_8					(0x00000000UL)// 8 bytes
#define _CANFD_RFPLS_12					(0x00000010UL)// 12 bytes
#define _CANFD_RFPLS_16					(0x00000020UL)// 16 bytes
#define _CANFD_RFPLS_20					(0x00000030UL)// 20 bytes
#define _CANFD_RFPLS_24					(0x00000040UL)// 24 bytes
#define _CANFD_RFPLS_32					(0x00000050UL)// 32 bytes
#define _CANFD_RFPLS_48					(0x00000060UL)// 48 bytes
#define _CANFD_RFPLS_64					(0x00000070UL)// 64 bytes
//Receive FIFO Interrupt Enable
#define _CANFD_RFIE_DISABLE				(0xFFFFFFFDUL)
#define _CANFD_RFIE_ENABLE				(0x00000002UL)
//Receive FIFO Buffer Enable
#define _CANFD_RFE_DISABLE				(0xFFFFFFFEUL)
#define _CANFD_RFE_ENABLE				(0x00000001UL)

//================================RCFDCnCFDRFSTSx - Receive FIFO Buffer Status Register
//================================RCFDCnCFDRFPCTRx - Receive FIFO Buffer Pointer Control Register

//================================RCFDCnCFDRFIDx - Receive FIFO Buffer Access ID Register
//================================RCFDCnCFDRFPTRx - Receive FIFO Buffer Access Pointer Register
//================================RCFDCnCFDRFFDSTSx - Receive FIFO CAN FD Status Register

/**************************Transmit/Receive FIFO Buffer-related Registers************************************/
//=========================RCFDCnCFDCFCCk — Transmit/receive FIFO Buffer Configuration and Control Register
#define _CANFD_T_R_FIFO_DEPTH_0          (0x00000000UL)
#define _CANFD_T_R_FIFO_DEPTH_4          (0x00200000UL)
#define _CANFD_T_R_FIFO_DEPTH_8          (0x00400000UL)
#define _CANFD_T_R_FIFO_DEPTH_16         (0x00600000UL)
#define _CANFD_T_R_FIFO_DEPTH_32         (0x00800000UL)
#define _CANFD_T_R_FIFO_DEPTH_48         (0x00A00000UL)
#define _CANFD_T_R_FIFO_DEPTH_64         (0x00C00000UL)
#define _CANFD_T_R_FIFO_DEPTH_128        (0x00E00000UL)

#define _CANFD_T_R_CFTML_SET(m)			 (m<<16)//0~31

#define _CANFD_T_R_FIFO_IINT_1_8          (0x00000000UL)
#define _CANFD_T_R_FIFO_IINT_2_8          (0x00002000UL)
#define _CANFD_T_R_FIFO_IINT_3_8          (0x00004000UL)
#define _CANFD_T_R_FIFO_IINT_4_8          (0x00006000UL)
#define _CANFD_T_R_FIFO_IINT_5_8          (0x00008000UL)
#define _CANFD_T_R_FIFO_IINT_6_8          (0x0000A000UL)
#define _CANFD_T_R_FIFO_IINT_7_8          (0x0000C000UL)
#define _CANFD_T_R_FIFO_IINT_FULL         (0x0000E000UL)
#define _CANFD_T_R_FIFO_INT_A_MSG         (0x00001000UL)
//Transmit/Receive FIFO Interval Timer Resolution
//#define _CANFD_CFITR_
//Transmit/Receive FIFO Interval Timer Clock Source Select
#define _CANFD_CFITSS_FIFO_LINK            (0x00000400UL)
//Transmit/Receive FIFO Mode Select
#define _CANFD_T_R_FIFO_RECEIVE            (0x00000000UL)
#define _CANFD_T_R_FIFO_TRANSMIT           (0x00000100UL)
#define _CANFD_T_R_FIFO_GATEWAY            (0x00000200UL)
//Transmit/Receive FIFO Buffer Payload Storage Size Select
#define _CANFD_T_R_CFPLS_8                 (0x00000000UL)
#define _CANFD_T_R_CFPLS_12                (0x00000010UL)
#define _CANFD_T_R_CFPLS_16                (0x00000020UL)
#define _CANFD_T_R_CFPLS_20                (0x00000030UL)
#define _CANFD_T_R_CFPLS_24                (0x00000040UL)
#define _CANFD_T_R_CFPLS_32                (0x00000050UL)
#define _CANFD_T_R_CFPLS_48                (0x00000060UL)
#define _CANFD_T_R_CFPLS_64                (0x00000070UL)
//Transmit/Receive FIFO Transmit Interrupt Enable
#define _CANFD_CFTXIE_DISABLE				(0xFFFFFFFBUL)
#define _CANFD_CFTXIE_ENABLE				(0x00000004UL)
//Transmit/Receive FIFO Receive Interrupt Enable
#define _CANFD_CFRXIE_DISABLE				(0xFFFFFFFDUL)
#define _CANFD_CFRXIE_ENABLE				(0x00000002UL)
//Transmit/Receive FIFO Buffer Enable
#define _CANFD_CFE_DISABLE				    (0xFFFFFFFEUL)
#define _CANFD_CFE_ENABLE				    (0x00000001UL)

/**************************Details of FIFO Status-related Registers************************************/

/**************************Details of FIFO DMA-related Registers************************************/

/**************************Details of Transmit Buffer-related Registers************************************/
//--------------USE Canfd_FrameType---------------------------------

//RCFDCnCFDTMSTSp - Transmit Buffer Status Register (p = 0 to 255)
#define _CANFD_TRANSMIT_REQ             (0x08)
#define _CANFD_TRANSMIT_RESULT          (0x06)
#define _CANFD_TRANSMIT_STATUS          (0x01)

//RCFDCnCFDTMPTRp - Transmit Buffer Pointer Register (p = 0 to 255)
#define TMDLC_0_BYTE			        (0x0UL)
#define TMDLC_1_BYTE					(0x1UL)
#define TMDLC_2_BYTE					(0x2UL)
#define TMDLC_3_BYTE					(0x3UL)
#define TMDLC_4_BYTE					(0x4UL)
#define TMDLC_5_BYTE					(0x5UL)
#define TMDLC_6_BYTE					(0x6UL)
#define TMDLC_7_BYTE					(0x7UL)
#define TMDLC_8_BYTE					(0x8UL)
#define TMDLC_12_BYTE					(0x9UL)
#define TMDLC_16_BYTE					(0xAUL)
#define TMDLC_20_BYTE					(0xBUL)
#define TMDLC_24_BYTE					(0xCUL)
#define TMDLC_32_BYTE					(0xDUL)
#define TMDLC_48_BYTE					(0xEUL)
#define TMDLC_64_BYTE					(0xFUL)

//RCFDCnCFDTMFDCTRp - Transmit Buffer CAN FD Configuration Register

#define CANFD_CLASSICAL_FRAME           0
#define CANFD_CANFD_FRAME               1

#define TMBRS_BITRATE_NOT_CHANGE        0
#define TMBRS_BITRATE_CHANGE            1

#define TMESI_ERR_ACTIVE                0
#define TMESI_ERR_PASSIVE               1

/**************************Details of Test-related Registers************************************/
//================================RCFDCnCFDGTSTCFG - Global Test Configuration Register

#define _CANFD_RTMPS(m)					(m<<16)

#define _CANFD_C7ICBCE_DISABLE			(0xFFFFFF7FUL)
#define _CANFD_C7ICBCE_ENABLE			(0x00000080UL)

#define _CANFD_C6ICBCE_DISABLE			(0xFFFFFFBFUL)
#define _CANFD_C6ICBCE_ENABLE			(0x00000040UL)

#define _CANFD_C5ICBCE_DISABLE			(0xFFFFFFDFUL)
#define _CANFD_C5ICBCE_ENABLE			(0x00000020UL)

#define _CANFD_C4ICBCE_DISABLE			(0xFFFFFFEFUL)
#define _CANFD_C4ICBCE_ENABLE			(0x00000010UL)

#define _CANFD_C3ICBCE_DISABLE			(0xFFFFFFF7UL)
#define _CANFD_C3ICBCE_ENABLE			(0x00000008UL)

#define _CANFD_C2ICBCE_DISABLE			(0xFFFFFFFBUL)
#define _CANFD_C2ICBCE_ENABLE			(0x00000004UL)

#define _CANFD_C1ICBCE_DISABLE			(0xFFFFFFFDUL)
#define _CANFD_C1ICBCE_ENABLE			(0x00000002UL)

#define _CANFD_C0ICBCE_DISABLE			(0xFFFFFFFEUL)
#define _CANFD_C0ICBCE_ENABLE			(0x00000001UL)

//================================RCFDCnCFDGTSTCTR - Global Test Control Register

#define _CANFD_RTME_ENABLED				(0x00000004UL)

#define _CANFD_ICBCTME_ENABLED			(0x00000001UL)

//RCFDCnCFDGLOCKK - Global Lock Key Register


#define CAN0FD_STANDARD_ID			0
#define CAN0FD_EXTENDED_ID			1

#define CAN0FD_DATA_FRAME			0
#define CAN0FD_REMOTE_FRAME			1



/* ---- bit value ---- */
#define CAN_SET                             1U
#define CAN_CLR                             0U


/* ---- function return value ---- */
#define CAN_RTN_OK                          0U
#define CAN_RTN_FIFO_FULL                   1U
#define CAN_RTN_BUFFER_EMPTY                2U
#define CAN_RTN_ERR                         255U

#define CAN_TRANSMIT_BUFFER_NUM             32
#define CAN_TR_FIFO_PER_CH_NUM              3
#define CAN_TR_FIFO_RX_IDX                  0 // 3 TRx_fifo per channel,set this value 0~2,for select one TRx_fifo as the channel receive fifo

#define RX_RULE_PAGE_NUM             (64) /* Max rx rule page number */
#define PER_PAGE_RULE_NUM            (16) /* Max number of rules per page */
#define RX_RULE_NUM_MAX              (RX_RULE_PAGE_NUM * PER_PAGE_RULE_NUM) /* Max Rx Rule number, 64(page)*16(rule) */
#define CH_RULE_NUM_MAX              (255) /* Max rx rule number of per channel can allocatable */

/***********************************************************************************************************************
Typedef definitions
***********************************************************************************************************************/
typedef struct {
	uint8_t Rule_Num_Ch0;
	uint8_t Rule_Num_Ch1;
	uint8_t Rule_Num_Ch2;
	uint8_t Rule_Num_Ch3;
	uint8_t Rule_Num_Ch4;
	uint8_t Rule_Num_Ch5;
	uint8_t Rule_Num_Ch6;
	uint8_t Rule_Num_Ch7;
} enCanChRxRuleNumType;

typedef struct {
	uint32_t ID; //28 to 0
	uint32_t IDMask; //28 to 0
} Canfd_RxRuleType;

typedef union {
	uint32_t Word[4];
	struct {
		//RCFDCnCFDGAFLIDj
		uint32_t GAFLID : 29;
		uint32_t GAFLLB : 1;
		uint32_t GAFLRTR : 1;
		uint32_t GAFLIDE : 1;
		//RCFDCnCFDGAFLMj
		uint32_t GAFLIDM : 29;
		uint32_t Reserved0 : 1;
		uint32_t GAFLRTRM : 1;
		uint32_t GAFLIDEM : 1;
		//RCFDCnCFDGAFLP0_j
		uint32_t GAFLDLC : 4;
		uint32_t Reserved1 : 4;
		uint32_t GAFLRMDP : 7;
		uint32_t GAFLRMV : 1;
		uint32_t GAFLPTR : 16;
		//RCFDCnCFDGAFLP1_j
		uint32_t GAFLFDP_x : 8;
		uint32_t GAFLFDP_k : 24;
	} Bits;
} stCanRxRuleRegType;

/* ---- CANFD frame ----- */
typedef struct {
	uint32_t ID : 29;
	uint32_t THLEN : 1; // use in tx,when rx is Reserved
	uint32_t RTR : 1;
	uint32_t IDE : 1;
	
	uint32_t TS : 16;
	uint32_t LBL : 8;
	uint32_t res0 : 4;
	uint32_t DLC : 4;
	
	uint32_t ESI : 1;
	uint32_t BRS : 1;
	uint32_t FDF : 1;
	uint32_t res1 : 29;
	
	uint8_t DB[ 64 ];
} Canfd_FrameType;

typedef enum {
	RS_CAN0 = 0,
	RS_CAN1,
	RS_CAN2,
	RS_CAN3,
	RS_CAN4,
	RS_CAN5,
	RS_CAN6,
	RS_CAN7,
	
	RS_CAN_MAX,
} enCanType;

typedef enum {
	RX_FIFO0 = 0,
	RX_FIFO1,
	RX_FIFO2,
	RX_FIFO3,
	RX_FIFO4,
	RX_FIFO5,
	RX_FIFO6,
	RX_FIFO7,
	
	RX_FIFO_MAX,
} enCanRxFifoType;

typedef struct {
	uint8_t active;
	uint32_t NCFG;
	uint32_t DCFG;
	uint8_t RxRuleNum;
} enCanChType;

/*
NBitRate  :仲裁域波特率
NSampleRate :仲裁域采样率
DBitRate ：数据域波特率
DSampleRate：数据域采样率
*/
typedef struct {
	uint32_t NBitRate;
	uint8_t NSampleRate;
	uint32_t DBitRate;
	uint8_t DSampleRate;
} stCanChInitType;

/* ---- CAN function return ---- */
typedef uint8_t r_CANRtn_t;

/********************************************************************************
**  Function define
******************************************************************************/
void R_RSCAN0FD_GlobleInit(void);
void R_RSCANFD_GlobleOperating(void);
void R_RSCAN0FD_ChannelInit(enCanType ch, const stCanChInitType *ch_int);
void R_RSCAN0FD_ChannelCommunication(enCanType ch);

void R_RSCAN0FD_SetRxInterrupt(enCanType ch, bool ctrl);
void R_RSCAN0FD_SetTxInterrupt(enCanType ch, bool ctrl);

enCanRxFifoType R_RSCANFD_RxFIFOFindNum(void);
void R_RSCANFD_RxFIFOInit(enCanRxFifoType FifoNum);
void R_RSCANFD_RxFIFOEnable(enCanRxFifoType FifoNum);
bool R_RSCANFD_RxFIFOEmptyFlag(enCanRxFifoType FifoNum);
bool R_RSCANFD_RxFIFOFullFlag(enCanRxFifoType FifoNum);
void R_RSCANFD_RxFIFOClearIrq(enCanRxFifoType FifoNum);
void R_RSCANFD_RxFIFOBufferRead(enCanRxFifoType FifoNum, Canfd_FrameType *pFrame);

void R_RSCANFD_TRxFIFOInitReceiveMode(enCanType ch);
void R_RSCANFD_TRxFIFOEnable(enCanType ch);
bool R_RSCANFD_TRxFIFOEmptyFlag(enCanType ch);
bool R_RSCANFD_TRxFIFOFullFlag(enCanType ch);
void R_RSCANFD_TRxFIFOClearIrq(enCanType ch);
void R_RSCANFD_TRxFIFOBufferRead(enCanType ch, Canfd_FrameType *pFrame);

void R_RSCANFD_TxQueueInit(enCanType ch);
void R_RSCANFD_TxQueueEnable(enCanType ch);
bool R_RSCANFD_TxQueueEmptyFlag(enCanType ch);
bool R_RSCANFD_TxQueueFullFlag(enCanType ch);
void R_RSCANFD_TxQueueClearIrq(enCanType ch);
void R_RSCAN0FD_TxQueueSend(enCanType ch, const Canfd_FrameType *pFrame);

r_CANRtn_t R_RSCAN0FD_TxBuffSend(enCanType ch, const Canfd_FrameType *pFrame);
bool R_RSCAN0FD_TxBuffTransmitStatus(enCanType ch);
void R_RSCAN0FD_TxBuffClearIrq(enCanType ch);

uint8_t R_RSCAN0FD_GetRealDLC(Canfd_FrameType FramInfo);
void R_RSCAN0FD_SetFrameDLC(Canfd_FrameType *pFramInfo, uint8_t DataDlc);

void R_RSCANFD_SetRxRule(const enCanChRxRuleNumType *ch_rx_rule_num, const Canfd_RxRuleType *rx_rule_table);

#endif /* R_RSCANFD_H */

