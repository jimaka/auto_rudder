/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_rscanfd.c                                                     */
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
/*                                                                           */
/* Source code for RSCAN-FD functions.                                       */
/*                                                                           */
/*===========================================================================*/

/*===========================================================================*/
/* Includes */
/*===========================================================================*/
#include "r_rscanfd.h"
#include "r_port.h"

/*===========================================================================*/
/* Variables */
/*===========================================================================*/

/*===========================================================================*/
/* Functions */
/*===========================================================================*/

/*****************************************************************************
** Function:    R_RSCAN0FD_GlobleInit
** Description: Configures
** Parameter:   None
** Return:      None
******************************************************************************/
void R_RSCAN0FD_GlobleInit(void)
{
	volatile uint32_t *CFDCmSTS_Reg;
	volatile uint32_t *CFDCFCCk_Reg;
	
	/* Set CMPOFIE,THLEIE,MEIE,DEIE disabled*/
	RSCFD0CFDGCTR &= 0xfffff0ff;
	/* switch mode to CANFD mode,reset the main registers */
	RSCFD0CFDGCTR = 0x00000005;
	
	/* Wait while CAN RAM initialization is ongoing */
	while ((RSCFD0CFDGSTS & _CANFD_GRAMINIT_ONGOING)) ;
	
	/* Switch to global/channel reset mode */
	RSCFD0CFDGCTR &= 0xfffffffb;	//set the 3rd bit to 0 -- clear CSLPR to 0	from STOP MODE to RESET mode
	RSCFD0CFDGCTR |= 0x00000001u;  //GMDC[1:0]BIT = 01B  ---ensure from global operation mode to reset mode
	
	while (RSCFD0CFDGSTS != _CANFD_GRSTSTS_RESET);
	
	/*ID priority,DLC check is disabled,clkc as CAN clock--PPLLCLK2, overflow stored, */
	RSCFD0CFDGCFG = _CANFD_TSSS_1 | _CANFD_TSP_NOT_DIVIDED | _CANFD_CMPOC_1; //0x00001020;	 //0B 0001 0000 0010 0000
}

/*****************************************************************************
** Function:    R_RSCANFD_GlobleOperating
** Description: Configures
** Parameter:   None
** Return:      None
******************************************************************************/
void R_RSCANFD_GlobleOperating(void)
{
	/* If GlobalChannel in halt or reset mode */
	if (RSCFD0CFDGSTS & 0x03) {
		RSCFD0CFDGCTR &= 0xfffffffc; //Switch to communication mode
		while ((RSCFD0CFDGSTS & 0x02) == 2) {
			/* While halt mode */
		}
		while ((RSCFD0CFDGSTS & 0x01) == 1) {
			/* While reset mode */
		}
	}
}

/******************************************************************************
** Function:    R_RSCAN0FD_ChannelInit
** Description: Set Channel TP & init gpio
** Parameter:   NBitRate  :仲裁域波特率
**              NSampleRate :仲裁域采样率
**              DBitRate ：数据域波特率
**              DSampleRate：数据域采样率
** Return:      None
******************************************************************************/
void R_RSCAN0FD_ChannelInit(enCanType ch, const stCanChInitType *ch_int)
{
	//init io function
	switch (ch) {
		case RS_CAN0: {
			
			break;
		}
		case RS_CAN1: {
			
			break;
		}
		case RS_CAN2: {
			R_PORT_SetAltFunc(Port11, 15, R_Io_Alt1);   /* CAN2 RX */
			R_PORT_SetGpioDirection(Port11, 15, R_IoInput);
			R_PORT_SetAltFunc(Port12, 0, R_Io_Alt1);   /* CAN2 TX*/
			R_PORT_SetGpioDirection(Port12, 0, R_IoOutput);
			
			break;
		}
		case RS_CAN3: {
//			R_PORT_SetAltFunc(Port1, 2, R_Io_Alt1);   /* CAN3 RX */
//			R_PORT_SetGpioDirection(Port1, 2, R_IoInput);
//			R_PORT_SetAltFunc(Port1, 3, R_Io_Alt1);   /* CAN3 TX*/
//			R_PORT_SetGpioDirection(Port1, 3, R_IoOutput);
			break;
		}
		case RS_CAN4: {
			R_PORT_SetAltFunc(Port1, 12, R_Io_Alt1);  /* CAN4 RX*/
			R_PORT_SetGpioDirection(Port1, 12, R_IoInput);
			R_PORT_SetAltFunc(Port1, 13, R_Io_Alt1);  /* CAN4 TX */
			R_PORT_SetGpioDirection(Port1, 13, R_IoOutput);
			break;
		}
		case RS_CAN5: {
			
			break;
		}
		case RS_CAN6: {
			R_PORT_SetAltFunc(Port20, 0, R_Io_Alt3);  /* CAN6 RX*/
			R_PORT_SetGpioDirection(Port20, 0, R_IoInput);
			R_PORT_SetAltFunc(Port20, 1, R_Io_Alt3);  /* CAN6 TX */
			R_PORT_SetGpioDirection(Port20, 1, R_IoOutput);
			break;
		}
		case RS_CAN7: {
			
			break;
		}
		default: {
			
			break;
		}
	}
	
	volatile uint32_t *CFDCmCTR_Reg = (volatile uint32_t *)&RSCFD0CFDC0CTR + (0x10 * ch) / 4;
	
	(*CFDCmCTR_Reg) &= 0xfffffffb; // switch to reset mode
	
	volatile uint32_t *CFDCmFDCFG_Reg = (volatile uint32_t *)&RSCFD0CFDC0FDCFG + (0x20 * ch) / 4;
	
	(*CFDCmFDCFG_Reg) |= 0x00050200; //TDC enable, 5 offset with measurement
	(*CFDCmFDCFG_Reg) |= 0x08000000; //enable CH0 TX buffer merged mode
	
	uint32_t fclk, NTSEG1, NTSEG2, NSJW, NBRP;
	uint32_t DSJW, DTSEG1, DTSEG2, DBRP;
	uint8_t i = 0;
	//BitRate = 40M/(1+TSEG1+TSEG2);
	//SampleRate/100 = TSEG1/(1+TSEG1+TSEG2);
//    NTSEG1 = (400k*SampleRate)/BitRate - 1;
//    NTSEG2 = (40M-400K*SampleRate)/BitRate;

	fclk = 40000000;//后续能获取到具体时钟，这里可以填相应时钟源
	
	//计算仲裁域波特率
	do {
		NBRP = i;
		NTSEG1 = (fclk * ch_int->NSampleRate) / (ch_int->NBitRate * 100 * (NBRP + 1)) - 1;
		NTSEG2 = (fclk - (fclk / 100) * ch_int->NSampleRate) / (ch_int->NBitRate * (NBRP + 1));
		NSJW = NTSEG2;
		i++;
		while ((fclk % (i + 1))) { //确保时钟分频后是整数,更准确，也方便计算
			i++;
		}
	} while ((NTSEG2 > 32) || (NTSEG1 > 128));
	
	//计算数据域波特率-只在CANFD协议下使用
	i = 0;
	do {
		DBRP = i;
		DTSEG1 = (fclk * ch_int->DSampleRate) / (ch_int->DBitRate * 100 * (DBRP + 1)) - 1;
		DTSEG2 = (fclk - (fclk / 100) * ch_int->DSampleRate) / (ch_int->DBitRate * (DBRP + 1));
		DSJW = DTSEG2;
		i++;
		while ((fclk % (i + 1))) { //确保时钟分频后是整数,更准确，也方便计算
			i++;
		}
	} while ((DTSEG2 > 8) || (DTSEG1 > 16));
	
	volatile uint32_t *CFDCmNCFG_Reg = (volatile uint32_t *)&RSCFD0CFDC0NCFG + (0x10 * ch) / 4;
	volatile uint32_t *CFDCmDCFG_Reg = (volatile uint32_t *)&RSCFD0CFDC0DCFG + (0x20 * ch) / 4;
	
	*CFDCmNCFG_Reg = _CANFD_NTSEG2_TQ(NTSEG2) | _CANFD_NTSEG1_TQ(NTSEG1) | _CANFD_NSJW_TQ(NSJW) | _CANFD_NBRP(NBRP);
	*CFDCmDCFG_Reg = _CANFD_DSJW_TQ(DSJW) | _CANFD_DTSEG2_TQ(DTSEG2) | _CANFD_DTSEG1_TQ(DTSEG1) | _CANFD_DBRP(DBRP);
	
	R_RSCANFD_TRxFIFOInitReceiveMode(ch);
	R_RSCANFD_TxQueueInit(ch);
}

/*****************************************************************************
** Function:    R_RSCAN0FD_ChannelCommunication
** Description: Configures
** Parameter:   None
** Return:      None
******************************************************************************/
void R_RSCAN0FD_ChannelCommunication(enCanType ch)
{
	volatile uint32_t *CFDCmCTR_Reg = (volatile uint32_t *)&RSCFD0CFDC0CTR + (0x10 * ch) / 4;
	volatile uint32_t *CFDCmSTS_Reg = (volatile uint32_t *)&RSCFD0CFDC0STS + (0x10 * ch) / 4;
	
	/* If Channel0/3 in halt or reset mode */
	if ((*CFDCmSTS_Reg) & 0x03) {
		(*CFDCmCTR_Reg) &= 0xfffffffc;	 //Switch to communication mode
		while (((*CFDCmSTS_Reg) & 0x02) == 2) {
			/* While halt mode */
		}
		while (((*CFDCmSTS_Reg) & 0x01) == 1) {
			/* While reset mode */
		}
	}
	R_RSCANFD_TRxFIFOEnable(ch);
	R_RSCANFD_TxQueueEnable(ch);
	
	R_RSCAN0FD_SetRxInterrupt(ch, true);
	R_RSCAN0FD_SetTxInterrupt(ch, true);
}

/*****************************************************************************
** Function:    R_RSCAN0FD_SetRxInterrupt
** Description: Configures
** Parameter:   None
** Return:      None
******************************************************************************/
void R_RSCAN0FD_SetRxInterrupt(enCanType ch, bool ctrl)
{
	switch (ch) {
		case RS_CAN0:
			// INTC2EIMK199 = 0x01; // INTC1.ICRCAN0REC.BIT.MKRCAN0REC = 0x01;
			// INTC1.ICRCAN0REC.BIT.RFRCAN0REC = 0;
			// if (ctrl == true) {
			// 	INTC1.ICRCAN0REC.BIT.TBRCAN0REC = 0x1;
			// 	INTC1.ICRCAN0REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC1.ICRCAN0REC.BIT.RFRCAN0REC = 0;
			// 	INTC1.ICRCAN0REC.BIT.MKRCAN0REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN1:
			// INTC2.ICRCAN1REC.BIT.MKRCAN1REC = 0x01;
			// INTC2.ICRCAN1REC.BIT.RFRCAN1REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN1REC.BIT.TBRCAN1REC = 0x1;
			// 	INTC2.ICRCAN1REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN1REC.BIT.RFRCAN1REC = 0;
			// 	INTC2.ICRCAN1REC.BIT.MKRCAN1REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN2:
			// INTC2.ICRCAN2REC.BIT.MKRCAN2REC = 0x01;
			// INTC2.ICRCAN2REC.BIT.RFRCAN2REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN2REC.BIT.TBRCAN2REC = 0x1;
			// 	INTC2.ICRCAN2REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN2REC.BIT.RFRCAN2REC = 0;
			// 	INTC2.ICRCAN2REC.BIT.MKRCAN2REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN3:
			// INTC2.ICRCAN3REC.BIT.MKRCAN3REC = 0x01;
			// INTC2.ICRCAN3REC.BIT.RFRCAN3REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN3REC.BIT.TBRCAN3REC = 0x1;
			// 	INTC2.ICRCAN3REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN3REC.BIT.RFRCAN3REC = 0;
			// 	INTC2.ICRCAN3REC.BIT.MKRCAN3REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN4:
			// INTC2.ICRCAN4REC.BIT.MKRCAN4REC = 0x01;
			// INTC2.ICRCAN4REC.BIT.RFRCAN4REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN4REC.BIT.TBRCAN4REC = 0x1;
			// 	INTC2.ICRCAN4REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN4REC.BIT.RFRCAN4REC = 0;
			// 	INTC2.ICRCAN4REC.BIT.MKRCAN4REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN5:
			// INTC2.ICRCAN5REC.BIT.MKRCAN5REC = 0x01;
			// INTC2.ICRCAN5REC.BIT.RFRCAN5REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN5REC.BIT.TBRCAN5REC = 0x1;
			// 	INTC2.ICRCAN5REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN5REC.BIT.RFRCAN5REC = 0;
			// 	INTC2.ICRCAN5REC.BIT.MKRCAN5REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN6:
			// INTC2.ICRCAN6REC.BIT.MKRCAN6REC = 0x01;
			// INTC2.ICRCAN6REC.BIT.RFRCAN6REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN6REC.BIT.TBRCAN6REC = 0x1;
			// 	INTC2.ICRCAN6REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN6REC.BIT.RFRCAN6REC = 0;
			// 	INTC2.ICRCAN6REC.BIT.MKRCAN6REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN7:
			// INTC2.ICRCAN7REC.BIT.MKRCAN7REC = 0x01;
			// INTC2.ICRCAN7REC.BIT.RFRCAN7REC = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN7REC.BIT.TBRCAN7REC = 0x1;
			// 	INTC2.ICRCAN7REC.UINT16 &= (0x00CDU);   //_INT_PRIORITY_LEVEL13
			// 	INTC2.ICRCAN7REC.BIT.RFRCAN7REC = 0;
			// 	INTC2.ICRCAN7REC.BIT.MKRCAN7REC = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		default:
			break;
	}
}

/*****************************************************************************
** Function:    R_RSCAN0FD_SetTxInterrupt
** Description: Configures
** Parameter:   None
** Return:      None
******************************************************************************/
void R_RSCAN0FD_SetTxInterrupt(enCanType ch, bool ctrl)
{
	switch (ch) {
		case RS_CAN0:
			// INTC1.ICRCAN0TRX.BIT.MKRCAN0TRX = 0x01;
			// INTC1.ICRCAN0TRX.BIT.RFRCAN0TRX = 0;
			// if (ctrl == true) {
			// 	INTC1.ICRCAN0TRX.BIT.TBRCAN0TRX = 0x1;
			// 	INTC1.ICRCAN0TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC1.ICRCAN0TRX.BIT.RFRCAN0TRX = 0;
			// 	INTC1.ICRCAN0TRX.BIT.MKRCAN0TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN1:
			// INTC2.ICRCAN1TRX.BIT.MKRCAN1TRX = 0x01;
			// INTC2.ICRCAN1TRX.BIT.RFRCAN1TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN1TRX.BIT.TBRCAN1TRX = 0x1;
			// 	INTC2.ICRCAN1TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN1TRX.BIT.RFRCAN1TRX = 0;
			// 	INTC2.ICRCAN1TRX.BIT.MKRCAN1TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN2:
			// INTC2.ICRCAN2TRX.BIT.MKRCAN2TRX = 0x01;
			// INTC2.ICRCAN2TRX.BIT.RFRCAN2TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN2TRX.BIT.TBRCAN2TRX = 0x1;
			// 	INTC2.ICRCAN2TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN2TRX.BIT.RFRCAN2TRX = 0;
			// 	INTC2.ICRCAN2TRX.BIT.MKRCAN2TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN3:
			// INTC2.ICRCAN3TRX.BIT.MKRCAN3TRX = 0x01;
			// INTC2.ICRCAN3TRX.BIT.RFRCAN3TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN3TRX.BIT.TBRCAN3TRX = 0x1;
			// 	INTC2.ICRCAN3TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN3TRX.BIT.RFRCAN3TRX = 0;
			// 	INTC2.ICRCAN3TRX.BIT.MKRCAN3TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN4:
			// INTC2.ICRCAN4TRX.BIT.MKRCAN4TRX = 0x01;
			// INTC2.ICRCAN4TRX.BIT.RFRCAN4TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN4TRX.BIT.TBRCAN4TRX = 0x1;
			// 	INTC2.ICRCAN4TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN4TRX.BIT.RFRCAN4TRX = 0;
			// 	INTC2.ICRCAN4TRX.BIT.MKRCAN4TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN5:
			// INTC2.ICRCAN5TRX.BIT.MKRCAN5TRX = 0x01;
			// INTC2.ICRCAN5TRX.BIT.RFRCAN5TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN5TRX.BIT.TBRCAN5TRX = 0x1;
			// 	INTC2.ICRCAN5TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN5TRX.BIT.RFRCAN5TRX = 0;
			// 	INTC2.ICRCAN5TRX.BIT.MKRCAN5TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN6:
			// INTC2.ICRCAN6TRX.BIT.MKRCAN6TRX = 0x01;
			// INTC2.ICRCAN6TRX.BIT.RFRCAN6TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN6TRX.BIT.TBRCAN6TRX = 0x1;
			// 	INTC2.ICRCAN6TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN6TRX.BIT.RFRCAN6TRX = 0;
			// 	INTC2.ICRCAN6TRX.BIT.MKRCAN6TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		case RS_CAN7:
			// INTC2.ICRCAN7TRX.BIT.MKRCAN7TRX = 0x01;
			// INTC2.ICRCAN7TRX.BIT.RFRCAN7TRX = 0;
			// if (ctrl == true) {
			// 	INTC2.ICRCAN7TRX.BIT.TBRCAN7TRX = 0x1;
			// 	INTC2.ICRCAN7TRX.UINT16 &= (0x00CEU);   //_INT_PRIORITY_LEVEL14
			// 	INTC2.ICRCAN7TRX.BIT.RFRCAN7TRX = 0;
			// 	INTC2.ICRCAN7TRX.BIT.MKRCAN7TRX = 0x0; //_INT_PROCESSING_ENABLED
			// }
			break;
		default:
			break;
	}
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOFindNum
** Description: This code shows how to fine Rx FIFO buffer has unread msg
** Parameter:
** Return:      fifo num
******************************************************************************/
enCanRxFifoType R_RSCANFD_RxFIFOFindNum(void)
{
	uint8_t i = 0;
	volatile uint32_t *CFDRFSTSx_Reg = (volatile uint32_t *)&RSCFD0CFDRFSTS0;
	for (i = 0; i < RX_FIFO_MAX; i++) {
		CFDRFSTSx_Reg = (volatile uint32_t *)&RSCFD0CFDRFSTS0 + ((0x04 * i) / 4);
		if (((*CFDRFSTSx_Reg) & 0x00000008) == 0x8) //clear interrupt request.
			*CFDRFSTSx_Reg &= 0xFFFFFFF7;
		if (((*CFDRFSTSx_Reg) & 0x00000001) == 0x0)
			break;
	}
	
	return (enCanRxFifoType)i;
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOInit
** Description: This code use to init the Rx FIFO
** Parameter:   enCanRxFifoType FifoNum - the current RxFIFO number
** Return:      void
******************************************************************************/
void R_RSCANFD_RxFIFOInit(enCanRxFifoType FifoNum)
{
	/*Receive FIFO buffer setting*/
	volatile uint32_t *CFDRFCCx_Reg = (volatile uint32_t *)&RSCFD0CFDRFCC0 + (0x04*FifoNum)/4;
	
	//128 buffer depth, 64 data length, FIFO 0 interrupt is enabled
	*CFDRFCCx_Reg = _CANFD_FIFO_INT_A_MSG | _CANFD_FIFO_BUF_DEP_128 | _CANFD_RFPLS_64 | _CANFD_RFIE_ENABLE;
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOEnable
** Description: This code use to enable the Rx FIFO
** Parameter:   enCanRxFifoType FifoNum - the current RxFIFO number
** Return:      void
******************************************************************************/
void R_RSCANFD_RxFIFOEnable(enCanRxFifoType FifoNum)
{
	/*Receive FIFO buffer setting*/
	volatile uint32_t *CFDRFCCx_Reg = (volatile uint32_t *)&RSCFD0CFDRFCC0 + (0x04*FifoNum)/4;
	
	*CFDRFCCx_Reg |= _CANFD_RFE_ENABLE;
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOEmptyFlag
** Description: This code shows the Rx FIFO is empty or not
** Parameter:   enCanRxFifoType FifoNum - the current RxFIFO number
** Return:      true:Empty      false:Not Empty
******************************************************************************/
bool R_RSCANFD_RxFIFOEmptyFlag(enCanRxFifoType FifoNum)
{
	volatile uint32_t *CFDRFSTSx_Reg = (volatile uint32_t *)&RSCFD0CFDRFSTS0 + (0x04 * FifoNum) / 4;
	
	return (((*CFDRFSTSx_Reg) & 0x00000001) == 0x00000001);
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOFullFlag
** Description: This code shows the Rx FIFO is full or not
** Parameter:   enCanRxFifoType FifoNum - the current RxFIFO number
** Return:      true:Full      false:Not Full
******************************************************************************/
bool R_RSCANFD_RxFIFOFullFlag(enCanRxFifoType FifoNum)
{
	volatile uint32_t *CFDRFSTSx_Reg = (volatile uint32_t *)&RSCFD0CFDRFSTS0 + (0x04 * FifoNum) / 4;
	
	return (((*CFDRFSTSx_Reg) & 0x00000002) == 0x00000002);
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOClearIrq
** Description: This code use to clear the Rx FIFO interrupt flag
** Parameter:   enCanRxFifoType FifoNum - the current RxFIFO number
** Return:      void
******************************************************************************/
void R_RSCANFD_RxFIFOClearIrq(enCanRxFifoType FifoNum)
{
	volatile uint32_t *CFDRFSTSx_Reg = (volatile uint32_t *)&RSCFD0CFDRFSTS0 + (0x04 * FifoNum) / 4;
	
	*CFDRFSTSx_Reg &= 0xFFFFFFF7;
}

/*****************************************************************************
** Function:    R_RSCANFD_RxFIFOBufferRead
** Description: This code shows how to read message from Rx FIFO buffer
** Parameter:   Canfd_FrameType* pFrame - the data will be stored to
** Return:      void
******************************************************************************/
void R_RSCANFD_RxFIFOBufferRead(enCanRxFifoType FifoNum, Canfd_FrameType *pFrame)
{
	volatile uint32_t *CFDRFIDx_Reg = (volatile uint32_t *)&RSCFD0CFDRFID0 + (0x80 * FifoNum) / 4;
	volatile uint32_t *CFDRFPCTRx_Reg = (volatile uint32_t *)&RSCFD0CFDRFPCTR0 + (0x04 * FifoNum) / 4;
	
	*pFrame = *(Canfd_FrameType *)(CFDRFIDx_Reg);
	(*CFDRFPCTRx_Reg) |= 0xFF;
}

/*****************************************************************************
** Function:    R_RSCANFD_TRxFIFOInitReceiveMode
** Description: This code use to init the TRx FIFO
** Parameter:   enCanType ch - the current channel number
** Return:      void
******************************************************************************/
void R_RSCANFD_TRxFIFOInitReceiveMode(enCanType ch)
{
	/*Receive FIFO buffer setting*/
	volatile uint32_t *CFDCFCCk_Reg = (volatile uint32_t *)&RSCFD0CFDCFCC0 + (0x04 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	
	//128 buffer depth, 64 data length, FIFO 0 interrupt is enabled
	*CFDCFCCk_Reg = _CANFD_T_R_FIFO_DEPTH_128 | _CANFD_T_R_FIFO_INT_A_MSG | _CANFD_CFITSS_FIFO_LINK |
		_CANFD_T_R_FIFO_RECEIVE | _CANFD_T_R_CFPLS_64 | _CANFD_CFRXIE_ENABLE;
	*CFDCFCCk_Reg |= _CANFD_T_R_CFTML_SET(1); //对应TRANSMIT buffer的序号1；TRANSMIT buffer长度是32
}

/*****************************************************************************
** Function:    R_RSCANFD_TRxFIFOEnable
** Description: This code use to enable the TRx FIFO
** Parameter:   enCanRxFifoType FifoNum - the current channel number
** Return:      void
******************************************************************************/
void R_RSCANFD_TRxFIFOEnable(enCanType ch)
{
	/*Receive FIFO buffer setting*/
	volatile uint32_t *CFDCFCCk_Reg = (volatile uint32_t *)&RSCFD0CFDCFCC0 + (0x04 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	
	*CFDCFCCk_Reg |= _CANFD_CFE_ENABLE;
}

/*****************************************************************************
** Function:    R_RSCANFD_TRxFIFOEmptyFlag
** Description: This code shows the TRx FIFO is empty or not
** Parameter:   enCanType ch - the current channel number
** Return:      true:Empty      false:Not Empty
******************************************************************************/
bool R_RSCANFD_TRxFIFOEmptyFlag(enCanType ch)
{
	volatile uint32_t *CFDCFSTSk_Reg = (volatile uint32_t *)&RSCFD0CFDCFSTS0 + (0x04 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	
	return (((*CFDCFSTSk_Reg) & 0x00000001) == 0x00000001);
}

/*****************************************************************************
** Function:    R_RSCANFD_TRxFIFOFullFlag
** Description: This code shows the TRx FIFO is full or not
** Parameter:   enCanRxFifoType FifoNum - the current channel number
** Return:      true:Full      false:Not Full
******************************************************************************/
bool R_RSCANFD_TRxFIFOFullFlag(enCanType ch)
{
	volatile uint32_t *CFDCFSTSk_Reg = (volatile uint32_t *)&RSCFD0CFDCFSTS0 + (0x04 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	
	return (((*CFDCFSTSk_Reg) & 0x00000002) == 0x00000002);
}

/*****************************************************************************
** Function:    R_RSCANFD_TRxFIFOClearIrq
** Description: This code use to clear the TRx FIFO interrupt flag
** Parameter:   enCanType ch - the current channel number
** Return:      void
******************************************************************************/
void R_RSCANFD_TRxFIFOClearIrq(enCanType ch)
{
	volatile uint32_t *CFDCFSTSk_Reg = (volatile uint32_t *)&RSCFD0CFDCFSTS0 + (0x04 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	
	*CFDCFSTSk_Reg &= 0xFFFFFFF7;
}

/*****************************************************************************
** Function:    R_RSCANFD_TRxFIFOBufferRead
** Description: This code shows how to read message from TRx FIFO buffer
** Parameter:   enCanType ch - the current channel number
                Canfd_FrameType* pFrame - the data will be stored to
** Return:      void
******************************************************************************/
void R_RSCANFD_TRxFIFOBufferRead(enCanType ch, Canfd_FrameType *pFrame)
{
	volatile uint32_t *CFDCFIDk_Reg = (volatile uint32_t *)&RSCFD0CFDCFID0 + (0x80 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	volatile uint32_t *CFDCFPCTRk_Reg = (volatile uint32_t *)&RSCFD0CFDCFPCTR0 + (0x04 * (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX)) / 4;
	
	*pFrame = *(Canfd_FrameType *)(CFDCFIDk_Reg);
	(*CFDCFPCTRk_Reg) |= 0xFF;
}

/*****************************************************************************
** Function:    R_RSCANFD_TxQueueInit
** Description: This code use to init the Tx queue
** Parameter:   enCanType ch - the current channel number
** Return:      void
******************************************************************************/
void R_RSCANFD_TxQueueInit(enCanType ch)
{
	volatile uint32_t *CFDTXQCCm_Reg = (volatile uint32_t *)&RSCFD0CFDTXQCC00 + (0x04 * ch) / 4;
	
	*CFDTXQCCm_Reg = 0x00001FA0; // depth 32
}

/*****************************************************************************
** Function:    R_RSCANFD_TxQueueEnable
** Description: This code use to enable the Tx queue
** Parameter:   enCanRxFifoType FifoNum - the current channel number
** Return:      void
******************************************************************************/
void R_RSCANFD_TxQueueEnable(enCanType ch)
{
	volatile uint32_t *CFDTXQCCm_Reg = (volatile uint32_t *)&RSCFD0CFDTXQCC00 + (0x04 * ch) / 4;
	
	(*CFDTXQCCm_Reg) |= 0x00000001;
}

/*****************************************************************************
** Function:    R_RSCANFD_TxQueueEmptyFlag
** Description: This code shows the Tx queue is empty or not
** Parameter:   enCanType ch - the current channel number
** Return:      true:Empty      false:Not Empty
******************************************************************************/
bool R_RSCANFD_TxQueueEmptyFlag(enCanType ch)
{
	volatile uint32_t *CFDTXQSTSm_Reg = (volatile uint32_t *)&RSCFD0CFDTXQSTS00 + (0x04 * ch) / 4;
	
	return (((*CFDTXQSTSm_Reg) & 0x00000001) == 0x00000001);
}

/*****************************************************************************
** Function:    R_RSCANFD_TxQueueFullFlag
** Description: This code shows the Tx queue is full or not
** Parameter:   enCanType ch - the current channel number
** Return:      true:Full      false:Not full
******************************************************************************/
bool R_RSCANFD_TxQueueFullFlag(enCanType ch)
{
	volatile uint32_t *CFDTXQSTSm_Reg = (volatile uint32_t *)&RSCFD0CFDTXQSTS00 + (0x04 * ch) / 4;
	
	return (((*CFDTXQSTSm_Reg) & 0x00000002) == 0x00000002);
}

/*****************************************************************************
** Function:    R_RSCANFD_TxQueueClearIrq
** Description: This code use to clear the Tx queue interrupt flag
** Parameter:   enCanType ch - the current channel number
** Return:      void
******************************************************************************/
void R_RSCANFD_TxQueueClearIrq(enCanType ch)
{
	volatile uint32_t *CFDTXQSTSm_Reg = (volatile uint32_t *)&RSCFD0CFDTXQSTS00 + (0x04 * ch) / 4;
	
	*CFDTXQSTSm_Reg &= ~0x00000004;
}

/*****************************************************************************
** Function:    R_RSCAN0FD_TxQueueSend
** Description: This code shows how to transmit message by transmit queue.
** Parameter:   ch - channel num
                Canfd_FrameType* pFrame: data to be transmitted
** Return:      CAN_RTN_OK
******************************************************************************/
void R_RSCAN0FD_TxQueueSend(enCanType ch, const Canfd_FrameType *pFrame)
{
	Canfd_FrameType *pTxBuffer;
	volatile uint32_t *CFDTXQPCTRm_Reg = (volatile uint32_t *)&RSCFD0CFDTXQPCTR00 + (0x04 * ch) / 4;
	
	pTxBuffer = (Canfd_FrameType *)((volatile uint32_t *)&RSCFD0CFDTMID0 + ((ch * CAN_TRANSMIT_BUFFER_NUM + 31) * 0x80 / 4));
	/* Store message to tx buffer */
	*pTxBuffer = *pFrame;
	
	(*CFDTXQPCTRm_Reg) |= 0xFF;
}

/*****************************************************************************
** Function:    R_RSCAN0FD_TxBuffSend
** Description: This code shows how to transmit message by transmit buffer.
** Parameter:   ch - channel num
                Canfd_FrameType* pFrame: data to be transmitted
** Return:      CAN_RTN_OK
******************************************************************************/
r_CANRtn_t R_RSCAN0FD_TxBuffSend(enCanType ch, const Canfd_FrameType *pFrame)
{
	volatile uint8_t *pTBSR;
	Canfd_FrameType *pTxBuffer;
	volatile uint8_t *pTBCR;
	volatile uint32_t *pTMIEC;
	uint8_t TxBufIdx = 0; //默认配置buffer0发送
	
	pTBSR = (volatile uint8_t *) & (RSCFD0CFDTMSTS0) + ch * CAN_TRANSMIT_BUFFER_NUM;
	pTBCR = (volatile uint8_t *) & (RSCFD0CFDTMC0) + ch * CAN_TRANSMIT_BUFFER_NUM;
	pTMIEC = (volatile uint32_t *) & (RSCFD0CFDTMIEC0) + (0x04 * ch) / 4;
	
	/* ---- Return if Tx Buffer is transmitting. ---- */
	if (((pTBSR[TxBufIdx]&_CANFD_TRANSMIT_STATUS) == _CANFD_TRANSMIT_STATUS) || ((pTBSR[TxBufIdx]&_CANFD_TRANSMIT_REQ) == _CANFD_TRANSMIT_REQ))
		return CAN_RTN_ERR;
		
	/* Clear Tx buffer status */
	do {
		pTBSR[TxBufIdx] = CAN_CLR;  //CAN_CLR =0
	} while (pTBSR[TxBufIdx] != CAN_CLR);
	
	/* Store message to tx buffer */
	pTxBuffer = (Canfd_FrameType *)((volatile uint32_t *)&RSCFD0CFDTMID0 + (ch * CAN_TRANSMIT_BUFFER_NUM * 0x80 / 4));
	pTxBuffer[TxBufIdx] = *pFrame;
	
	/* Set transmission request */
	pTBCR[TxBufIdx] = 0x01; //CAN_TBCR_TRM;
	
	/* set transmit buffer interrupt*/
	*pTMIEC |= 1 << TxBufIdx;
	
	return CAN_RTN_OK;
}

/***********************************************************************************************************************
* Function Name: R_RSCAN0FD_TxBuffTransmitStatus
* Description  :
* Arguments    : ch: CAN Channel
* Return Value : Transmit status
***********************************************************************************************************************/
bool R_RSCAN0FD_TxBuffTransmitStatus(enCanType ch)
{
	volatile uint8_t *pTBSR;
	pTBSR = (volatile uint8_t *) & (RSCFD0CFDTMSTS0) + ch * CAN_TRANSMIT_BUFFER_NUM;
	
	return (((pTBSR[0] & _CANFD_TRANSMIT_STATUS) == _CANFD_TRANSMIT_STATUS) || ((pTBSR[0] & _CANFD_TRANSMIT_REQ) == _CANFD_TRANSMIT_REQ));
}

/***********************************************************************************************************************
* Function Name: R_RSCAN0FD_TxBuffClearIrq
* Description  :
* Arguments    : ch-CAN Channel
* Return Value : None
***********************************************************************************************************************/
void R_RSCAN0FD_TxBuffClearIrq(enCanType ch)
{
	volatile uint8_t *pTBSR = (volatile uint8_t *) & (RSCFD0CFDTMSTS0) + ch * CAN_TRANSMIT_BUFFER_NUM;
	
	/* Clear Tx buffer status */
	*pTBSR = CAN_CLR;  //CAN_CLR =0
}

/*****************************************************************************
** Function:    R_RSCAN0FD_GetRealDLC
** Description: This code shows how to change Frame DLC to real data length.
** Parameter:   Canfd_FrameType* pFrame: data to be transmitted
** Return:      data length
******************************************************************************/
uint8_t R_RSCAN0FD_GetRealDLC(Canfd_FrameType FramInfo)
{
	uint8_t ret = 0;
	switch (FramInfo.DLC) {
		case GAFLDLC_1_BYTE:
		case GAFLDLC_2_BYTE:
		case GAFLDLC_3_BYTE:
		case GAFLDLC_4_BYTE:
		case GAFLDLC_5_BYTE:
		case GAFLDLC_6_BYTE:
		case GAFLDLC_7_BYTE:
		case GAFLDLC_8_BYTE:
			ret = FramInfo.DLC;
			break;
		case GAFLDLC_12_BYTE:
			if (FramInfo.FDF == CANFD_CLASSICAL_FRAME)
				ret = 8;
			else
				ret = 12;
			break;
		case GAFLDLC_16_BYTE:
			ret = 16;
			break;
		case GAFLDLC_20_BYTE:
			ret = 20;
			break;
		case GAFLDLC_24_BYTE:
			ret = 24;
			break;
		case GAFLDLC_32_BYTE:
			ret = 32;
			break;
		case GAFLDLC_48_BYTE:
			ret = 48;
			break;
		case GAFLDLC_64_BYTE:
			ret = 64;
			break;
		default:
			break;
	}
	return  ret;
}

/*****************************************************************************
** Function:    R_RSCAN0FD_SetFrameDLC
** Description: This code shows how to set real data length to Frame DLC value.
** Parameter:   DataDlc - data lenght
                Canfd_FrameType* pFrame: data to be transmitted
** Return:      none
******************************************************************************/
void R_RSCAN0FD_SetFrameDLC(Canfd_FrameType *pFramInfo, uint8_t DataDlc)
{
	if (DataDlc <= 8)
		pFramInfo->DLC =  DataDlc;
	else if (DataDlc <= 12) {
		pFramInfo->DLC = TMDLC_12_BYTE;
	} else if (DataDlc <= 16) {
		pFramInfo->DLC = TMDLC_16_BYTE;
	} else if (DataDlc <= 20) {
		pFramInfo->DLC = TMDLC_20_BYTE;
	} else if (DataDlc <= 24) {
		pFramInfo->DLC = TMDLC_24_BYTE;
	} else if (DataDlc <= 32) {
		pFramInfo->DLC = TMDLC_32_BYTE;
	} else if (DataDlc <= 48) {
		pFramInfo->DLC = TMDLC_48_BYTE;
	} else if (DataDlc <= 64) {
		pFramInfo->DLC = TMDLC_64_BYTE;
	} else {
		pFramInfo->DLC = TMDLC_0_BYTE;
	}
}

/*===========================================================================*/
/* Rx Rule Table
   note:remember to define RULE num->
        RX_RULE_NUM_CH0->up to 255
        RX_RULE_NUM_CH1->up to 255
        RX_RULE_NUM_CH2->up to 255
        RX_RULE_NUM_CH3->up to 255
        RX_RULE_NUM_CH4->up to 255
        RX_RULE_NUM_CH5->up to 255
        RX_RULE_NUM_CH6->up to 255
        RX_RULE_NUM_CH7->up to 255
        RX_RULE_NUM->up to 128*8=1024
   default:
   		GAFLRTR:0-->data frame
		GAFLLB:0;
		GAFLIDEM:1--->The IDE bit is compared.
   		GAFLRTRM:1--->The RTR bit is compared.
   		GAFLPTR[15:0]:--->0xF000;
   		GAFLRMV:0---->No receive buffer is used.
   		GAFLRMDP[6:0]:0;
   		GAFLFDP[31:8]:0->Transmit/receive FIFO buffer is selected.
*/
/*===========================================================================*/
#define RX_FIFO_0_RULE_MAX_INDEX		(ch_rx_rule_num->Rule_Num_Ch0)
#define RX_FIFO_1_RULE_MAX_INDEX		(RX_FIFO_0_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch1)
#define RX_FIFO_2_RULE_MAX_INDEX		(RX_FIFO_1_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch2)
#define RX_FIFO_3_RULE_MAX_INDEX		(RX_FIFO_2_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch3)
#define RX_FIFO_4_RULE_MAX_INDEX		(RX_FIFO_3_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch4)
#define RX_FIFO_5_RULE_MAX_INDEX		(RX_FIFO_4_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch5)
#define RX_FIFO_6_RULE_MAX_INDEX		(RX_FIFO_5_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch6)
#define RX_FIFO_7_RULE_MAX_INDEX		(RX_FIFO_6_RULE_MAX_INDEX + ch_rx_rule_num->Rule_Num_Ch7)
//total rules up to 1024
#define RX_RULE_NUM						RX_FIFO_7_RULE_MAX_INDEX         /* Used rx rule number */
/******************************************************************************
** Function:    R_RSCANFD_SetRxRule
** Description: Set all Rx rules for CANfd MODE
** Parameter:   None
** Return:      None
******************************************************************************/
void R_RSCANFD_SetRxRule(const enCanChRxRuleNumType *ch_rx_rule_num, const Canfd_RxRuleType *rx_rule_table)
{
	uint16_t RxRuleIdx;
	uint8_t PageRxRuleIdx;
	uint8_t ch;
	/* Get access base address of Rx rule */
	volatile stCanRxRuleRegType *pCRE = (volatile stCanRxRuleRegType *) & (RSCFD0CFDGAFLID0);
	
	/* Set Rx rule number per channel */
	RSCFD0CFDGAFLCFG0 = _CANFD_RNC0_SET(ch_rx_rule_num->Rule_Num_Ch0) | _CANFD_RNC1_SET(ch_rx_rule_num->Rule_Num_Ch1) |
		_CANFD_RNC2_SET(ch_rx_rule_num->Rule_Num_Ch2) | _CANFD_RNC3_SET(ch_rx_rule_num->Rule_Num_Ch3);
	RSCFD0CFDGAFLCFG1 = _CANFD_RNC4_SET(ch_rx_rule_num->Rule_Num_Ch4) | _CANFD_RNC5_SET(ch_rx_rule_num->Rule_Num_Ch5) |
		_CANFD_RNC6_SET(ch_rx_rule_num->Rule_Num_Ch6) | _CANFD_RNC7_SET(ch_rx_rule_num->Rule_Num_Ch7);
	
	/* Copy Rx rule one by one */
	for (RxRuleIdx = 0U; RxRuleIdx < RX_RULE_NUM; RxRuleIdx++) { //CAN_RX_RULE_NUM=12, refer to cab_table.h
		PageRxRuleIdx = (uint8_t)(RxRuleIdx % PER_PAGE_RULE_NUM);
		
		/* Update target Rx rule page if necessary. */
		if (PageRxRuleIdx == 0)
			RSCFD0CFDGAFLECTR = _CANFD_AFLDAE_ENABLE | _CANFD_AFLPN_SET(RxRuleIdx / PER_PAGE_RULE_NUM);
			
		/* Set a single Rx rule.*/
		//RSCFDnCFDGAFLIDj
		pCRE[PageRxRuleIdx].Bits.GAFLID = rx_rule_table[RxRuleIdx].ID;
		pCRE[PageRxRuleIdx].Bits.GAFLLB = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLRTR = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLIDE = 0;
		//RSCFDnCFDGAFLMj
		pCRE[PageRxRuleIdx].Bits.GAFLIDM = rx_rule_table[RxRuleIdx].IDMask;
		pCRE[PageRxRuleIdx].Bits.GAFLRTRM = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLIDEM = 0;
		//RSCFDnCFDGAFLP0_j
		pCRE[PageRxRuleIdx].Bits.GAFLDLC = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLRMDP = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLRMV = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLPTR = 0;
		//RSCFDnCFDGAFLP1_j
		/****************** 得到该接收规则索引对应使用的接收FIFO号k值 **********************/
		if (RxRuleIdx < RX_FIFO_0_RULE_MAX_INDEX) {
			ch = RS_CAN0;
		} else if (RxRuleIdx < RX_FIFO_1_RULE_MAX_INDEX) {
			ch = RS_CAN1;
		} else if (RxRuleIdx < RX_FIFO_2_RULE_MAX_INDEX) {
			ch = RS_CAN2;
		} else if (RxRuleIdx < RX_FIFO_3_RULE_MAX_INDEX) {
			ch = RS_CAN3;
		} else if (RxRuleIdx < RX_FIFO_4_RULE_MAX_INDEX) {
			ch = RS_CAN4;
		} else if (RxRuleIdx < RX_FIFO_5_RULE_MAX_INDEX) {
			ch = RS_CAN5;
		} else if (RxRuleIdx < RX_FIFO_6_RULE_MAX_INDEX) {
			ch = RS_CAN6;
		} else if (RxRuleIdx < RX_FIFO_7_RULE_MAX_INDEX) {
			ch = RS_CAN7;
		} else {
			// Error!检查规则数正常配置不可能出现越界
		}
		pCRE[PageRxRuleIdx].Bits.GAFLFDP_x = 0;
		pCRE[PageRxRuleIdx].Bits.GAFLFDP_k = (1 << (ch * CAN_TR_FIFO_PER_CH_NUM + CAN_TR_FIFO_RX_IDX));
	}
	
	/* Rx rule write disable */
	RSCFD0CFDGAFLECTR &= _CANFD_AFLDAE_DISABLE;
}
