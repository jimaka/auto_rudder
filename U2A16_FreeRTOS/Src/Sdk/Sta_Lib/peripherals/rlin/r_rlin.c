/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_rlin.c                                                        */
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
/* Source code for the RLIN used as UART interface.                          */
/*                                                                           */
/*===========================================================================*/

/*===========================================================================*/
/* Includes */
/*===========================================================================*/
#include "r_rlin.h"

/*===========================================================================*/
/* Variables */
/*===========================================================================*/

typedef struct {
	void (*Init)(void);
	void (*Start)(void);
	void (*Stop)(void);
	void (*RxInterruptCtrl)(bool ctrl);
	void (*TxInterruptCtrl)(bool ctrl);
	bool (*GetStatus)(void);
	void (*TrigTxInt)(void);
	MD_STATUS(*Send)(uint8_t *const tx_buf, uint16_t tx_num);
	MD_STATUS(*Recive)(uint8_t *const rx_buf);
} stRLinFunc;

const stRLinFunc g_RLinFunc[RS_RLIN_MAX] = {
	{
		.Init = R_Config_UART0_Create,
		.Start = R_Config_UART0_Start,
		.Stop = R_Config_UART0_Stop,
		.RxInterruptCtrl = R_Config_UART0_SetRxInterrupt,
		.TxInterruptCtrl = R_Config_UART0_SetTxInterrupt,
		.GetStatus = R_Config_UART0_OperatedStatus,
		.TrigTxInt = R_Config_UART0_TrigTxInt,
		.Send = R_Config_UART0_Send,
		.Recive = R_Config_UART0_Receive,
	},
};
/*===========================================================================*/
/* Functions */
/*===========================================================================*/

/*****************************************************************************
** Function:    R_LIN_Init
** Description: This function initializes the LIN module for use with
** Parameter:   None
** Return:      None
******************************************************************************/
void R_LIN_Init(enRLinType dev)
{
	g_RLinFunc[dev].Init();
}

/*****************************************************************************
** Function:    R_LIN_Start
** Description:
** Parameter:   None
** Return:      None
******************************************************************************/
void R_LIN_Start(enRLinType dev)
{
	g_RLinFunc[dev].Start();
}

/*****************************************************************************
** Function:    R_LIN_Stop
** Description:
** Parameter:   None
** Return:      None
******************************************************************************/
void R_LIN_Stop(enRLinType dev)
{
	g_RLinFunc[dev].Stop();
}

/******************************************************************************
** Function:    R_LIN_TransmitBuffer
** Description: Transmits an array of 16bit values with chip-select 4.
** Parameter:   TxDataPtr - Pointer to Transmission Data
**              length - Length of array
** Return:      None
******************************************************************************/
MD_STATUS R_LIN_TransmitBuffer(enRLinType dev, uint8_t *TxDataPtr, uint16_t length)
{
	return g_RLinFunc[dev].Send(TxDataPtr, length);
}

/***********************************************************************************************************************
* Function Name: R_LIN_ReceiveData
* Description  : This function cycle receive CSIG0 data.
***********************************************************************************************************************/
MD_STATUS R_LIN_ReceiveData(enRLinType dev, uint8_t *rx_buf)
{
	return g_RLinFunc[dev].Recive(rx_buf);
}

/***********************************************************************************************************************
* Function Name: R_LIN_OperatedStatus
* Description  :
***********************************************************************************************************************/
bool R_LIN_OperatedStatus(enRLinType dev)
{
	return g_RLinFunc[dev].GetStatus();
}

/***********************************************************************************************************************
* Function Name: R_LIN_TrigTxInt
* Description  :
***********************************************************************************************************************/
void R_LIN_TrigTxInt(enRLinType dev)
{
	g_RLinFunc[dev].TrigTxInt();
}

/*****************************************************************************
** Function:    R_LIN_SetRxInterrupt
** Description:
** Parameter:   ctrl:true->enable; false->disable
** Return:      None
******************************************************************************/
void R_LIN_SetRxInterrupt(enRLinType dev, bool ctrl)
{
	g_RLinFunc[dev].RxInterruptCtrl(ctrl);
}
/*****************************************************************************
** Function:    R_LIN_SetTxInterrupt
** Description:
** Parameter:   ctrl:true->enable; false->disable
** Return:      None
******************************************************************************/
void R_LIN_SetTxInterrupt(enRLinType dev, bool ctrl)
{
	g_RLinFunc[dev].TxInterruptCtrl(ctrl);
}
