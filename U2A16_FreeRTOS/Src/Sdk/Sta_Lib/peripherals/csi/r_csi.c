/*===========================================================================*/
/* Project:  F1x StarterKit Sample Software                                  */
/* Module :  r_csi.c                                                         */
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
/* Source code for the SPI modules CSIH1 and CSIH2.                          */
/*                                                                           */
/*===========================================================================*/

/*===========================================================================*/
/* Includes */
/*===========================================================================*/
#include "r_csi.h"

typedef struct {
	void (*Init)(void);
	void (*Start)(void);
	void (*Stop)(void);
	void (*SetIrq)(bool en);
	bool (*GetStatus)(void);
	bool (*GetMode)(void);
	void (*TrigTxInt)(void);
	void (*Send)(uint8_t *const tx_buf, uint16_t tx_num);
	void (*Receive)(uint8_t *const rx_buf, uint16_t rx_num);
} stSpiFunc;

const stSpiFunc g_SpiFunc[RS_CSI_MAX] = {
	{
		.Init = R_Config_MSPI00_Create,
		.Start = R_Config_MSPI00_Start,
		.Stop = R_Config_MSPI00_Stop,
		.SetIrq = R_Config_MSPI00_SetIrq,
		.GetStatus = R_Config_MSPI00_OperatedStatus,
		.GetMode = R_Config_MSPI00_GetMode,
		.TrigTxInt = R_Config_MSPI00_Software_Trigger,
		.Send = R_Config_MSPI00_Send,
		.Receive = R_Config_MSPI00_Receive,
	},
//	{
//		.Init = R_Config_CSIH2_Create,
//		.Start = R_Config_CSIH2_Start,
//		.Stop = R_Config_CSIH2_Stop,
//		.SetIrq = R_Config_CSIH2_SetIrq,
//		.GetStatus = R_Config_CSIH2_OperatedStatus,
//		.GetMode = R_Config_CSIH2_GetMode,
//		.TrigTxInt = R_Config_CSIH2_TrigTxInt,
//		.Send = R_Config_CSIH2_Send,
//		.Recive = R_Config_CSIH2_Receive,
//	},
};

/*===========================================================================*/
/* Functions */
/*===========================================================================*/

/*****************************************************************************
** Function:    R_CSI_Init
** Description: This function initializes the CSI module for use with
**              chip-select 4.
** Parameter:   None
** Return:      None
******************************************************************************/
void R_CSI_Init(enSpiType dev)
{
	g_SpiFunc[dev].Init();
}

/*****************************************************************************
** Function:    R_CSI_Start
** Description:
** Parameter:   None
** Return:      None
******************************************************************************/
void R_CSI_Start(enSpiType dev)
{
	g_SpiFunc[dev].Start();
}

/*****************************************************************************
** Function:    R_CSI_Stop
** Description:
** Parameter:   None
** Return:      None
******************************************************************************/
void R_CSI_Stop(enSpiType dev)
{
	g_SpiFunc[dev].Stop();
}

/*****************************************************************************
** Function:    R_CSI_SetIrq
** Description:
** Parameter:   None
** Return:      None
******************************************************************************/
void R_CSI_SetIrq(enSpiType dev, bool en)
{
	g_SpiFunc[dev].SetIrq(en);
}

/******************************************************************************
** Function:    R_CSIH2_TransmitBuffer
** Description: Transmits an array of 16bit values with chip-select 4.
** Parameter:   tx_buf - Pointer to Transmission Data
**              length - Length of array
** Return:      -
******************************************************************************/
void R_CSI_TransmitBuffer(enSpiType dev, uint8_t *tx_buf, uint16_t length)
{
	g_SpiFunc[dev].Send(tx_buf, length);
}

/***********************************************************************************************************************
* Function Name: R_CSI_ReceiveData
* Description  : This function cycle receive CSIG0 data.
** Parameter:   rx_buf - Pointer to Transmission Data
**              length - Length of array
** Return:      -
*****************************
***********************************************************************************************************************/
void R_CSI_ReceiveData(enSpiType dev, uint8_t *rx_buf, uint16_t length)
{
	g_SpiFunc[dev].Receive(rx_buf, length);
}

/***********************************************************************************************************************
* Function Name: R_CSI_OperatedStatus
* Description  :
***********************************************************************************************************************/
bool R_CSI_OperatedStatus(enSpiType dev)
{
	return g_SpiFunc[dev].GetStatus();
}

/***********************************************************************************************************************
* Function Name: R_CSI_GetMode
* Description  :
***********************************************************************************************************************/
bool R_CSI_GetMode(enSpiType dev)
{
	return g_SpiFunc[dev].GetMode();
}

/***********************************************************************************************************************
* Function Name: R_CSI_TrigTxInt
* Description  :
***********************************************************************************************************************/
void R_CSI_TrigTxInt(enSpiType dev)
{
	g_SpiFunc[dev].TrigTxInt();
}
