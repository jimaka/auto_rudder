/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_ostm.c                                                        */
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
/* Source code for the OperatingSystemTimer Functions                        */
/* The OSTM counts with CPU Clock / 2                                       */
/*                                                                           */
/*===========================================================================*/

/*===========================================================================*/
/* Includes */
/*===========================================================================*/
#include "r_ostm.h"

typedef struct {
	void (*Init)(void);
	void (*Start)(void);
	void (*Stop)(void);
	void (*SetCmpVal)(uint32_t value);
} stOstmFunc;

const stOstmFunc g_OstmFunc[RS_OSTM_MAX] = {
	{
		.Init = R_Config_OSTM0_Create,
		.Start = R_Config_OSTM0_Start,
		.Stop = R_Config_OSTM0_Stop,
		.SetCmpVal = R_Config_OSTM0_Set_CompareValue,
	},
};

/*===========================================================================*/
/* Functions */
/*===========================================================================*/

/*****************************************************************************
** Function:    R_OSTM_Init
** Description: Initializes the OSTM.
** Parameter:   None
** Return:      None
******************************************************************************/
void R_OSTM_Init(enOstmType dev)
{
	g_OstmFunc[dev].Init();
}

/*****************************************************************************
** Function:    R_OSTM_Start
** Description: Starts the OSTM counter.
** Parameter:   None
** Return:      None
******************************************************************************/
void R_OSTM_Start(enOstmType dev)
{
	g_OstmFunc[dev].Start();
}

/*****************************************************************************
** Function:    R_OSTM_Stop
** Description: Stops the OSTM counter.
** Parameter:   None
** Return:      None
******************************************************************************/
void R_OSTM_Stop(enOstmType dev)
{
	g_OstmFunc[dev].Stop();
}

/*****************************************************************************
** Function:    R_OSTM_SetCompareValue
** Description: Updates the OSTM compare register.
** Parameter:   cmp_value - Compare value
** Return:      None
******************************************************************************/
void R_OSTM_SetCompareValue(enOstmType dev, uint32_t cmp_value)
{
	g_OstmFunc[dev].SetCmpVal(cmp_value);
}
