/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_rlin.h                                                        */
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
#ifndef R_RLIN_H
#define R_RLIN_H

#include "r_device.h"
#include "r_cg_macrodriver.h"
#include "Config_UART0.h"

/*===========================================================================*/
/* Defines */
/*===========================================================================*/

typedef enum {
	RS_RLIN30,
//	RS_RLIN31,
//	RS_RLIN32,
//	RS_RLIN33,
//	RS_RLIN34,
//	RS_RLIN35,
//	RS_RLIN36,
//	RS_RLIN37,

	RS_RLIN_MAX,
} enRLinType;

/*===========================================================================*/
/* Function defines */
/*===========================================================================*/
void R_LIN_Init(enRLinType dev);
void R_LIN_Start(enRLinType dev);
void R_LIN_Stop(enRLinType dev);
MD_STATUS R_LIN_TransmitBuffer(enRLinType dev, uint8_t *TxDataPtr, uint16_t length);
MD_STATUS R_LIN_ReceiveData(enRLinType dev, uint8_t *rx_buf);
bool R_LIN_OperatedStatus(enRLinType dev);
void R_LIN_TrigTxInt(enRLinType dev);
void R_LIN_SetRxInterrupt(enRLinType dev, bool ctrl);
void R_LIN_SetTxInterrupt(enRLinType dev, bool ctrl);

#endif /* R_RLIN_H */
