/***********************************************************************************************************************
* DISCLAIMER
* This software is supplied by Renesas Electronics Corporation and is only intended for use with Renesas products.
* No other uses are authorized. This software is owned by Renesas Electronics Corporation and is protected under all
* applicable laws, including copyright laws.
* THIS SOFTWARE IS PROVIDED "AS IS" AND RENESAS MAKES NO WARRANTIES REGARDING THIS SOFTWARE, WHETHER EXPRESS, IMPLIED
* OR STATUTORY, INCLUDING BUT NOT LIMITED TO WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
* NON-INFRINGEMENT.  ALL SUCH WARRANTIES ARE EXPRESSLY DISCLAIMED.TO THE MAXIMUM EXTENT PERMITTED NOT PROHIBITED BY
* LAW, NEITHER RENESAS ELECTRONICS CORPORATION NOR ANY OF ITS AFFILIATED COMPANIES SHALL BE LIABLE FOR ANY DIRECT,
* INDIRECT, SPECIAL, INCIDENTAL OR CONSEQUENTIAL DAMAGES FOR ANY REASON RELATED TO THIS SOFTWARE, EVEN IF RENESAS OR
* ITS AFFILIATES HAVE BEEN ADVISED OF THE POSSIBILITY OF SUCH DAMAGES.
* Renesas reserves the right, without notice, to make changes to this software and to discontinue the availability
* of this software. By using this software, you agree to the additional terms and conditions found by accessing the
* following link:
* http://www.renesas.com/disclaimer
*
* Copyright (C) 2018, 2025 Renesas Electronics Corporation. All rights reserved.
***********************************************************************************************************************/

/***********************************************************************************************************************
* File Name        : Config_MSPI00.h
* Component Version: 1.6.0
* Device(s)        : R7F702300EABA
* Description      : This file implements device driver for Config_MSPI00.
***********************************************************************************************************************/

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "r_cg_mspi.h"

#ifndef CFG_Config_MSPI00_H
#define CFG_Config_MSPI00_H

/***********************************************************************************************************************
Macro definitions (Register bit)
***********************************************************************************************************************/

/***********************************************************************************************************************
Macro definitions
***********************************************************************************************************************/
#define _MSPI00_CLOCK_FREQUENCY_DIVISION                          (0x000AU) /* MSPI clock frequency division */
#define _MSPI00_FRAME_LENGTH                                      (0x0008U) /* MSPI frame length */
#define _MSPI00_HARDWARE_TRIGGER_DISABLE                          (0x00000000UL) /* MSPI hardware trigger disable */
#define _MSPI00_SETUP_TIME                                        (0x0028U) /* MSPI setup time */
#define _MSPI00_HOLD_TIME                                         (0x0001U) /* MSPI hold time */
#define _MSPI00_IDLE_TIME                                         (0x0001U) /* MSPI idle time */
#define _MSPI00_INTER_DATA_TIME                                   (0x0001U) /* MSPI inter time */
#define _MSPI00_FRAME_COUNT                                       (0x0001U) /* MSPI frame count */
#define _MSPI00_RAMSTART_ADDRESS                                  (0x0000U) /* MSPI RAM start address */

/***********************************************************************************************************************
Typedef definitions
***********************************************************************************************************************/

/***********************************************************************************************************************
Global functions
***********************************************************************************************************************/
void R_Config_MSPI00_Create(void);
void R_Config_MSPI00_Create_UserInit(void);
/* Start user code for function. Do not edit comment generated here */
void R_Config_MSPI00_Start(void);
void R_Config_MSPI00_Stop(void);
void R_Config_MSPI00_SetIrq(bool en);
bool R_Config_MSPI00_OperatedStatus(void);
void R_Config_MSPI00_Send(uint8_t* const tx_buf, uint16_t tx_num);
void R_Config_MSPI00_Receive(uint8_t* const rx_buf, uint16_t rx_num);
void R_Config_MSPI00_Software_Trigger(void);
bool R_Config_MSPI00_GetMode(void);
/* End user code. Do not edit comment generated here */
#endif
