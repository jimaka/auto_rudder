/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_port.c                                                        */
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
/*                                                                           */
/* Source code for the port configuration functions.                         */
/*                                                                           */
/*===========================================================================*/

/*===========================================================================*/
/* Includes */
/*===========================================================================*/
#include "r_port.h"

/* Structure of registers for each port */
struct pregs_t {
	volatile uint16_t *PBDC_Reg;
	volatile uint16_t *P_Reg;
	volatile uint16_t *PNOT_Reg;
	volatile uint16_t *PM_Reg;
	volatile uint16_t *PMC_Reg;
	volatile uint16_t *PFC_Reg;
	volatile uint16_t *PFCE_Reg;
	volatile uint16_t *PFCAE_Reg;
	volatile uint16_t *PIPC_Reg;
	volatile uint16_t *PIBC_Reg;
	volatile const uint16_t *PPR_Reg;
	volatile uint16_t *PD_Reg;
	volatile uint16_t *PU_Reg;
	volatile uint32_t *PODC_Reg;
	volatile uint32_t *PDSC_Reg;
};

/* Array with available registers for the available ports. Registers that are not available */
/* for a port are 0.                                                                        */
static const struct pregs_t PortList[] = {
	{ (volatile uint16_t *) &PORT0PBDC0, (volatile uint16_t *) &PORT0P0, (volatile uint16_t *) &PORT0PNOT0, (volatile uint16_t *) &PORT0PM0, (volatile uint16_t *) &PORT0PMC0, (volatile uint16_t *) &PORT0PFC0, (volatile uint16_t *) &PORT0PFCE0, (volatile uint16_t *) &PORT0PFCAE0, (volatile uint16_t *) &PORT0PIPC0, (volatile uint16_t *) &PORT0PIBC0, (volatile uint16_t *) &PORT0PPR0, (volatile uint16_t *) &PORT0PD0, (volatile uint16_t *) &PORT0PU0, (volatile uint32_t *) &PORT0PODC0, (volatile uint32_t *) &PORT0PDSC0},
	{ (volatile uint16_t *) &PORT0PBDC1, (volatile uint16_t *) &PORT0P1, (volatile uint16_t *) &PORT0PNOT1, (volatile uint16_t *) &PORT0PM1, (volatile uint16_t *) &PORT0PMC1, (volatile uint16_t *) &PORT0PFC1, (volatile uint16_t *) &PORT0PFCE1, (volatile uint16_t *) &PORT0PFCAE1, (volatile uint16_t *) &PORT0PIPC1, (volatile uint16_t *) &PORT0PIBC1, (volatile uint16_t *) &PORT0PPR1, (volatile uint16_t *) &PORT0PD1, (volatile uint16_t *) &PORT0PU1, (volatile uint32_t *) &PORT0PODC1, (volatile uint32_t *) &PORT0PDSC1},
	{ (volatile uint16_t *) &PORT0PBDC2, (volatile uint16_t *) &PORT0P2, (volatile uint16_t *) &PORT0PNOT2, (volatile uint16_t *) &PORT0PM2, (volatile uint16_t *) &PORT0PMC2, (volatile uint16_t *) &PORT0PFC2, (volatile uint16_t *) &PORT0PFCE2, (volatile uint16_t *) &PORT0PFCAE2, (volatile uint16_t *) &PORT0PIPC2, (volatile uint16_t *) &PORT0PIBC2, (volatile uint16_t *) &PORT0PPR2, (volatile uint16_t *) &PORT0PD2, (volatile uint16_t *) &PORT0PU2, (volatile uint32_t *) &PORT0PODC2, (volatile uint32_t *) &PORT0PDSC2},
	{ (volatile uint16_t *) &PORT0PBDC3, (volatile uint16_t *) &PORT0P3, (volatile uint16_t *) &PORT0PNOT3, (volatile uint16_t *) &PORT0PM3, (volatile uint16_t *) &PORT0PMC3, (volatile uint16_t *) &PORT0PFC3, (volatile uint16_t *) &PORT0PFCE3, (volatile uint16_t *) &PORT0PFCAE3, (volatile uint16_t *) &PORT0PIPC3, (volatile uint16_t *) &PORT0PIBC3, (volatile uint16_t *) &PORT0PPR3, (volatile uint16_t *) &PORT0PD3, (volatile uint16_t *) &PORT0PU3, (volatile uint32_t *) &PORT0PODC3, (volatile uint32_t *) &PORT0PDSC3},
	{ (volatile uint16_t *) &PORT0PBDC4, (volatile uint16_t *) &PORT0P4, (volatile uint16_t *) &PORT0PNOT4, (volatile uint16_t *) &PORT0PM4, (volatile uint16_t *) &PORT0PMC4, (volatile uint16_t *) &PORT0PFC4, (volatile uint16_t *) &PORT0PFCE4, (volatile uint16_t *) &PORT0PFCAE4, (volatile uint16_t *) &PORT0PIPC4, (volatile uint16_t *) &PORT0PIBC4, (volatile uint16_t *) &PORT0PPR4, (volatile uint16_t *) &PORT0PD4, (volatile uint16_t *) &PORT0PU4, (volatile uint32_t *) &PORT0PODC4, (volatile uint32_t *) &PORT0PDSC4},
	{ (volatile uint16_t *) &PORT0PBDC5, (volatile uint16_t *) &PORT0P5, (volatile uint16_t *) &PORT0PNOT5, (volatile uint16_t *) &PORT0PM5, (volatile uint16_t *) &PORT0PMC5, (volatile uint16_t *) &PORT0PFC5, (volatile uint16_t *) &PORT0PFCE5, (volatile uint16_t *) &PORT0PFCAE5, (volatile uint16_t *) &PORT0PIPC5, (volatile uint16_t *) &PORT0PIBC5, (volatile uint16_t *) &PORT0PPR5, (volatile uint16_t *) &PORT0PD5, (volatile uint16_t *) &PORT0PU5, (volatile uint32_t *) &PORT0PODC5, (volatile uint32_t *) &PORT0PDSC5},
	{ (volatile uint16_t *) &PORT0PBDC6, (volatile uint16_t *) &PORT0P6, (volatile uint16_t *) &PORT0PNOT6, (volatile uint16_t *) &PORT0PM6, (volatile uint16_t *) &PORT0PMC6, (volatile uint16_t *) &PORT0PFC6, (volatile uint16_t *) &PORT0PFCE6, (volatile uint16_t *) &PORT0PFCAE6, (volatile uint16_t *) &PORT0PIPC6, (volatile uint16_t *) &PORT0PIBC6, (volatile uint16_t *) &PORT0PPR6, (volatile uint16_t *) &PORT0PD6, (volatile uint16_t *) &PORT0PU6, (volatile uint32_t *) &PORT0PODC6, (volatile uint32_t *) &PORT0PDSC6},
	
	{ (volatile uint16_t *) &PORT0PBDC8, (volatile uint16_t *) &PORT0P8, (volatile uint16_t *) &PORT0PNOT8, (volatile uint16_t *) &PORT0PM8, (volatile uint16_t *) &PORT0PMC8, (volatile uint16_t *) &PORT0PFC8, (volatile uint16_t *) &PORT0PFCE8, (volatile uint16_t *) &PORT0PFCAE8, (volatile uint16_t *) &PORT0PIPC8, (volatile uint16_t *) &PORT0PIBC8, (volatile uint16_t *) &PORT0PPR8, (volatile uint16_t *) &PORT0PD8, (volatile uint16_t *) &PORT0PU8, (volatile uint32_t *) &PORT0PODC8, (volatile uint32_t *) &PORT0PDSC8},
	{ (volatile uint16_t *) &PORT0PBDC9, (volatile uint16_t *) &PORT0P9, (volatile uint16_t *) &PORT0PNOT9, (volatile uint16_t *) &PORT0PM9, (volatile uint16_t *) &PORT0PMC9, (volatile uint16_t *) &PORT0PFC9, (volatile uint16_t *) &PORT0PFCE9, (volatile uint16_t *) &PORT0PFCAE9, (volatile uint16_t *) &PORT0PIPC9, (volatile uint16_t *) &PORT0PIBC9, (volatile uint16_t *) &PORT0PPR9, (volatile uint16_t *) &PORT0PD9, (volatile uint16_t *) &PORT0PU9, (volatile uint32_t *) &PORT0PODC9, (volatile uint32_t *) &PORT0PDSC9},
	{ (volatile uint16_t *) &PORT0PBDC10, (volatile uint16_t *) &PORT0P10, (volatile uint16_t *) &PORT0PNOT10, (volatile uint16_t *) &PORT0PM10, (volatile uint16_t *) &PORT0PMC10, (volatile uint16_t *) &PORT0PFC10, (volatile uint16_t *) &PORT0PFCE10, (volatile uint16_t *) &PORT0PFCAE10, (volatile uint16_t *) &PORT0PIPC10, (volatile uint16_t *) &PORT0PIBC10, (volatile uint16_t *) &PORT0PPR10, (volatile uint16_t *) &PORT0PD10, (volatile uint16_t *) &PORT0PU10, (volatile uint32_t *) &PORT0PODC10, (volatile uint32_t *) &PORT0PDSC10},
	{ (volatile uint16_t *) &PORT0PBDC11, (volatile uint16_t *) &PORT0P11, (volatile uint16_t *) &PORT0PNOT11, (volatile uint16_t *) &PORT0PM11, (volatile uint16_t *) &PORT0PMC11, (volatile uint16_t *) &PORT0PFC11, (volatile uint16_t *) &PORT0PFCE11, (volatile uint16_t *) &PORT0PFCAE11, (volatile uint16_t *) &PORT0PIPC11, (volatile uint16_t *) &PORT0PIBC11, (volatile uint16_t *) &PORT0PPR11, (volatile uint16_t *) &PORT0PD11, (volatile uint16_t *) &PORT0PU11, (volatile uint32_t *) &PORT0PODC11, (volatile uint32_t *) &PORT0PDSC11},
	{ (volatile uint16_t *) &PORT0PBDC12, (volatile uint16_t *) &PORT0P12, (volatile uint16_t *) &PORT0PNOT12, (volatile uint16_t *) &PORT0PM12, (volatile uint16_t *) &PORT0PMC12, (volatile uint16_t *) &PORT0PFC12, (volatile uint16_t *) &PORT0PFCE12, (volatile uint16_t *) &PORT0PFCAE12, (volatile uint16_t *) &PORT0PIPC12, (volatile uint16_t *) &PORT0PIBC12, (volatile uint16_t *) &PORT0PPR12, (volatile uint16_t *) &PORT0PD12, (volatile uint16_t *) &PORT0PU12, (volatile uint32_t *) &PORT0PODC12, (volatile uint32_t *) &PORT0PDSC12},
	
	{ (volatile uint16_t *) &PORT0PBDC17, (volatile uint16_t *) &PORT0P17, (volatile uint16_t *) &PORT0PNOT17, (volatile uint16_t *) &PORT0PM17, (volatile uint16_t *) &PORT0PMC17, (volatile uint16_t *) &PORT0PFC17, (volatile uint16_t *) &PORT0PFCE17, (volatile uint16_t *) &PORT0PFCAE17, (volatile uint16_t *) &PORT0PIPC17, (volatile uint16_t *) &PORT0PIBC17, (volatile uint16_t *) &PORT0PPR17, (volatile uint16_t *) &PORT0PD17, (volatile uint16_t *) &PORT0PU17, (volatile uint32_t *) &PORT0PODC17, (volatile uint32_t *) &PORT0PDSC17},
	{ (volatile uint16_t *) &PORT0PBDC18, (volatile uint16_t *) &PORT0P18, (volatile uint16_t *) &PORT0PNOT18, (volatile uint16_t *) &PORT0PM18, (volatile uint16_t *) &PORT0PMC18, (volatile uint16_t *) &PORT0PFC18, (volatile uint16_t *) &PORT0PFCE18, (volatile uint16_t *) &PORT0PFCAE18, (volatile uint16_t *) &PORT0PIPC18, (volatile uint16_t *) &PORT0PIBC18, (volatile uint16_t *) &PORT0PPR18, (volatile uint16_t *) &PORT0PD18, (volatile uint16_t *) &PORT0PU18, (volatile uint32_t *) &PORT0PODC18, (volatile uint32_t *) &PORT0PDSC18},
	{ (volatile uint16_t *) &PORT0PBDC19, (volatile uint16_t *) &PORT0P19, (volatile uint16_t *) &PORT0PNOT19, (volatile uint16_t *) &PORT0PM19, (volatile uint16_t *) &PORT0PMC19, (volatile uint16_t *) &PORT0PFC19, (volatile uint16_t *) &PORT0PFCE19, (volatile uint16_t *) &PORT0PFCAE19, (volatile uint16_t *) &PORT0PIPC19, (volatile uint16_t *) &PORT0PIBC19, (volatile uint16_t *) &PORT0PPR19, (volatile uint16_t *) &PORT0PD19, (volatile uint16_t *) &PORT0PU19, (volatile uint32_t *) &PORT0PODC19, (volatile uint32_t *) &PORT0PDSC19},
	{ (volatile uint16_t *) &PORT0PBDC20, (volatile uint16_t *) &PORT0P20, (volatile uint16_t *) &PORT0PNOT20, (volatile uint16_t *) &PORT0PM20, (volatile uint16_t *) &PORT0PMC20, (volatile uint16_t *) &PORT0PFC20, (volatile uint16_t *) &PORT0PFCE20, (volatile uint16_t *) &PORT0PFCAE20, (volatile uint16_t *) &PORT0PIPC20, (volatile uint16_t *) &PORT0PIBC20, (volatile uint16_t *) &PORT0PPR20, (volatile uint16_t *) &PORT0PD20, (volatile uint16_t *) &PORT0PU20, (volatile uint32_t *) &PORT0PODC20, (volatile uint32_t *) &PORT0PDSC20},
	{ (volatile uint16_t *) &PORT0PBDC21, (volatile uint16_t *) &PORT0P21, (volatile uint16_t *) &PORT0PNOT21, (volatile uint16_t *) &PORT0PM21, (volatile uint16_t *) &PORT0PMC21, (volatile uint16_t *) &PORT0PFC21, (volatile uint16_t *) &PORT0PFCE21, (volatile uint16_t *) &PORT0PFCAE21, (volatile uint16_t *) &PORT0PIPC21, (volatile uint16_t *) &PORT0PIBC21, (volatile uint16_t *) &PORT0PPR21, (volatile uint16_t *) &PORT0PD21, (volatile uint16_t *) &PORT0PU21, (volatile uint32_t *) &PORT0PODC21, (volatile uint32_t *) &PORT0PDSC21},
	{ (volatile uint16_t *) &PORT0PBDC22, (volatile uint16_t *) &PORT0P22, (volatile uint16_t *) &PORT0PNOT22, (volatile uint16_t *) &PORT0PM22, (volatile uint16_t *) &PORT0PMC22, (volatile uint16_t *) &PORT0PFC22, (volatile uint16_t *) &PORT0PFCE22, (volatile uint16_t *) &PORT0PFCAE22, (volatile uint16_t *) &PORT0PIPC22, (volatile uint16_t *) &PORT0PIBC22, (volatile uint16_t *) &PORT0PPR22, (volatile uint16_t *) &PORT0PD22, (volatile uint16_t *) &PORT0PU22, (volatile uint32_t *) &PORT0PODC22, (volatile uint32_t *) &PORT0PDSC22},
	{ (volatile uint16_t *) &PORT0PBDC23, (volatile uint16_t *) &PORT0P23, (volatile uint16_t *) &PORT0PNOT23, (volatile uint16_t *) &PORT0PM23, (volatile uint16_t *) &PORT0PMC23, (volatile uint16_t *) &PORT0PFC23, (volatile uint16_t *) &PORT0PFCE23, (volatile uint16_t *) &PORT0PFCAE23, (volatile uint16_t *) &PORT0PIPC23, (volatile uint16_t *) &PORT0PIBC23, (volatile uint16_t *) &PORT0PPR23, (volatile uint16_t *) &PORT0PD23, (volatile uint16_t *) &PORT0PU23, (volatile uint32_t *) &PORT0PODC23, (volatile uint32_t *) &PORT0PDSC23},
	{ (volatile uint16_t *) &PORT0PBDC24, (volatile uint16_t *) &PORT0P24, (volatile uint16_t *) &PORT0PNOT24, (volatile uint16_t *) &PORT0PM24, (volatile uint16_t *) &PORT0PMC24, (volatile uint16_t *) &PORT0PFC24, (volatile uint16_t *) &PORT0PFCE24, (volatile uint16_t *) &PORT0PFCAE24, (volatile uint16_t *) &PORT0PIPC24, (volatile uint16_t *) &PORT0PIBC24, (volatile uint16_t *) &PORT0PPR24, (volatile uint16_t *) &PORT0PD24, (volatile uint16_t *) &PORT0PU24, (volatile uint32_t *) &PORT0PODC24, (volatile uint32_t *) &PORT0PDSC24},
	
	{ (volatile uint16_t *) &PORT0APBDC0, (volatile uint16_t *) &PORT0AP0, (volatile uint16_t *) &PORT0APNOT0, (volatile uint16_t *) &PORT0APM0,                                 0,                                 0,                                  0,                                   0,                                  0, (volatile uint16_t *) &PORT0APIBC0, (volatile uint16_t *) &PORT0APPR0, (volatile uint16_t *) &PORT0APD0, (volatile uint16_t *) &PORT0APU0, (volatile uint32_t *) &PORT0APODC0, (volatile uint32_t *) &PORT0APDSC0},
	{ (volatile uint16_t *) &PORT0APBDC1, (volatile uint16_t *) &PORT0AP1, (volatile uint16_t *) &PORT0APNOT1, (volatile uint16_t *) &PORT0APM1,                                 0,                                 0,                                  0,                                   0,                                  0, (volatile uint16_t *) &PORT0APIBC1, (volatile uint16_t *) &PORT0APPR1, (volatile uint16_t *) &PORT0APD1, (volatile uint16_t *) &PORT0APU1, (volatile uint32_t *) &PORT0APODC1, (volatile uint32_t *) &PORT0APDSC1},
	{ (volatile uint16_t *) &PORT0APBDC2, (volatile uint16_t *) &PORT0AP2, (volatile uint16_t *) &PORT0APNOT2, (volatile uint16_t *) &PORT0APM2,                                 0,                                 0,                                  0,                                   0,                                  0, (volatile uint16_t *) &PORT0APIBC2, (volatile uint16_t *) &PORT0APPR2, (volatile uint16_t *) &PORT0APD2, (volatile uint16_t *) &PORT0APU2, (volatile uint32_t *) &PORT0APODC2, (volatile uint32_t *) &PORT0APDSC2},
	{ (volatile uint16_t *) &PORT0APBDC3, (volatile uint16_t *) &PORT0AP3, (volatile uint16_t *) &PORT0APNOT3, (volatile uint16_t *) &PORT0APM3,                                 0,                                 0,                                  0,                                   0,                                  0, (volatile uint16_t *) &PORT0APIBC3, (volatile uint16_t *) &PORT0APPR3, (volatile uint16_t *) &PORT0APD3, (volatile uint16_t *) &PORT0APU3, (volatile uint32_t *) &PORT0APODC3, (volatile uint32_t *) &PORT0APDSC3},
	{ (volatile uint16_t *) &PORT0APBDC4, (volatile uint16_t *) &PORT0AP4, (volatile uint16_t *) &PORT0APNOT4, (volatile uint16_t *) &PORT0APM4,                                 0,                                 0,                                  0,                                   0,                                  0, (volatile uint16_t *) &PORT0APIBC4, (volatile uint16_t *) &PORT0APPR4, (volatile uint16_t *) &PORT0APD4, (volatile uint16_t *) &PORT0APU4, (volatile uint32_t *) &PORT0APODC4, (volatile uint32_t *) &PORT0APDSC4},
	{ (volatile uint16_t *) &PORT0APBDC5, (volatile uint16_t *) &PORT0AP5, (volatile uint16_t *) &PORT0APNOT5, (volatile uint16_t *) &PORT0APM5,                                 0,                                 0,                                  0,                                   0,                                  0, (volatile uint16_t *) &PORT0APIBC5, (volatile uint16_t *) &PORT0APPR5, (volatile uint16_t *) &PORT0APD5, (volatile uint16_t *) &PORT0APU5, (volatile uint32_t *) &PORT0APODC5, (volatile uint32_t *) &PORT0APDSC5},
	
};

/*===========================================================================*/
/* Functions */
/*===========================================================================*/

/*****************************************************************************
** Function:    R_PORT_SetGpioDirection
** Description: Set Port_Pin direction.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
**              enIoDirect: Direction
** Return:      None
******************************************************************************/
void R_PORT_SetGpioDirection(enIoPort Port, uint8_t Pin, enIoDirect dir)
{
	switch (dir) {
		case R_IoInput:
			*PortList[Port].PM_Reg |= 1 << Pin;
			*PortList[Port].PIBC_Reg |= 1 << Pin; // Enable input buffer
			break;
		case R_IoOutput:
			*PortList[Port].PM_Reg &= ~(1 << Pin);
			*PortList[Port].PBDC_Reg |= 1 << Pin; // Enable input buffer, Bidirectional mode.
			break;
		case R_IoHighZ:
			*PortList[Port].PM_Reg |= 1 << Pin;
			*PortList[Port].PIBC_Reg &= ~(1 << Pin); // Disable input buffer
			break;
		default:
			break;
	}
}

/*****************************************************************************
** Function:    R_PORT_WriteOutput
** Description: Set Port_Pin output level.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
**              Level: Output level High or Low
** Return:      None
******************************************************************************/
void R_PORT_WriteOutput(enIoPort Port, uint8_t Pin, enIolevel Level)
{
	if (Level == R_Io_Low) {
		*PortList[Port].P_Reg &= ~(1u << Pin);
	} else { /* Level = R_Io_Hig */
		*PortList[Port].P_Reg |= (1u << Pin);
	}
}

/*****************************************************************************
** Function:    R_PORT_ToggleGpioOutput
** Description: Toggles the output level of Port_Pin.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
** Return:      None
******************************************************************************/
void R_PORT_ToggleGpioOutput(enIoPort Port, uint8_t Pin)
{
	*PortList[Port].PNOT_Reg |= 1 << Pin;
}

/*****************************************************************************
** Function:    R_PORT_ReadInput
** Description: Gets the state of a output Pin.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
** Return:      0 - Pin is low
**              1 - Pin is high
******************************************************************************/
enIolevel R_PORT_ReadOutput(enIoPort Port, uint8_t Pin)
{
	uint16_t PortLevel;
	
	PortLevel = *PortList[Port].P_Reg;
	PortLevel &= 1 << Pin;
	
	if (PortLevel == 0) {
		return R_Io_Low;
	} else {
		return R_Io_Hig;
	}
}

/*****************************************************************************
** Function:    R_PORT_ReadInput
** Description: Gets the state of a input Pin.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
** Return:      0 - Pin is low
**              1 - Pin is high
******************************************************************************/
enIolevel R_PORT_ReadInput(enIoPort Port, uint8_t Pin)
{
	uint16_t PortLevel;
	
	PortLevel = *PortList[Port].PPR_Reg;
	PortLevel &= 1 << Pin;
	
	if (PortLevel == 0) {
		return R_Io_Low;
	} else {
		return R_Io_Hig;
	}
}

/*****************************************************************************
** Function:    R_PORT_SetOutputDrive
** Description: Set output drive strength.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
**              dri: enOutputDrive
** Return:      None
******************************************************************************/
void R_PORT_SetOutputDrive(enIoPort Port, uint8_t Pin, enOutputDrive dri)
{
	uint32_t loc_pdscValue = (*PortList[Port].PDSC_Reg);
	
	switch (dri) {
		case R_LowDrive:
			loc_pdscValue &= ~(1 << Pin);
			break;
		case R_HigDrive:
			loc_pdscValue |= (1 << Pin);
			break;
		default:
			break;
	}
	// protected_write(*PortList[Port].PKCPROT_Reg, *PortList[Port].PPROTS_Reg, *PortList[Port].PDSC_Reg, loc_pdscValue);
	*PortList[Port].PDSC_Reg = loc_pdscValue;
}

/*****************************************************************************
** Function:    R_PORT_SetOutputMode
** Description: Sets pin characteristics to push-pull or open-drain.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
** Return:      None
******************************************************************************/
void R_PORT_SetOutputMode(enIoPort Port, uint8_t Pin, enOutputMode mode)
{
	uint32_t loc_podcValue = *PortList[Port].PODC_Reg;
	
	switch (mode) {
		case R_Out_PP:
			loc_podcValue &= ~(1 << Pin);
			break;
		case R_Out_OD:
			loc_podcValue |= 1 << Pin;
			break;
		default:
			break;
	}
	// protected_write(*PortList[Port].PKCPROT_Reg, *PortList[Port].PPROTS_Reg, *PortList[Port].PODC_Reg, loc_podcValue);
	*PortList[Port].PODC_Reg = loc_podcValue;
}

/*****************************************************************************
** Function:    R_PORT_SetInputPull
** Description: Set input pull up or down.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
**              pull: enInputPull
** Return:      None
******************************************************************************/
void R_PORT_SetInputPull(enIoPort Port, uint8_t Pin, enInputPull pull)
{
	switch (pull) {
		case R_In_Float:
			*PortList[Port].PU_Reg &= ~(1 << Pin);
			*PortList[Port].PD_Reg &= ~(1 << Pin);
			break;
		case R_In_Pu:
			*PortList[Port].PD_Reg &= ~(1 << Pin);
			*PortList[Port].PU_Reg |= 1 << Pin;
			break;
		case R_In_Pd:
			*PortList[Port].PU_Reg &= ~(1 << Pin);
			*PortList[Port].PD_Reg |= 1 << Pin;
			break;
		default:
			break;
	}
}

/*****************************************************************************
** Function:    R_PORT_SetIpControl
** Description: Set Input/Output direction control by IP(peripheral).
** Parameter:   Port: Portgroup
**              Pin: Pin Number
** Return:      None
******************************************************************************/
void R_PORT_SetIpControl(enIoPort Port, uint8_t Pin, bool en)
{
	if (en) {
		*PortList[Port].PIPC_Reg |= 1 << Pin;
	} else {
		*PortList[Port].PIPC_Reg &= ~(1 << Pin);
	}
}

/*****************************************************************************
** Function:    R_PORT_SetAltFunc
** Description: Configures Port_Pin to the chosen alternative function.
** Parameter:   Port: Portgroup
**              Pin: Pin Number
**              Alt: Alternative Function (Alt1-Alt7)
**              IO: Input/Output direction
** Return:      None
******************************************************************************/
void R_PORT_SetAltFunc(enIoPort Port, uint8_t Pin, enIoAlt Alt)
{
	switch (Alt) {
		case R_Io_Gpio:
			*PortList[Port].PMC_Reg &= ~(1u << Pin);
			return;
		case R_Io_Alt1:
			*PortList[Port].PFCAE_Reg &= ~(1 << Pin);
			*PortList[Port].PFCE_Reg &= ~(1 << Pin);
			*PortList[Port].PFC_Reg &= ~(1 << Pin);
			break;
		case R_Io_Alt2:
			*PortList[Port].PFCAE_Reg &= ~(1 << Pin);
			*PortList[Port].PFCE_Reg &= ~(1 << Pin);
			*PortList[Port].PFC_Reg |= 1 << Pin;
			break;
		case R_Io_Alt3:
			*PortList[Port].PFCAE_Reg &= ~(1 << Pin);
			*PortList[Port].PFCE_Reg |= 1 << Pin;
			*PortList[Port].PFC_Reg &= ~(1 << Pin);
			break;
		case R_Io_Alt4:
			*PortList[Port].PFCAE_Reg &= ~(1 << Pin);
			*PortList[Port].PFCE_Reg |= 1 << Pin;
			*PortList[Port].PFC_Reg |= 1 << Pin;
			break;
		case R_Io_Alt5:
			*PortList[Port].PFCAE_Reg |= 1 << Pin;
			*PortList[Port].PFCE_Reg &= ~(1 << Pin);
			*PortList[Port].PFC_Reg &= ~(1 << Pin);
			break;
		case R_Io_Alt6:
			*PortList[Port].PFCAE_Reg |= 1 << Pin;
			*PortList[Port].PFCE_Reg &= ~(1 << Pin);
			*PortList[Port].PFC_Reg |= 1 << Pin;
			break;
		case R_Io_Alt7:
			*PortList[Port].PFCAE_Reg |= 1 << Pin;
			*PortList[Port].PFCE_Reg |= 1 << Pin;
			*PortList[Port].PFC_Reg &= ~(1 << Pin);
			break;
		default:
			break;
	}
	*PortList[Port].PMC_Reg |= 1u << Pin;
}

/*****************************************************************************
** Function:    R_PORT_GpioInit
** Description: Gpio init
** Parameter:   Port: Portgroup
**              Pin: Pin Number
**              pull: enInputPull
** Return:      None
******************************************************************************/
void R_PORT_GpioInit(enIoPort Port, uint8_t Pin, stIoModeType *mode)
{
	switch (mode->Dir) {
		case R_IoInput:
			R_PORT_SetInputPull(Port, Pin, mode->InPull);
			break;
		case R_IoOutput:
			R_PORT_WriteOutput(Port, Pin, mode->OutLev);
			R_PORT_SetOutputDrive(Port, Pin, mode->OutDri);
			R_PORT_SetOutputMode(Port, Pin, mode->OutMode);
			break;
		default:
			break;
	}
	R_PORT_SetGpioDirection(Port, Pin, mode->Dir);
	R_PORT_SetAltFunc(Port, Pin, R_Io_Gpio);
}

