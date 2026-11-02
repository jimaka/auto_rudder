/*===========================================================================*/
/* Project:  F1x StarterKit V3 Sample Software                               */
/* Module :  r_port.h                                                        */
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
#ifndef R_PORT_H
#define R_PORT_H

#include "r_device.h"

/*===========================================================================*/
/* Defines */
/*===========================================================================*/

/* Enumeration for mode of port pins */
typedef enum {
	R_IoInput,
	R_IoOutput,
	R_IoHighZ,
} enIoDirect;

typedef enum {
	R_Io_Low,
	R_Io_Hig,
} enIolevel;

typedef enum {
	R_LowDrive,
	R_HigDrive,
} enOutputDrive;

typedef enum {
	R_Out_PP,
	R_Out_OD,
} enOutputMode;

typedef enum {
	R_In_Float,
	R_In_Pu,
	R_In_Pd,
} enInputPull;

/* Enumeration for alternative functions of port pins */
typedef enum {
	R_Io_Gpio,
	R_Io_Alt1,
	R_Io_Alt2,
	R_Io_Alt3,
	R_Io_Alt4,
	R_Io_Alt5,
	R_Io_Alt6,
	R_Io_Alt7
} enIoAlt;

/* Enumeration for analog filter signals */
typedef enum {
	R_FCLA_INTP0 = 0,
	R_FCLA_INTP1,
	R_FCLA_INTP2,
	R_FCLA_INTP3,
	R_FCLA_INTP4,
	R_FCLA_INTP5,
	R_FCLA_INTP6,
	R_FCLA_INTP7,
	R_FCLA_INTP8,
	R_FCLA_INTP9,
	R_FCLA_INTP10,
	R_FCLA_INTP11,
	R_FCLA_INTP12,
	R_FCLA_INTP13,
	R_FCLA_INTP14,
	R_FCLA_INTP15,
	R_FCLA_NMI = 0x10
} enIoFclaSignal;

/* Enumeration for ports corresponding to the PortList */
typedef enum {
	Port0 = 0,
	Port1,
	Port2,
	Port3,
	Port4,
	Port5,
	Port6,
	
	Port8,
	Port9,
	Port10,
	Port11,
	Port12,
	
	Port17,
	Port18,
	Port19,
	Port20,
	Port21,
	Port22,
	Port23,
	Port24,
	
	APort0,
	APort1,
	APort2,
	APort3,
	APort4,
	APort5,
	
} enIoPort;

typedef struct {
	enIoDirect Dir;
	enIolevel OutLev;
	enOutputDrive OutDri;
	enOutputMode OutMode;
	enInputPull InPull;
} stIoModeType;

/*===========================================================================*/
/* Function defines */
/*===========================================================================*/
void R_PORT_SetGpioDirection(enIoPort Port, uint8_t Pin, enIoDirect dir);
void R_PORT_WriteOutput(enIoPort Port, uint8_t Pin, enIolevel Level);
void R_PORT_ToggleGpioOutput(enIoPort Port, uint8_t Pin);
enIolevel R_PORT_ReadOutput(enIoPort Port, uint8_t Pin);
enIolevel R_PORT_ReadInput(enIoPort Port, uint8_t Pin);
void R_PORT_SetOutputDrive(enIoPort Port, uint8_t Pin, enOutputDrive dri);
void R_PORT_SetOutputMode(enIoPort Port, uint8_t Pin, enOutputMode mode);
void R_PORT_SetInputPull(enIoPort Port, uint8_t Pin, enInputPull pull);
void R_PORT_SetIpControl(enIoPort Port, uint8_t Pin, bool en);
void R_PORT_SetAltFunc(enIoPort Port, uint8_t Pin, enIoAlt Alt);
void R_PORT_GpioInit(enIoPort Port, uint8_t Pin, stIoModeType *mode);

#endif /* R_PORT_H */
