/***********************************************************************************************
    \file    Bsp_Can_Cfg.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_CAN_CFG_H_
#define _BSP_CAN_CFG_H_

#include "Bsp_Can_Api.h"

// 收发缓存定义
#define CAN_DEFAULT_SIZE	(15)	/*!< 默认的FIFO缓存大小 */
// Can1
stBspCanDataType gCan1RxBuffer[CAN_DEFAULT_SIZE] = {0};
stBspCanDataType gCan1TxBuffer[CAN_DEFAULT_SIZE] = {0};
// Can2
stBspCanDataType gCan2RxBuffer[CAN_DEFAULT_SIZE] = {0};
stBspCanDataType gCan2TxBuffer[CAN_DEFAULT_SIZE] = {0};
// Can3
stBspCanDataType gCan3RxBuffer[CAN_DEFAULT_SIZE] = {0};
stBspCanDataType gCan3TxBuffer[CAN_DEFAULT_SIZE] = {0};

static stFifoType g_Can_Rx_Fifo[CAN_CH_MAX] = {
	{
		0, // Head
		0, // Tail;
		sizeof(gCan1RxBuffer), // BuffLen
		0, // DataLen
		(uint8_t *)gCan1RxBuffer, // *Buffer
	},
	{
		0, // Head
		0, // Tail;
		sizeof(gCan2RxBuffer), // BuffLen
		0, // DataLen
		(uint8_t *)gCan2RxBuffer, // *Buffer
	},
	{
		0, // Head
		0, // Tail;
		sizeof(gCan3RxBuffer), // BuffLen
		0, // DataLen
		(uint8_t *)gCan3RxBuffer, // *Buffer
	},
};
static stFifoType g_Can_Tx_Fifo[CAN_CH_MAX] = {
	{
		0, // Head
		0, // Tail;
		sizeof(gCan1TxBuffer), // BuffLen
		0, // DataLen
		(uint8_t *)gCan1TxBuffer, // *Buffer
	},
	{
		0, // Head
		0, // Tail;
		sizeof(gCan2TxBuffer), // BuffLen
		0, // DataLen
		(uint8_t *)gCan2TxBuffer, // *Buffer
	},
	{
		0, // Head
		0, // Tail;
		sizeof(gCan3TxBuffer), // BuffLen
		0, // DataLen
		(uint8_t *)gCan3TxBuffer, // *Buffer
	},
};

typedef struct {
	enCanType Dev;
	stCanChInitType Init;
} stCanDevType;

/*Can的底层接口定义*/
static const stCanDevType g_Can_Device[CAN_CH_MAX] = {
	{RS_CAN2, {500000, 80, 2000000, 80}},
	{RS_CAN4, {500000, 80, 2000000, 80}},
	{RS_CAN6, {500000, 80, 2000000, 80}},
};

// CAN Rx rule table
//#pragma default_variable_attributes = __root @ "DATAFLASH" // 空间定义起始
//#pragma location = "DATAFLASH"
static const enCanChRxRuleNumType g_CanChRxRuleNum = {
	.Rule_Num_Ch0 = 0,		/* Channel 0 Rx rule number , up to 255*/
	.Rule_Num_Ch1 = 0,		/* Channel 1 Rx rule number , up to 255*/
	.Rule_Num_Ch2 = 1,		/* Channel 2 Rx rule number , up to 255*/
	.Rule_Num_Ch3 = 0,		/* Channel 3 Rx rule number , up to 255*/
	.Rule_Num_Ch4 = 1,		/* Channel 4 Rx rule number , up to 255*/
	.Rule_Num_Ch5 = 0,		/* Channel 5 Rx rule number , up to 255*/
	.Rule_Num_Ch6 = 1,		/* Channel 6 Rx rule number , up to 255*/
	.Rule_Num_Ch7 = 0,		/* Channel 7 Rx rule number , up to 255*/
};
//#pragma location = "DATAFLASH"
static const Canfd_RxRuleType g_CanRxRule_Table[] = {
	/* CAN 0 reception rules */
	
	/* CAN 1 reception rules */
	
	/* CAN 2 reception rules */
	{0x1FFFFFFF, 0x00000000}, /* NO.000 : ID = H'0~1FFFFFFF will be accepted */
	/* CAN 3 reception rules */
	
	/* CAN 4 reception rules */
	{0x1FFFFFFF, 0x00000000}, /* NO.000 : ID = H'0~1FFFFFFF will be accepted */
	/* CAN 5 reception rules */
	
	/* CAN 6 reception rules */
	{0x1FFFFFFF, 0x00000000}, /* NO.000 : ID = H'0~1FFFFFFF will be accepted */
};

//#pragma default_variable_attributes = // 空间定义结束

#endif /* END */
