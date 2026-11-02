/***********************************************************************************************
    \file    Bsp_Can_Api.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_CAN_API_H_
#define _BSP_CAN_API_H_

#include "Bsp_Can.h"

//定义Can协议版本
typedef enum {
	CLASSICAL_CAN,
	CAN_FD,
	
} enBspCanProtocolVer;
//定义Can帧格式
typedef enum {
	CAN_DATA_FRAME,
	CAN_REMOTE_FRAME,
	
} enBspCanFrameFormat;
//定义Can帧类型
typedef enum {
	CAN_STANDARD_ID,
	CAN_EXTENDED_ID,
	
} enBspCanFrameType;

// CAN接口通信数据格式, 不要动DataLength的位置和长度，接受和发送FIFO根据此数据长度灵活push和pop数据
typedef struct {
	uint8_t DataLength;                 //数据长度，最大长度->Classical CAN frame：8；CAN FD frame：64.、
	
	enBspCanProtocolVer ProtocolVer;      //协议版本，1-> CAN FD frame; 0->Classical CAN frame
	enBspCanFrameFormat FrameFormat;      //帧格式，Classical CAN frame：0->Data frame;1->Remote frame ./ CAN FD frame: set 0.
	enBspCanFrameType FrameType;          //帧类型，1->拓展帧(Extended ID); 0->标准帧(Standard ID)
	
	uint32_t can_id;
	uint8_t can_data[64];
} stBspCanDataType;

void Bsp_Can_Mute(bool mute);
bool Bsp_Can_Rx(enBspCanChType dev, stBspCanDataType *data);
bool Bsp_Can_Tx(enBspCanChType dev, stBspCanDataType *data);
void Bsp_Can_RxIRQ(enBspCanChType dev);
void Bsp_Can_TxIRQ(enBspCanChType dev);
void Bsp_Can_RxIRQClear(enBspCanChType dev);
void Bsp_Can_TxIRQClear(enBspCanChType dev);
void Bsp_Can_Init(void);

#endif /* END */
