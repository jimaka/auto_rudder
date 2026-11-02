/***********************************************************************************************
    \file    Bsp_Can_Api.c
    \brief

    \version
***********************************************************************************************/
#include "r_rscanfd.h"
#include "Bsp_Can.h"
//#include "Bsp_Rom.h"
#include "Bsp_Can_Cfg.h"

//stBspCanDataType结构体去掉数组can_data长度的剩余长度，用于动态push和pop数据，实际读取和发送的数据长度可能是可变的
//计算偏移量，64是can_data长度，pop时，先取1个字节DataLength值，再根据DataLength值取剩余数据
#define gDataTypeLengthOffset		sizeof(stBspCanDataType) - 64
bool BspCanMute = 0;

/*!
    \brief      Bsp_Can_Mute
    \param[in]  mute：为1时设置禁言；为0时取消禁言
    \param[out] none
    \retval     none
*/
void Bsp_Can_Mute(bool mute)
{
	BspCanMute = mute;
}

/*!
    \brief      Bsp_Can_RxApi
    \param[in]  none
    \param[out] none
    \retval     none
*/
static void Bsp_Can_RxApi(enBspCanChType dev, stBspCanDataType *data)
{
	Canfd_FrameType RxMessage;
	
	R_RSCANFD_TRxFIFOBufferRead(g_Can_Device[dev].Dev, &RxMessage); /* Recieve */
	
	data->DataLength = R_RSCAN0FD_GetRealDLC(RxMessage); //获取实际数据长度
	data->ProtocolVer = (enBspCanProtocolVer)RxMessage.FDF;
	data->FrameFormat = (enBspCanFrameFormat)RxMessage.RTR;
	data->FrameType = (enBspCanFrameType)RxMessage.IDE;
	data->can_id = RxMessage.ID;
	memcpy(data->can_data, RxMessage.DB, data->DataLength);
}

/*!
    \brief      Bsp_Can_TxApi
    \param[in]  none
    \param[out] none
    \retval     none
*/
static void Bsp_Can_TxApi(enBspCanChType dev, stBspCanDataType *data)
{
	Canfd_FrameType TxMessage;
	
	R_RSCAN0FD_SetFrameDLC(&TxMessage, data->DataLength);   //配置数据帧的数据长度
	TxMessage.FDF = data->ProtocolVer;
	if (TxMessage.FDF == CANFD_CANFD_FRAME) {
		TxMessage.BRS = TMBRS_BITRATE_CHANGE; //默认配置FD的数据场速率可变，如果以后需要上层选择，可以放到stBspCanDataType中增加设置
		TxMessage.ESI = TMESI_ERR_PASSIVE;
	}
	TxMessage.RTR = data->FrameFormat;
	TxMessage.IDE = data->FrameType;
	TxMessage.ID = data->can_id;
	memcpy(TxMessage.DB, data->can_data, data->DataLength);
	
	R_RSCAN0FD_TxQueueSend(g_Can_Device[dev].Dev, &TxMessage); /* Transmit */
}

/*!
    \brief      Bsp_Can_Rx
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Bsp_Can_Rx(enBspCanChType dev, stBspCanDataType *data)
{
	bool ret = false;
	
	R_RSCAN0FD_SetRxInterrupt(g_Can_Device[dev].Dev, false);
	
	if (Fifo_PopBuff(&g_Can_Rx_Fifo[dev], (uint8_t *)data, 1)) {
		if (Fifo_PopBuff(&g_Can_Rx_Fifo[dev], ((uint8_t *)data + 1), (data->DataLength + gDataTypeLengthOffset - 1))) {
			ret = true;
		} else
			ret = false;
	}
	
	R_RSCAN0FD_SetRxInterrupt(g_Can_Device[dev].Dev, true);
	
	return ret;
}

/*!
    \brief      Bsp_Can_Tx
    \param[in]  none
    \param[out] none
    \retval     none
*/
bool Bsp_Can_Tx(enBspCanChType dev, stBspCanDataType *data)
{
	bool ret = false;
	
	if(BspCanMute&&(data->can_id < 0x700))//诊断时静默处理
		return ret;
	
	if (((data->ProtocolVer == CLASSICAL_CAN) && (data->DataLength > 8)) || ((data->ProtocolVer == CAN_FD) && (data->DataLength > 64))) //判断数据长度
		return ret;
	
	R_RSCAN0FD_SetTxInterrupt(g_Can_Device[dev].Dev, false);
	
	if (R_RSCANFD_TxQueueFullFlag(g_Can_Device[dev].Dev)) { // 判断发送状态
		// 说明底层CAN缓存已满，则放到bsp的fifo中
		if (Fifo_BlockPushBuff(&g_Can_Tx_Fifo[dev], (uint8_t *)data, (data->DataLength + gDataTypeLengthOffset))) {
			ret = true;
		}
	} else {
		// CAN底层缓存未满，优先往底层发送
		Bsp_Can_TxApi(dev, data);
	}
	
	R_RSCAN0FD_SetTxInterrupt(g_Can_Device[dev].Dev, true);
	
	return ret;
}

/*!
    \brief      Bsp_Can_RxIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Can_RxIRQ(enBspCanChType dev)
{
	stBspCanDataType data;
	Canfd_FrameType RxMessage;
	
	while (!R_RSCANFD_TRxFIFOEmptyFlag(g_Can_Device[dev].Dev)) {
		Bsp_Can_RxApi(dev, &data);
		if (!Fifo_BlockPushBuff(&g_Can_Rx_Fifo[dev], (uint8_t *)&data, (data.DataLength + gDataTypeLengthOffset))) {
			break; // BlockPush
		}
	}
}

/*!
    \brief      Bsp_Can_TxIRQ
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Can_TxIRQ(enBspCanChType dev)
{
	stBspCanDataType data;
	Canfd_FrameType TxMessage = {0};
	
	//获取数据长度
	if (Fifo_PopBuff(&g_Can_Tx_Fifo[dev], (uint8_t *)&data, 1)) {
		if (Fifo_PopBuff(&g_Can_Tx_Fifo[dev], ((uint8_t *)&data + 1), (data.DataLength + gDataTypeLengthOffset - 1))) {
			Bsp_Can_TxApi(dev, &data);
		}
	}
}

/*!
    \brief      Bsp_Can_RxIRQClear
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Can_RxIRQClear(enBspCanChType dev)
{
	R_RSCANFD_TRxFIFOClearIrq(g_Can_Device[dev].Dev);
}

/*!
    \brief      Bsp_Can_TxIRQClear
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Can_TxIRQClear(enBspCanChType dev)
{
	R_RSCANFD_TxQueueClearIrq(g_Can_Device[dev].Dev); /* clear CAN TX interrupt */
}

/*!
    \brief      Bsp_Can_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Can_Init(void)
{
	uint8_t i;
	// CAN初始化流程要严格按照一下顺序！
	R_RSCAN0FD_GlobleInit();
	
	R_RSCANFD_SetRxRule(&g_CanChRxRuleNum, g_CanRxRule_Table);
	
	for (i = 0; i < CAN_CH_MAX; i++) {
		R_RSCAN0FD_ChannelInit(g_Can_Device[i].Dev, &g_Can_Device[i].Init);
	}
	
	R_RSCANFD_GlobleOperating();
	
	for (i = 0; i < CAN_CH_MAX; i++) {
		R_RSCAN0FD_ChannelCommunication(g_Can_Device[i].Dev);
	}
}


