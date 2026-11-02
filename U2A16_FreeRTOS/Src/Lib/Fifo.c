/***********************************************************************************************
    \file    Fifo.c
    \brief

    \version
***********************************************************************************************/
#include "Fifo.h"

/**
  * @brief      FIFO阻塞式数据放入
  * @retval     None
  * @param      fifo - 队列指针
  * @param      data - 指向需要放入队列的数据地址
  * @param      len  - 数据个数
  */
bool Fifo_BlockPushBuff(stFifoType *fifo, uint8_t *data, uint16_t len)
{
	uint32_t tmp_datalen = fifo->DataLen + len;
	if (len == 0 || fifo->BuffLen < tmp_datalen) {
		return false;
	}
	
	uint32_t tmp_head = fifo->Head + len;
	if (tmp_head < fifo->BuffLen) {
		memcpy(&fifo->Buffer[fifo->Head], &data[0], len);
		fifo->Head = tmp_head;
	} else {
		uint16_t tmp_len = fifo->BuffLen - fifo->Head;
		memcpy(&fifo->Buffer[fifo->Head], data, tmp_len);
		data += tmp_len;
		tmp_len = len - tmp_len;
		memcpy(&fifo->Buffer[0], data, tmp_len);
		fifo->Head = tmp_len;
	}
	fifo->DataLen = tmp_datalen;
	return true;
}

/**
  * @brief      FIFO覆盖式数据放入
  * @retval     None
  * @param      fifo - 队列指针
  * @param      data - 指向需要放入队列的数据地址
  * @param      len  - 数据个数
  */
bool Fifo_CoverPushBuff(stFifoType *fifo, uint8_t *data, uint16_t len)
{
	if (len == 0 || fifo->BuffLen < len) {
		return false;
	}
	
	uint32_t tmp_head = fifo->Head + len;
	if (tmp_head < fifo->BuffLen) {
		memcpy(&fifo->Buffer[fifo->Head], &data[0], len);
		fifo->Head = tmp_head;
	} else {
		uint16_t tmp_len = fifo->BuffLen - fifo->Head;
		memcpy(&fifo->Buffer[fifo->Head], data, tmp_len);
		data += tmp_len;
		tmp_len = len - tmp_len;
		memcpy(&fifo->Buffer[0], data, tmp_len);
		fifo->Head = tmp_len;
	}
	
	uint32_t tmp_datalen = fifo->DataLen + len;
	if (fifo->BuffLen < tmp_datalen) {
		fifo->Tail = fifo->Head;
		fifo->DataLen = fifo->BuffLen;
	}
	fifo->DataLen = tmp_datalen;
	return true;
}

/**
  * @brief      FIFO数据取出
  * @retval     None
  * @param      fifo - 队列指针
  * @param      data - 指向需要取出队列的数据地址
  * @param      len  - 数据个数
  */
bool Fifo_PopBuff(stFifoType *fifo, uint8_t *data, uint16_t len)
{
	if (len == 0 || fifo->DataLen < len) {
		return false;
	}
	
	uint32_t tmp_tail = fifo->Tail + len;
	if (tmp_tail < fifo->BuffLen) {
		memcpy(&data[0], &fifo->Buffer[fifo->Tail], len);
		fifo->Tail = tmp_tail;
	} else {
		uint16_t tmp_len = fifo->BuffLen - fifo->Tail;
		memcpy(data, &fifo->Buffer[fifo->Tail], tmp_len);
		data += tmp_len;
		tmp_len = len - tmp_len;
		memcpy(data, &fifo->Buffer[0], tmp_len);
		fifo->Tail = tmp_len;
	}
	fifo->DataLen -= len;
	return true;
}

