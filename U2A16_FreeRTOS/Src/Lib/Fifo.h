/***********************************************************************************************
    \file    Fifo.h
    \brief

    \version
***********************************************************************************************/
#ifndef _FIFO_H_
#define _FIFO_H_

#include "CommLib.h"

// 定义FIFO队列结构
typedef struct {
	uint16_t Head; /*!< 数据头位置 */
	uint16_t Tail; /*!< 数据尾位置 */
	uint16_t BuffLen; /*!< 缓冲空间的长度 */
	uint16_t DataLen; /*!< 有效数据的长度 */
	uint8_t *Buffer; /*!< 接收缓冲区 */
} stFifoType;

bool Fifo_BlockPushBuff(stFifoType *fifo, uint8_t *data, uint16_t len);
bool Fifo_CoverPushBuff(stFifoType *fifo, uint8_t *data, uint16_t len);
bool Fifo_PopBuff(stFifoType *fifo, uint8_t *data, uint16_t len);



#endif /* END */
