/***********************************************************************************************
    \file    Crc.h
    \brief

    \version
***********************************************************************************************/
#ifndef _CRC_H_
#define _CRC_H_

#include "CommLib.h"

uint8_t GetCRC8(const uint8_t *p, uint32_t Length);
uint8_t GetCRC8_CT(const uint8_t *p, uint32_t Length, uint8_t crc8);
uint16_t GetCRC16(const uint8_t *pBuf, uint32_t nEnd);

#endif /* END */
