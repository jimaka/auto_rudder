/***********************************************************************************************
    \file    Lrc.c
    \brief

    \version
***********************************************************************************************/
#include "Lrc.h"

//获得LRC校验码
uint8_t GetLRCCheck(const uint8_t *buffer, uint8_t len)
{
	uint8_t i = 0;
	uint8_t checksum = 0;
	for (i = 0; i < len; i++) {
		checksum += buffer[i];
	}
	return 0x100 - checksum;
}
