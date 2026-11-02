/***********************************************************************************************
    \file    Bsp_Spi.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_SPI_H_
#define _BSP_SPI_H_

#include "CommLib.h"
#include "Fifo.h"

// 定义SPI通道
typedef enum {
	SPI_CH1,
	// SPI_CH2,
	SPI_CH_MAX,
} enBspSpiChType;

#define SPI_USE_DMA			 0

#endif /* END */
