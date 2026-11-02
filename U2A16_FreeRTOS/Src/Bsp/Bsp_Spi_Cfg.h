/***********************************************************************************************
    \file    Bsp_Spi_Cfg.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_SPI_CFG_H_
#define _BSP_SPI_CFG_H_

#include "r_csi.h"
//#include "r_dma.h"

#include "Bsp_Gpio_Api.h"

#include "Bsp_Spi_Api.h"

/***********************************************************************************************/
//#define GPIO_SPI_MOSI_PORT			 Port20
//#define GPIO_SPI_MOSI_PIN			 0
//#define GPIO_SPI_MISO_PORT           Port20
//#define GPIO_SPI_MISO_PIN			 1
//#define GPIO_SPI_CLK_PORT			 Port20
//#define GPIO_SPI_CLK_PIN			 2

/*********************************************************SPI的DMA相关定义*****************************************************************/
#if (SPI_USE_DMA == 1)

#define SPI_DMA_BUFF_SIZE	(256)	/*!< 默认的SPI的DMA缓存大小，这里要与DMA的设置一直 */

// SPI1
#pragma location = _DMAC00_DESTINATION_ADDRESS
uint8_t g_SpiCh1DmaRxBuff[SPI_DMA_BUFF_SIZE] = {0};

#pragma location = _DMAC01_SOURCE_ADDRESS
uint8_t g_SpiCh1DmaTxBuff[SPI_DMA_BUFF_SIZE] = {0};

// SPI2
#pragma location = _DMAC02_DESTINATION_ADDRESS
uint8_t g_SpiCh2DmaRxBuff[SPI_DMA_BUFF_SIZE] = {0};

#pragma location = _DMAC03_SOURCE_ADDRESS
uint8_t g_SpiCh2DmaTxBuff[SPI_DMA_BUFF_SIZE] = {0};

///*Spi的相关DMA接口定义*/
//typedef struct {
//	enDmaType RxDma_Dev;
//	uint8_t *Rx_DmaBuff;
//	enDmaType TxDma_Dev;
//	uint8_t *Tx_DmaBuff;
//} stSpiDmaType;
//
//#pragma object_attribute = __root
//static const stSpiDmaType g_Spi_Dma[SPI_CH_MAX] = {
//	{RS_DMA00,		g_SpiCh1DmaRxBuff,		RS_DMA01,		g_SpiCh1DmaTxBuff},
//	{RS_DMA02,		g_SpiCh2DmaRxBuff,		RS_DMA03,		g_SpiCh2DmaTxBuff},
//};

#endif

/*********************************************************SPI的FIFO相关定义*****************************************************************/
// 收发缓存定义
#define SPI_DEFAULT_SIZE	(512)	/*!< 默认的FIFO缓存大小 */
// Spi1
uint8_t gSpi1RxBuffer[SPI_DEFAULT_SIZE] = {0};
uint8_t gSpi1TxBuffer[SPI_DEFAULT_SIZE] = {0};
stFifoType g_Spi1_Rx_Fifo = {
	0, // Head
	0, // Tail;
	sizeof(gSpi1RxBuffer), // BuffLen
	0, // DataLen
	gSpi1RxBuffer, // *Buffer
};
stFifoType g_Spi1_Tx_Fifo = {
	0, // Head
	0, // Tail;
	sizeof(gSpi1TxBuffer), // BuffLen
	0, // DataLen
	gSpi1TxBuffer, // *Buffer
};

// Spi2
//uint8_t gSpi2RxBuffer[SPI_DEFAULT_SIZE] = {0};
//uint8_t gSpi2TxBuffer[SPI_DEFAULT_SIZE] = {0};
//stFifoType g_Spi2_Rx_Fifo = {
//	0, // Head
//	0, // Tail;
//	sizeof(gSpi2RxBuffer), // BuffLen
//	0, // DataLen
//	gSpi2RxBuffer, // *Buffer
//};
//stFifoType g_Spi2_Tx_Fifo = {
//	0, // Head
//	0, // Tail;
//	sizeof(gSpi2TxBuffer), // BuffLen
//	0, // DataLen
//	gSpi2TxBuffer, // *Buffer
//};

/*Spi的相关接口定义*/
typedef struct {
	enSpiType Spi_Dev;
	enBspGpioType Spi_Io; // 主设备可以定义片选脚引脚，从设备可以定义数据读取通知引脚
	stFifoType *Rx_Fifo;
	stFifoType *Tx_Fifo;
} stSpiType;

static const stSpiType g_Spi_Device[SPI_CH_MAX] = {
	{RS_CSIH1,		GPIO_SPI_M_CS,		&g_Spi1_Rx_Fifo,		&g_Spi1_Tx_Fifo},
//	{RS_CSIH2,		GPIO_SPI_M_REQ,		&g_Spi2_Rx_Fifo,		&g_Spi2_Tx_Fifo},
};

#endif /* END */
