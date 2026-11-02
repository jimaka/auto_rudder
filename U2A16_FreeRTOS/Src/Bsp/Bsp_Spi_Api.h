/***********************************************************************************************
    \file    Bsp_Spi_Api.h
    \brief

    \version
***********************************************************************************************/
#ifndef _BSP_SPI_API_H_
#define _BSP_SPI_API_H_

#include "Bsp_Spi.h"

void Bsp_Spi_SendAndRead(enBspSpiChType dev, uint8_t *buff, uint16_t len);
uint16_t Bsp_Spi_GetRxLen(enBspSpiChType dev);
uint16_t Bsp_Spi_GetTxLen(enBspSpiChType dev);
bool Bsp_Spi_Rx(enBspSpiChType dev, uint8_t *data, uint16_t len);
bool Bsp_Spi_Tx(enBspSpiChType dev, uint8_t *data, uint16_t len);
void Bsp_Spi_RxIRQ(enBspSpiChType dev);
void Bsp_Spi_TxIRQ(enBspSpiChType dev);
void Bsp_Spi_ErIRQ(enBspSpiChType dev);
void Bsp_Spi_Init(void);

#endif /* END */
