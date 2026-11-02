/***********************************************************************************************
    \file    interrupt.c
    \brief

    \version
***********************************************************************************************/
//#include "iodefine.h"
//#include "r_dma.h"

#include "os_func.h"

#include "Bsp.h"

uint8_t spi_cnt = 0;
//Bsp_Irq_ApiFuncType Bsp_Irq_ApiTimer1 = NULL;

/****************************MCU各类中断函数，根据具体硬件来实现**************************/
// 开始添加中断函数
#pragma default_function_attributes = __interrupt

/***********************************************************************************************************************
* Function Name: r_Config_MSPI00_interrupt_error
* Description  : This function is MSPI00 error interrupt service routine
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = EIINT253_vector
void r_Config_MSPI00_interrupt_error(void)
{
	Bsp_Spi_ErIRQ(SPI_CH1);
}

#if (SPI_USE_DMA == 0)

/***********************************************************************************************************************
* Function Name: r_Config_MSPI00_interrupt_receive
* Description  : This function is MSPI00 receive interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = EIINT245_vector
void r_Config_MSPI00_interrupt_receive(void)
{
	Bsp_Spi_RxIRQ(SPI_CH1);
}

/***********************************************************************************************************************
* Function Name: r_Config_MSPI00_interrupt_send
* Description  : This function is MSPI00 send interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = EIINT244_vector
void r_Config_MSPI00_interrupt_send(void)
{
	spi_cnt++;
	Bsp_Spi_TxIRQ(SPI_CH1);
}

#elif (SPI_USE_DMA == 1)

/***********************************************************************************************************************
* Function Name: r_Config_DMAC00_dmac00_interrupt
* Description  : This function handles the INTDMA0 interrupt.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = INTDMA0_vector
void r_Config_DMAC00_dmac00_interrupt(void)
{
//	__EI();
	Bsp_Spi_TxIRQ(SPI_CH1);
	Bsp_Spi_RxIRQ(SPI_CH1);
	
	if (Bsp_Spi_GetRxLen(SPI_CH1)) {
		BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		xSemaphoreGiveFromISR(g_Spi1_TxRx_Semaphore, &xHigherPriorityTaskWoken);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
}

///***********************************************************************************************************************
//* Function Name: r_Config_DMAC01_dmac01_interrupt
//* Description  : This function handles the INTDMA1 interrupt.
//* Arguments    : None
//* Return Value : None
//***********************************************************************************************************************/
//#pragma vector = INTDMA1_vector
//void r_Config_DMAC01_dmac01_interrupt(void)
//{
//}

#endif

/***********************************************************************************************************************
* Function Name: r_Config_UART0_interrupt_send
* Description  : This function is UART0 send interrupt service routine
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = EIINT417_vector
void r_Config_UART0_interrupt_send(void)
{
   Bsp_Uart_TxIRQ(UART_CH1);
}

/***********************************************************************************************************************
* Function Name: r_Config_UART0_interrupt_receive
* Description  : This function is UART0 receive interrupt service routine
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = EIINT418_vector
void r_Config_UART0_interrupt_receive(void)
{
    Bsp_Uart_RxIRQ(UART_CH1);
}

/***********************************************************************************************************************
* Function Name: r_Config_UART0_interrupt_error
* Description  : This function is UART0 error interrupt service routine
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
#pragma vector = EIINT419_vector
void r_Config_UART0_interrupt_error(void)
{

}

// /***********************************************************************************************************************
// * Function Name: RCANGRE_ReceiveFIFO_interrupt
// * Description  : This function handles the RCANGRE_ReceiveFIFO_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCANGRECC0_vector
// void RCANGRE_ReceiveFIFO_interrupt(void)
// {
// //    Bsp_Can_RxIRQ(CAN_CH2);
// }

// /***********************************************************************************************************************
// * Function Name: RCAN0_Receive_interrupt
// * Description  : This function handles the RCAN0_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN0REC_vector
// void RCAN0_Receive_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN0_Transmit_interrupt
// * Description  : This function handles the RCAN0_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN0TRX_vector
// void RCAN0_Transmit_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN1_Receive_interrupt
// * Description  : This function handles the RCAN1_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN1REC_vector
// void RCAN1_Receive_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN1_Transmit_interrupt
// * Description  : This function handles the RCAN1_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN1TRX_vector
// void RCAN1_Transmit_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN2_Receive_interrupt
// * Description  : This function handles the RCAN2_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN2REC_vector
// void RCAN2_Receive_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN2_Transmit_interrupt
// * Description  : This function handles the RCAN2_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN2TRX_vector
// void RCAN2_Transmit_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN3_Receive_interrupt
// * Description  : This function handles the RCAN3_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN3REC_vector
// void RCAN3_Receive_interrupt(void)
// {
	
// }

// /***********************************************************************************************************************
// * Function Name: RCAN3_Transmit_interrupt
// * Description  : This function handles the RCAN3_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN3TRX_vector
// void RCAN3_Transmit_interrupt(void)
// {
	
// }

// /***********************************************************************************************************************
// * Function Name: RCAN4_Receive_interrupt
// * Description  : This function handles the RCAN4_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN4REC_vector
// void RCAN4_Receive_interrupt(void)
// {
// 	Bsp_Can_RxIRQClear(CAN_CH2);
// 	Bsp_Can_RxIRQ(CAN_CH2);
	
// 	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
// 	xSemaphoreGiveFromISR(g_CanB_Rx_Semaphore, &xHigherPriorityTaskWoken);
// 	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
// }

// /***********************************************************************************************************************
// * Function Name: RCAN4_Transmit_interrupt
// * Description  : This function handles the RCAN4_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN4TRX_vector
// void RCAN4_Transmit_interrupt(void)
// {
// 	Bsp_Can_TxIRQClear(CAN_CH2);
// 	Bsp_Can_TxIRQ(CAN_CH2);
// }

// /***********************************************************************************************************************
// * Function Name: RCAN5_Receive_interrupt
// * Description  : This function handles the RCAN5_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN5REC_vector
// void RCAN5_Receive_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN5_Transmit_interrupt
// * Description  : This function handles the RCAN5_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN5TRX_vector
// void RCAN5_Transmit_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN6_Receive_interrupt
// * Description  : This function handles the RCAN6_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN6REC_vector
// void RCAN6_Receive_interrupt(void)
// {
// 	Bsp_Can_RxIRQClear(CAN_CH1);
// 	Bsp_Can_RxIRQ(CAN_CH1);
	
// 	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
// 	xSemaphoreGiveFromISR(g_CanA_Rx_Semaphore, &xHigherPriorityTaskWoken);
// 	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
// }

// /***********************************************************************************************************************
// * Function Name: RCAN6_Transmit_interrupt
// * Description  : This function handles the RCAN6_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN6TRX_vector
// void RCAN6_Transmit_interrupt(void)
// {
// 	Bsp_Can_TxIRQClear(CAN_CH1);
// 	Bsp_Can_TxIRQ(CAN_CH1);
// }

// /***********************************************************************************************************************
// * Function Name: RCAN7_Receive_interrupt
// * Description  : This function handles the RCAN7_Receive_interrupt , receive bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN7REC_vector
// void RCAN7_Receive_interrupt(void)
// {

// }

// /***********************************************************************************************************************
// * Function Name: RCAN7_Transmit_interrupt
// * Description  : This function handles the RCAN7_Transmit_interrupt , transmit bus data
// * Arguments    : None
// * Return Value : None
// ***********************************************************************************************************************/
// #pragma vector = INTRCAN7TRX_vector
// void RCAN7_Transmit_interrupt(void)
// {

// }

// 完成添加中断函数
#pragma default_function_attributes =

