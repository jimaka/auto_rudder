/***********************************************************************************************
    \file		os_func.c
    \brief
    \version
***********************************************************************************************/
#include "os_func.h"
#include "autopilot_task.h"

#include "Bsp.h"
//#include "Spi_Protocol.h"
//#include "PowerMgt.h"

/*!
    \brief      Bsp_Init2
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Bsp_Init(void)
{
	 Bsp_Gpio_Init();
	// Bsp_Gpio_Exti_Sw(EXIT_CAN_B_INT, false);
	// Bsp_Gpio_Exti_Sw(EXIT_CAN_INT, false);
	// Bsp_Gpio_Exti_Sw(EXIT_EXT_RTC_INT, false);
	// Bsp_Gpio_Exti_Sw(EXIT_SPI_M_CS_INT, true);
	// Bsp_Gpio_Exti_Sw(EXIT_SPI_S_REQ_INT, true);
	
	Bsp_Spi_Init();
	// Bsp_Adc_Init();
//	Bsp_Uart_Init();
//	Bsp_Can_Init();
	// Bsp_Rom_Init();
	// Bsp_Pwm_Init();
}

/***********************************这部分任务只是初版测试**************************************/
unsigned int testcount1 = 0;
unsigned int testcount2 = 0;

uint8_t TestS_TX[8] = {0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
//uint8_t TestS_RX[500] = {0x01, 0x02};
//uint8_t TestM_TX[500] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01, 0x02, 0x03};
//uint8_t TestM_RX[500] = {0x01, 0x02};

StaticTask_t TaskBuffer1;
StackType_t Stack1[1000];
static void  vLED_1_Task(void *pvParameters)
{
//	TestM_TX[498] = 0x11;
//	TestM_TX[499] = 0x22;
//	
//	TestS_TX[498] = 0x33;
//	TestS_TX[499] = 0x44;
	for (;;) {
		Bsp_Spi_Tx(SPI_CH1, TestS_TX, 4);
		vTaskDelay(2000 / portTICK_RATE_MS);
		// Wait for the next cycle.
		testcount1++;
//		Bsp_Spi_Tx(SPI_CH1, TestS_TX, sizeof(TestS_TX));
//		Bsp_Spi_Tx(SPI_CH2, TestM_TX, sizeof(TestM_TX));
	}
	vTaskDelete(NULL);
}

StaticTask_t TaskBuffer2;
StackType_t Stack2[500];
static void  vLED_2_Task(void *pvParameters)
{
	for (;;) {
		vTaskDelay(1000 / portTICK_RATE_MS);
		/* Wait until it is time to check all the other tasks again. */
		testcount2++;
	}
	vTaskDelete(NULL);
}

StaticTask_t TaskBuffer3;
StackType_t Stack3[500];
static void vCanARxIrq_Task(void *pvParameters)
{
//	stBspCanDataType can_rx;
	
	for (;;) {
//		xSemaphoreTake(g_CanA_Rx_Semaphore, portMAX_DELAY);
//		while (Bsp_Can_Rx(CAN_SCC_A, &can_rx)) {
//			if (can_rx.can_id == 0x500) {
//				Power_Off(true);
//			} else if (can_rx.can_id == 0x501) {
//				SOC_EnterBoot();
//			} else if (can_rx.can_id == 0x502) {
//				SOC_EnterRun();
//			} else if ((can_rx.can_id == REQUEST_MSG_ID) || (can_rx.can_id == FUNCTION_MSG_ID)) { //Can 诊断
//				CanbusDiagMcu(can_rx.can_id, can_rx.DataLength, can_rx.can_data);
//			} else {
//				SpiProtocol_Can2Spi(CAN_SCC_A, &can_rx);
//			}
//		}
	}
	vTaskDelete(NULL);
}

StaticTask_t TaskBuffer4;
StackType_t Stack4[500];
static void vCanBRxIrq_Task(void *pvParameters)
{
//	stBspCanDataType can_rx;
	
	for (;;) {
//		xSemaphoreTake(g_CanB_Rx_Semaphore, portMAX_DELAY);
//		while (Bsp_Can_Rx(CAN_SCC_B, &can_rx)) {
//			if (can_rx.can_id == 0x500) {
//				Power_Off(true);
//			} else if (can_rx.can_id == 0x501) {
//				SOC_EnterBoot();
//			} else if (can_rx.can_id == 0x502) {
//				SOC_EnterRun();
//			} else {
//				SpiProtocol_Can2Spi(CAN_SCC_B, &can_rx);
//			}
//		}
	}
	vTaskDelete(NULL);
}

uint8_t gSpi1_CurRx[508];

StaticTask_t TaskBuffer5;
StackType_t Stack5[500];
static void vSpi1TxRxIrq_Task(void *pvParameters)
{
	uint16_t rx_len;
	
	for (;;) {
//		xSemaphoreTake(g_Spi1_TxRx_Semaphore, portMAX_DELAY);
//		rx_len = Bsp_Spi_GetRxLen(SPI_CH1);
//		if (rx_len > sizeof(gSpi1_CurRx)) {
//			rx_len = sizeof(gSpi1_CurRx);
//		}
//		
//		if (Bsp_Spi_Rx(SPI_CH1, gSpi1_CurRx, rx_len)) {
//			// 解析SPI应用协议
////			Bsp_Spi_Tx(SPI_CH1, gSpi1_CurRx, rx_len);
//			SpiProtocol_RxAnalysis(SPI_CH1, gSpi1_CurRx, rx_len);
//		}
		
	}
	vTaskDelete(NULL);
}

StaticTask_t TaskBuffer6;
StackType_t Stack6[500];
static void vSpi1TxTimeOut_Task(void *pvParameters)
{
	uint8_t tx_retry = 3;
	
	for (;;) {
//		xSemaphoreTake(g_SpiTxTimeOutSemaphore[SPI_CH1], portMAX_DELAY);
//		
//		xSemaphoreTake(g_SpiProtocol_Semaphore[SPI_CH1], 100); // 发送完成，等待应答的时间
//		if (gSpiTxBusyFlag) {
//			// 这里说明超时了
//			if (tx_retry) {
//				tx_retry--;
//				SpiProtocol_TxApi(SPI_CH1);
//			} else {
//				// 这里说明重发之后依然失败
//				gSpiTxBusyFlag = false;
//				xSemaphoreGive(g_SpiProtocol_Semaphore[SPI_CH1]);
//				tx_retry = 3;
//			}
//		}
	}
	vTaskDelete(NULL);
}

StaticTask_t TaskBuffer7;
StackType_t Stack7[500];
static void vSpi2TxRxIrq_Task(void *pvParameters)
{
	uint8_t rx_byte;
	for (;;) {
//		xSemaphoreTake(g_Spi2_TxRx_Semaphore, portMAX_DELAY);
//		while (Bsp_Spi_Rx(SPI_CH2, &rx_byte, sizeof(rx_byte))) {
//			if (SpiProtocol_RxAnalysis(SPI_CH2, rx_byte)) {
//				// 到这里说明成功解析到一包数据
//				SpiProtocol_RxCmdDeal(SPI_CH2);
//			}
//		}
	}
	vTaskDelete(NULL);
}

StaticTask_t TaskBuffer8;
StackType_t Stack8[500];
static void vSpi2TxTimeOut_Task(void *pvParameters)
{
	uint8_t tx_retry = 3;
	
	for (;;) {
//		xSemaphoreTake(g_SpiTxTimeOutSemaphore[SPI_CH2], portMAX_DELAY);
//		
//		xSemaphoreTake(g_SpiProtocol_Semaphore[SPI_CH2], 100); // 发送完成，等待应答的时间
//		if (gSpiTxBusyFlag) {
//			// 这里说明超时了
//			if (tx_retry) {
//				tx_retry--;
//				SpiProtocol_TxApi(SPI_CH2);
//			} else {
//				// 这里说明重发之后依然失败
//				gSpiTxBusyFlag = false;
//				xSemaphoreGive(g_SpiProtocol_Semaphore[SPI_CH2]);
//				tx_retry = 3;
//			}
//		}
	}
	vTaskDelete(NULL);
}
/***********************************************************************************************/
// 信号量定义
//SemaphoreHandle_t g_CanA_Rx_Semaphore;
//SemaphoreHandle_t g_CanB_Rx_Semaphore;
//SemaphoreHandle_t g_Spi1_TxRx_Semaphore;
//SemaphoreHandle_t g_Spi2_TxRx_Semaphore;
//SemaphoreHandle_t g_SpiTxTimeOutSemaphore[SPI_CH_MAX];
//SemaphoreHandle_t g_SpiProtocol_Semaphore[SPI_CH_MAX];

/*!
    \brief      Os_Semaphore_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Os_Semaphore_Init(void)
{
//	uint8_t i;
//	/* Standard demo tasks. */
//	static StaticSemaphore_t g_CanA_Rx_SemaphoreBuffer;
//	g_CanA_Rx_Semaphore = xSemaphoreCreateBinaryStatic(&g_CanA_Rx_SemaphoreBuffer);
//	static StaticSemaphore_t g_CanB_Rx_SemaphoreBuffer;
//	g_CanB_Rx_Semaphore = xSemaphoreCreateBinaryStatic(&g_CanB_Rx_SemaphoreBuffer);
//	static StaticSemaphore_t g_Spi1_TxRx_SemaphoreBuffer;
//	g_Spi1_TxRx_Semaphore = xSemaphoreCreateBinaryStatic(&g_Spi1_TxRx_SemaphoreBuffer);
//	static StaticSemaphore_t g_Spi2_TxRx_SemaphoreBuffer;
//	g_Spi2_TxRx_Semaphore = xSemaphoreCreateBinaryStatic(&g_Spi2_TxRx_SemaphoreBuffer);
//	
//	static StaticSemaphore_t g_SpiTxTimeOutSemaphoreBuffer[SPI_CH_MAX];
//	static StaticSemaphore_t g_SpiProtocol_SemaphoreBuffer[SPI_CH_MAX];
//	for (i = 0; i < SPI_CH_MAX; i++) {
//		g_SpiTxTimeOutSemaphore[i] = xSemaphoreCreateBinaryStatic(&g_SpiTxTimeOutSemaphoreBuffer[i]);
//		g_SpiProtocol_Semaphore[i] = xSemaphoreCreateBinaryStatic(&g_SpiProtocol_SemaphoreBuffer[i]);
//	}
}

/*!
    \brief      Os_Task_Init
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Os_Task_Init(void)
{
	/* Standard demo tasks. */
	
	/* Create the RegTest tasks as described at the top of this file. */
	xTaskCreateStatic(vLED_1_Task, "Reg1", sizeof(Stack1) / sizeof(StackType_t), NULL, 1, Stack1, &TaskBuffer1);
	xTaskCreateStatic(vLED_2_Task, "Reg2", sizeof(Stack2) / sizeof(StackType_t), NULL, 2, Stack2, &TaskBuffer2);
	
	/* 自动舵控制任务（优先级 3，20ms 周期，故障闭锁）；失败时保持禁止输出 */
	(void)autopilot_task_init();
//	xTaskCreateStatic(vCanARxIrq_Task,		"Reg3", sizeof(Stack3) / sizeof(StackType_t), NULL, 1, Stack3, &TaskBuffer3);
//	xTaskCreateStatic(vCanBRxIrq_Task,		"Reg4", sizeof(Stack4) / sizeof(StackType_t), NULL, tskIDLE_PRIORITY, Stack4, &TaskBuffer4);
//	xTaskCreateStatic(vSpi1TxRxIrq_Task,	"Reg5", sizeof(Stack5) / sizeof(StackType_t), NULL, 1, Stack5, &TaskBuffer5);
//	xTaskCreateStatic(vSpi1TxTimeOut_Task,	"Reg6", sizeof(Stack6) / sizeof(StackType_t), NULL, tskIDLE_PRIORITY, Stack6, &TaskBuffer6);
//	xTaskCreateStatic(vSpi2TxRxIrq_Task,	"Reg7", sizeof(Stack7) / sizeof(StackType_t), NULL, tskIDLE_PRIORITY, Stack7, &TaskBuffer7);
//	xTaskCreateStatic(vSpi2TxTimeOut_Task,	"Reg8", sizeof(Stack8) / sizeof(StackType_t), NULL, tskIDLE_PRIORITY, Stack8, &TaskBuffer8);
}

/***********************************定义OS提供的相关回调等接口实现**************************************/
 #if ( configUSE_IDLE_HOOK == 1 )
 void vApplicationIdleHook(void)
 {
	static bool initialized = false;
	if (!initialized) {
		Bsp_Init();
		Os_Semaphore_Init();
		Os_Task_Init();
		initialized = true;
	}
 //	PowerMgt_Loop();
 //	Bsp_Wdg_FeedWdg();
 }
 #endif /* configUSE_IDLE_HOOK */

 #if ( configSUPPORT_STATIC_ALLOCATION == 1 )
 StaticTask_t IdleTaskBuffer;
 StackType_t IdleStack[1000];

 void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
 {
 	*ppxIdleTaskTCBBuffer = &IdleTaskBuffer;
 	*ppxIdleTaskStackBuffer = IdleStack;
 	*pulIdleTaskStackSize = sizeof(IdleStack) / sizeof(StackType_t);
 }

 #if ( configUSE_TIMERS == 1 )
 StaticTask_t TimerTaskBuffer;
 StackType_t TimerStack[configMINIMAL_STACK_SIZE];
 void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
 {
 	*ppxTimerTaskTCBBuffer = &TimerTaskBuffer;
 	*ppxTimerTaskStackBuffer = TimerStack;
 	*pulTimerTaskStackSize = sizeof(TimerStack) / sizeof(StackType_t);
 }
 #endif /* configUSE_TIMERS */

 #endif /* SUPPORT_STATIC_ALLOCATION */

#if ( configUSE_TICK_HOOK > 0 )
void vApplicationTickHook(void)
{
	Delay_TickAdd();
}
#endif /* configUSE_TICK_HOOK */

#if ( configCHECK_FOR_STACK_OVERFLOW > 0 )
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
	(void) xTask;
	(void) pcTaskName;
	
	/* This will be called if a task overflows its stack.  pxCurrentTCB
	can be inspected to see which is the offending task. */
	for (;;);
}
#endif

