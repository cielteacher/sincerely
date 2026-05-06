// FDCAN

// 2.28 更新记录
// 由于 H7 主频为 480MHz，之的中断通知方式在高频下容易出现问题，
// 因此改为轮询 + FIFO 的方式处理数据，提高稳定性。

// 当前采用 FIFO 接收数据
// 轮询方式虽然实时性稍差，但目前没有发现明显问题（周期约 1ms）

// 3.4 更新
// 修改 CAN 接收处理逻辑，将原本的中断通知方式改为
// FreeRTOS 任务通知 + 队列的方式，提高系统稳定性

// 之前版本存在偶发异常，已修复

// 3.5 更新
// 优化整体通信架构，提高鲁棒性


// char buf[64];
// sprintf(buf, "Check: RX 0x%lX  want 0x%lX\r\n",
//         id,
//         inst->rx_id);
// CDC_Transmit_HS((uint8_t *)buf, strlen(buf));

#ifndef __TASK_INIT_H
#define __TASK_INIT_H

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

void Task_init(void *argument);


/**
 * @brief 存活检测任务
 */
void Task_Alive(void *pvParameters);

/**
 * @brief 惯导（INS）任务
 */
void Task_Ins(void *pvParameters);

/**
 * @brief CAN 通信任务
 */
void Task_Can(void *pvParameters);

/**
 * @brief USART 通信任务
 */
void Task_Usart(void *pvParameters);


/**
 * @brief 底盘控制任务
 */
void Task_Chassis(void *pvParameters);
extern TaskHandle_t Task_Chassis_Handle;
extern TaskHandle_t Task_Alive_Handle;
extern TaskHandle_t Task_Gimbal_Handle;
extern TaskHandle_t Task_Ins_Handle;
extern TaskHandle_t Task_Can_Handle;
extern TaskHandle_t Task_Minipc_Handle;
extern TaskHandle_t Task_Usart_Handle;
extern TaskHandle_t Task_Usb_Handle;

#ifdef __cplusplus
}
#endif

#endif