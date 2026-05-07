#include "TASK_INIT.h"
extern "C" {
#include "bsp_fdcan.h"
#include "bsp_usart.h"
#include "bmi088driver.h"
#include "referee_system.h"
#include "can_comm.h"  // 添加 Can_Comm_Init 声明
}
#include "Chassis.hpp"
TaskHandle_t Task_Alive_Handle;
TaskHandle_t Task_UI_Handle;
TaskHandle_t Task_Ins_Handle;
TaskHandle_t Task_Can_Handle;
TaskHandle_t Task_Usart_Handle;
TaskHandle_t Task_Chassis_Handle;
extern Chassis chassis; // 声明底盘实例
extern "C" void Task_init(void *argument)
{
  (void)argument;
  taskENTER_CRITICAL(); // 进入临界区  xTaskCreate((TaskFunction_t)Task_Ins, "Task_Ins", 512, NULL, 9, &Task_Ins_Handle);
  xTaskCreate((TaskFunction_t)Task_Can, "Task_Can", 128, NULL, 8, &Task_Can_Handle);
  xTaskCreate((TaskFunction_t)Task_UI, "Task_UI", 512, NULL, 8, &Task_UI_Handle);
  xTaskCreate((TaskFunction_t)Task_Usart, "Task_Usart", 512, NULL, 8, &Task_Usart_Handle);
  xTaskCreate((TaskFunction_t)Task_Alive, "Task_Alive", 128, NULL, 8, &Task_Alive_Handle);  
  xTaskCreate((TaskFunction_t)Task_Ins, "Task_Ins", 512, NULL, 9, &Task_Ins_Handle);
  xTaskCreate((TaskFunction_t)Task_Chassis, "Task_Chassis", 512, NULL, 8, &Task_Chassis_Handle);
  taskEXIT_CRITICAL(); // 退出临界区
  /*  初始化  */
	// DR16_Init(); // 遥控器初始化（底盘开发阶段屏蔽）

  chassis.Init(); // 初始化底盘（初始化电机）
	Can_Init();    // can初始化
  Referee_Init(); // 裁判系统初始化
	BMI088_Init(); // 陀螺仪初始化
  Can_Comm_Init(); // 板间通信初始化
  vTaskDelete(NULL);   // 删除开始空闲任务
}
