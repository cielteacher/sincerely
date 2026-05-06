//
// Created by bismarckkk on 2024/2/17.
// Adapted for this project - uses project CRC functions and UART DMA
//

#ifndef UI_INTERFACE_H
#define UI_INTERFACE_H

#include <stdint.h>
#include <string.h>
#include "ui_types.h"
#include "CRC.h"
#include "usart.h"

extern int ui_self_id;

// 通过UART DMA发送UI数据
void ui_send_message(const uint8_t *message, int length);

void ui_proc_1_frame(ui_1_frame_t *msg);
void ui_proc_2_frame(ui_2_frame_t *msg);
void ui_proc_5_frame(ui_5_frame_t *msg);
void ui_proc_7_frame(ui_7_frame_t *msg);
void ui_proc_string_frame(ui_string_frame_t *msg);

#endif //UI_INTERFACE_H
