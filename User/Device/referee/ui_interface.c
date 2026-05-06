//
// Created by bismarckkk on 2024/2/17.
// Adapted for this project - uses project CRC functions and UART DMA
//

#include "ui_interface.h"

uint8_t seq = 0;
int ui_self_id = 1;

void ui_send_message(const uint8_t *message, int length) {
    HAL_UART_Transmit_DMA(&huart10, (uint8_t *)message, length);
}

#define DEFINE_FRAME_PROC(num, id)                          \
void ui_proc_ ## num##_frame(ui_ ## num##_frame_t *msg) {   \
    msg->header.SOF = 0xA5;                                 \
    msg->header.length = 6 + 15 * num;                      \
    msg->header.seq = seq++;                                \
    msg->header.crc8 = Get_CRC8_Check_Sum((uint8_t*)msg, 4, 0xff); \
    msg->header.cmd_id = 0x0301;                            \
    msg->header.sub_id = id;                                \
    msg->header.send_id = ui_self_id;                       \
    msg->header.recv_id = ui_self_id + 256;                 \
    msg->crc16 = Get_CRC16_Check_Sum((uint8_t*)msg, 13 + 15 * num, 0xffff); \
}

DEFINE_FRAME_PROC(1, 0x0101)
DEFINE_FRAME_PROC(2, 0x0102)
DEFINE_FRAME_PROC(5, 0x0103)
DEFINE_FRAME_PROC(7, 0x0104)

void ui_proc_string_frame(ui_string_frame_t *msg) {
    msg->header.SOF = 0xA5;
    msg->header.length = 51;
    msg->header.seq = seq++;
    msg->header.crc8 = Get_CRC8_Check_Sum((uint8_t *) msg, 4, 0xff);
    msg->header.cmd_id = 0x0301;
    msg->header.sub_id = 0x0110;
    msg->header.send_id = ui_self_id;
    msg->header.recv_id = ui_self_id + 256;
    msg->option.str_length = strlen(msg->option.string);
    msg->crc16 = Get_CRC16_Check_Sum((uint8_t *) msg, 58, 0xffff);
}
