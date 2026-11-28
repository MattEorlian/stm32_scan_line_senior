#pragma once

#include "stm32f1xx_hal.h"

/*采用UART收发模式，进行字符串的发送*/

typedef struct MsgTransmitter{
    UART_HandleTypeDef* huart;//对应的uart串口
    const char* str;//字符串
    const char* cur;//待发送的当前字符
}MsgTransmitter;

typedef struct MsgReceiver{
    UART_HandleTypeDef* huart;//对应的uart串口
    char* str;//字符串
    char* cur;//待发送的当前字符
    uint32_t buffer_size;//缓冲区大小
    uint8_t is_cplt;
}MsgReceiver;

int MsgT_Init(MsgTransmitter* dst,UART_HandleTypeDef* huart);//初始化接收结构体
int MsgR_Init(MsgReceiver* dst,UART_HandleTypeDef* huart);//初始化发送结构体
int MsgT_Load(MsgTransmitter* dst,const char* content);//设置发送内容
int MsgR_Target(MsgReceiver* obj,char* target,uint32_t BufferSize);//设置发送目的内存地址
HAL_StatusTypeDef Msg_UART_Transmit(MsgTransmitter* obj,uint32_t Timeout);//阻塞式发送字符串，约定以'\0'为结束符
HAL_StatusTypeDef Msg_UART_Receive(MsgReceiver* dst,uint32_t Timeout);//阻塞式接收字符串，约定以"\r\n"为结束符
HAL_StatusTypeDef Msg_UART_Receive_IT(MsgReceiver* dst);
int Msg_UART_RxCpltCallback_Embedded(MsgReceiver* dst,UART_HandleTypeDef* huart);//嵌入于HAL_UART_RxCpltCallback的函数
int MsgR_IsCplt(const MsgReceiver* dst);//查询是否接收完成
