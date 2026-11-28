#include "stm32f1xx_hal.h"

#include "msg.h"

#include <string.h>

typedef uint32_t time_int;

int MsgT_Init(MsgTransmitter* dst,UART_HandleTypeDef* huart)
{
    if(!dst || !huart) return 0;
    dst->cur = dst->str = NULL;
    dst->huart = huart;
    return 0;
}

int MsgR_Init(MsgReceiver* dst,UART_HandleTypeDef* huart)
{
    if(!dst || !huart) return 0;
    dst->cur = dst->str = NULL;
    dst->huart = huart;
    dst->is_cplt = 0;
    return 0;
}

int MsgT_Load(MsgTransmitter* dst,const char* content)//设置发送内容
{
    if(!dst || !content) return 0;
    dst->cur = dst->str = content;
    return 1;
}

int MsgR_Target(MsgReceiver* obj,char* target,uint32_t BufferSize)//设置发送目的内存地址
{
    if(!obj || !target) return 0;
    obj->str = obj->cur = target;
    obj->buffer_size = BufferSize;
    return 1;
}

HAL_StatusTypeDef Msg_UART_Transmit(MsgTransmitter* obj,uint32_t Timeout)//阻塞式发送字符串，约定以'\0'为结束符
{
    if(!obj || !(obj->str) || !(obj->huart)) return HAL_ERROR;
    uint32_t len = strlen(obj->str);
    obj->cur = obj->str;
    HAL_StatusTypeDef ans = HAL_UART_Transmit(obj->huart,(uint8_t*)obj->str,len,Timeout);
    if(ans == HAL_OK) obj->cur += len;//将cur指针移动到终止符位置
    return ans;
}

static int isReceiveEnd(const char* str,const char* cur)//判断是否为\r\n结束
{
    if(!str || !cur) return 1;
    if(cur - str < 2) return 0;
    if(*(cur - 1) == '\n' && *(cur - 2) == '\r') return 1;
    return 0;
}

HAL_StatusTypeDef Msg_UART_Receive(MsgReceiver* dst,uint32_t Timeout)//阻塞式接收字符串，约定以"\r\n"为结束符
{
    if(!dst || dst->buffer_size == 0 || !dst->str || !dst->huart) return HAL_ERROR;
    HAL_StatusTypeDef ans = HAL_OK;
    char tmp;//暂存一个字节的数据
    dst->cur = dst->str;//把写入头重置
    dst->is_cplt = 0;

    time_int t_loop_start = HAL_GetTick();
    do{
        if(dst->cur - dst->str >= dst->buffer_size)
        {
            *(dst->cur - 1) = '\0';
            dst->is_cplt = 1;
            return HAL_OK;//缓冲区溢出，直接返回
        }

        //防止超时
        time_int t_elapsed = HAL_GetTick() - t_loop_start;
        if(t_elapsed >= Timeout) return HAL_TIMEOUT;

        //
        ans = HAL_UART_Receive(dst->huart,(uint8_t*)&tmp,sizeof(tmp),Timeout - t_elapsed);
        if(ans != HAL_OK) return ans;
        *(dst->cur++) = tmp;//写入字符串
    }while(!isReceiveEnd(dst->str,dst->cur));

    //处理'\r'
    *(dst->cur - 2) = '\0';
    dst->is_cplt = 1;
    return ans;
}

HAL_StatusTypeDef Msg_UART_Receive_IT(MsgReceiver* dst)
{
    if(!dst || dst->buffer_size == 0 || !dst->str || !dst->huart) return HAL_ERROR;
    dst->cur = dst->str;
    dst->is_cplt = 0;
    return HAL_UART_Receive_IT(dst->huart,(uint8_t*)dst->cur,sizeof(*(dst->cur)));
}


int Msg_UART_RxCpltCallback_Embedded(MsgReceiver* dst,UART_HandleTypeDef* huart)//嵌入于HAL_UART_RxCpltCallback的函数
{
    if(!dst || !huart || dst->huart != huart||
    !dst->cur || !dst->str || dst->buffer_size == 0) return 0;
    dst->cur++;
    if(dst->cur - dst->str >= dst->buffer_size)
    {
        *(dst->cur - 1) = '\0';
        dst->is_cplt = 1;
        return 1;
    }

    if(isReceiveEnd(dst->str,dst->cur))
    {
        *(dst->cur - 2) = '\0';
        dst->is_cplt = 1;
        return 1;
    }

    //若接收不到结束符 or 还未溢出，则继续接收
    HAL_UART_Receive_IT(dst->huart,(uint8_t*)dst->cur,sizeof(*(dst->cur)));
    return 1;
}

int MsgR_IsCplt(const MsgReceiver* obj)
{
    if(!obj) return 0;
    return obj->is_cplt;
}
