/**
 * @file oled.h
 * @author eorlian (2956460060@qq.com)
 * @brief A oled lib used to interface with OLED Controller Chip SSD1306. This lib relies on a soft i2c lib.
 * @version 0.1
 * @date 2026-10-22
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include "stm32f1xx_hal.h"
#include "i2c_soft.h"

typedef struct OLEDSetting
{
   uint8_t addr;//设备地址
    I2CSoftSetting* i2c;//连接的软件i2c

    //页数、列数
    int n_page;//页数
    int n_col;//列数 
}OLEDSetting;

typedef struct OLED_FontSetting
{
    const uint8_t* table;/*字模表,每个字符的字模在table中占据page_per_char * col_per_char个元素，按照某页的所有列紧邻的方式存储;
    字符之间，必须按照ascii表的顺序依次存储,根据第一个字符计算偏移*/
    uint8_t col_per_char;//每字符占据列数
    uint8_t page_per_char;//每字符占据页数
    int n_char;//字符表存储的字符数
    char first_char;//存储table的第一个字模是哪一个ascii字符的模，此后以此计算偏移
}OLED_FontSetting;

int OLED_Init(OLEDSetting* dst,uint8_t Addr,I2CSoftSetting* I2c,int N_page,int N_col,uint32_t timeout);
int OLED_Clear(OLEDSetting* obj);
int OLED_ShowASCIIString(OLEDSetting* obj,const char* str,int start_page,int start_col,OLED_FontSetting* font);
int OLED_ShowASCIIString_AutoClear(OLEDSetting* obj,const char* str,int start_page,int start_col,OLED_FontSetting* font);
int OLED_ShowASCIIChar(OLEDSetting* obj,char ch,int start_page,int start_col,OLED_FontSetting* font);
int OLED_ShowASCIIString_AutoLine(OLEDSetting* obj,const char* str,int start_page,int start_col,OLED_FontSetting* font);//自动换行

//font settings
int OLED_Font_Init(OLED_FontSetting* dst,const uint8_t* Table,int N_char,int Page_per_char,int Col_per_char,char First);