#include "stm32f1xx_hal.h"
#include "i2c_soft.h"
#include "oled.h"

#define CMD_START_BYTE 0x00
#define DATA_START_BYTE 0x40

static inline int FontVerify(OLED_FontSetting* obj);
static inline const uint8_t* GetCharOffsett(OLED_FontSetting* obj,char ch);

/**
 * @brief verify parameters
 * 
 * @param obj 
 * @return int 
 */
static inline int OLED_Verify(OLEDSetting* obj)
{
    if(!obj || !obj->i2c || obj->n_page <= 0 || obj->n_col <= 0) return 0;
    else return 1;
}

/**
 * @brief Try sending addr multiple times. 
 * Because OLED Module might not respond(resend nack) with only one addr sent.
 * 
 * @param dst 
 * @param timeout ms
 * @return int 
 * @retval 1->respond detected within timeout;0-> time expired.
 */
static int OLED_WaitForRespond(OLEDSetting* dst,uint32_t timeout)
{
    uint32_t start_tick = HAL_GetTick();
    int is_respond = 0;
    while(HAL_GetTick() - start_tick < timeout)
    {
        I2CSoft_Start(dst->i2c);
        is_respond = I2CSoft_TransmitByte(dst->i2c,dst->addr);
        if(is_respond)
        {
            I2CSoft_End(dst->i2c);
            return 1;
        }
        I2CSoft_End(dst->i2c);
    }
    return 0;
}

/**
 * @brief Set the cursor to certain page.No I2C start.Send the command begin sign yourself.
 * @warning no param check. be carefull.
 * @param dst 
 * @param page 
 */
static inline int OLED_ToPage(OLEDSetting* obj,int page)
{
    return I2CSoft_TransmitByte(obj->i2c,0xB0 | page);
}

/**
 * @brief Set the cursor to certain col.No I2C start.Send the command begin sign yourself.
 * 
 * @param obj 
 * @param col 
 * @return int 
 */
static inline int OLED_ToCol(OLEDSetting* obj,int col)
{
    if(!I2CSoft_TransmitByte(obj->i2c,0x10 | (col >> 4))) return 0;
    if(!I2CSoft_TransmitByte(obj->i2c,0x00 | (col & 0x0f))) return 0;
    return 1;
}

/**
 * @brief send a command start byte. No i2c start or end included. No param checking
 * 
 * @param obj 
 * @return int 
 */
static inline int OLED_StartCmd(OLEDSetting* obj)
{
    return I2CSoft_TransmitByte(obj->i2c,CMD_START_BYTE);
}

/**
 * @brief send a datastart byte. No i2c start or end included. No param checking
 * 
 * @param obj 
 * @return int 
 */
static inline int OLED_StartData(OLEDSetting* obj)
{
    return I2CSoft_TransmitByte(obj->i2c,DATA_START_BYTE);
}

/**
 * @brief integrate i2c start and transmit addr byte.
 * 
 * @param obj 
 * @return int 
 */
static inline int OLED_Start(OLEDSetting* obj)
{
    if(!I2CSoft_Start(obj->i2c)) return 0;
    if(!I2CSoft_TransmitByte(obj->i2c,obj->addr)) return 0;
    return 1;
}

/**
 * @brief init. Try multiple times to get response from oled module until time exceeds "timeout".
 * 
 * @param dst 
 * @param Addr device address 
 * @param I2c i2c module(soft)
 * @param 
 * @return int 
 * @retval 1->done;0->failed.
 */
int OLED_Init(OLEDSetting* dst,uint8_t Addr,I2CSoftSetting* I2c,int N_page,int N_col,uint32_t timeout)
{
    //字段设置
    if(!dst || !I2c || N_page <= 0 || N_col <= 0) return 0;
    dst->addr = Addr;
    dst->i2c = I2c;
    dst->n_page = N_page;
    dst->n_col = N_col;

    uint8_t mux_ratio = (uint8_t)(N_page * 8 - 1);
    uint8_t com_pins  = (N_page == 4) ? 0x02 : 0x12;

    uint8_t init_cmds[] = {
        0xAE,
        0xD5, 0x80,
        0xA8, mux_ratio,
        0xD3, 0x00,
        0x40,
        0x8D, 0x14,
        0x20, 0x00,
        0xA1,
        0xC8,
        0xDA, com_pins,
        0x81, 0xCF,
        0xD9, 0xF1,
        0xDB, 0x40,
        0xA4,
        0xA6,
        0xAF
    };

    if(!OLED_WaitForRespond(dst,timeout))//试图唤醒oled模块
    {
        return 0;
    }

    //开始I2C事务并发送地址

    I2CSoft_Start(dst->i2c);

    if(!I2CSoft_TransmitByte(dst->i2c,dst->addr))
    {
        I2CSoft_End(dst->i2c);
        return 0;
    };//发送地址
    
    if(!I2CSoft_TransmitByte(dst->i2c,CMD_START_BYTE))
    {
        I2CSoft_End(dst->i2c);
        return 0;
    };//发送控制字

    for(uint32_t i = 0;i < sizeof(init_cmds);i++)
    {
        if(!I2CSoft_TransmitByte(dst->i2c,init_cmds[i]))
        {
            I2CSoft_End(dst->i2c);
            return 0;
        }
    }
    I2CSoft_End(dst->i2c);
    return 1;
}

/**
 * @brief clear oled screen. 
 * 
 * @param obj 
 * @return int 
 */
int OLED_Clear(OLEDSetting* obj)
{
    if(!OLED_Verify(obj)) return 0;
    
    for(int i = 0;i < obj->n_page;i++)
    {
        //设置行列地址
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartCmd(obj)) goto END_AND_QUIT;
        if(!OLED_ToPage(obj,i)) goto END_AND_QUIT;
        if(!OLED_ToCol(obj,0)) goto END_AND_QUIT;
        I2CSoft_End(obj->i2c);

        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartData(obj)) goto END_AND_QUIT;
        for(int j = 0;j < obj->n_col;j++)
        {
            if(!I2CSoft_TransmitByte(obj->i2c,0x00)) goto END_AND_QUIT;
        }
        I2CSoft_End(obj->i2c);
    }
    
    return 1;

//错误处理代码
END_AND_QUIT:
    I2CSoft_End(obj->i2c);
    return 0;
}

/**
 * @brief show char array
 * 
 * @param obj 
 * @param arr 
 * @param size 
 * @return int 
 */
static int OLED_ShowASCIICharArray_AutoClear(OLEDSetting* obj,const char* arr,int size,int start_page,int start_col,OLED_FontSetting* font)
{
    if(size < 0) return 0;
    for(int i = 0;i < font->page_per_char && start_page + i < obj->n_page;i++)//为尽量避免切换手动光标位置，逐page输出，page结束才切下一page
    {
        //移动光标
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartCmd(obj)) goto END_AND_QUIT;
        if(!OLED_ToPage(obj,start_page + i)) goto END_AND_QUIT;
        if(!OLED_ToCol(obj,start_col)) goto END_AND_QUIT;;
        I2CSoft_End(obj->i2c);

        //发送数据
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartData(obj)) goto END_AND_QUIT;

        int j;
        for(j = 0;j < size;j++)
        {
            const uint8_t* ch_data = GetCharOffsett(font,arr[j]);
            const uint8_t* tmp = ch_data ? ch_data + i * font->col_per_char : NULL;
            // if(!ch_data) continue;
            for(int c = 0;c < font->col_per_char;c++)
            {
                if(!I2CSoft_TransmitByte(obj->i2c,
                ch_data ? tmp[c] : 0x00))
                    goto END_AND_QUIT;//光标自动下一列
            }
        }
        int cur_col = start_col + j * font->col_per_char;
        for(int c = cur_col;c < obj->n_col;c++)
        {
            if(!I2CSoft_TransmitByte(obj->i2c,0x00)) goto END_AND_QUIT;
        }

        I2CSoft_End(obj->i2c);        
    }
    return 1;

END_AND_QUIT:
    I2CSoft_End(obj->i2c);
    return 0;
}

/**
 * @brief show ascii string. Showing none-ascii string is not recommended.
 * 
 * @param obj 
 * @param str content
 * @param start_page 
 * @param start_col 
 * @param font font struct.
 * @return int 
 */
int OLED_ShowASCIIString(OLEDSetting* obj,const char* str,int start_page,int start_col,OLED_FontSetting* font)
{
    if(!OLED_Verify(obj) || !str || !FontVerify(font) || start_page < 0 || start_col < 0) return 0;
    if(str[0] == '\0') return 1;
    for(int i = 0;i < font->page_per_char && start_page + i < obj->n_page;i++)//为尽量避免切换手动光标位置，逐page输出，page结束才切下一page
    {
        //移动光标
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartCmd(obj)) goto END_AND_QUIT;
        if(!OLED_ToPage(obj,start_page + i)) goto END_AND_QUIT;
        if(!OLED_ToCol(obj,start_col)) goto END_AND_QUIT;;
        I2CSoft_End(obj->i2c);

        //发送数据
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartData(obj)) goto END_AND_QUIT;

        for(int j = 0;str[j];j++)
        {
            const uint8_t* ch_data = GetCharOffsett(font,str[j]);
            const uint8_t* tmp = ch_data ? ch_data + i * font->col_per_char : NULL;
            for(int c = 0;c < font->col_per_char;c++)
            {
                if(!I2CSoft_TransmitByte(obj->i2c,
                ch_data ? tmp[c] : 0x00))
                    goto END_AND_QUIT;//光标自动下一列
            }
        }

        I2CSoft_End(obj->i2c);        
    }
    return 1;

END_AND_QUIT:
    I2CSoft_End(obj->i2c);
    return 0;
}

/**
 * @brief show ascii char. Showing none-ascii char is not recommended.
 * 
 * @param obj 
 * @param ch 
 * @param start_page 
 * @param start_col 
 * @param font 
 * @return int 
 */
int OLED_ShowASCIIChar(OLEDSetting* obj,char ch,int start_page,int start_col,OLED_FontSetting* font)
{
    uint8_t tmp[] = {ch,'\0'};
    return OLED_ShowASCIIString(obj,(char*)tmp,start_page,start_col,font);
}


/**
 * @brief Another String Display function featuring clearing afterwards cols.
 * 
 * @param obj 
 * @param str 
 * @param start_page 
 * @param start_col 
 * @param font 
 * @return int 
 */
int OLED_ShowASCIIString_AutoClear(OLEDSetting* obj,const char* str,int start_page,int start_col,OLED_FontSetting* font)
{
    if(!OLED_Verify(obj) || !str || start_page < 0 || start_col < 0 || !FontVerify(font)) return 0;
    for(int i = 0;i < font->page_per_char && start_page + i < obj->n_page;i++)//为尽量避免切换手动光标位置，逐page输出，page结束才切下一page
    {
        //移动光标
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartCmd(obj)) goto END_AND_QUIT;
        if(!OLED_ToPage(obj,start_page + i)) goto END_AND_QUIT;
        if(!OLED_ToCol(obj,start_col)) goto END_AND_QUIT;;
        I2CSoft_End(obj->i2c);

        //发送数据
        if(!OLED_Start(obj)) goto END_AND_QUIT;
        if(!OLED_StartData(obj)) goto END_AND_QUIT;

        int j;
        for(j = 0;str[j];j++)
        {
            const uint8_t* ch_data = GetCharOffsett(font,str[j]);
            const uint8_t* tmp = ch_data ? ch_data + i * font->col_per_char : NULL;
            for(int c = 0;c < font->col_per_char;c++)
            {
                if(!I2CSoft_TransmitByte(obj->i2c,
                ch_data ? tmp[c] : 0x00))
                    goto END_AND_QUIT;//光标自动下一列
            }
        }
        int cur_col = start_col + j * font->col_per_char;
        for(int c = cur_col;c < obj->n_col;c++)
        {
            if(!I2CSoft_TransmitByte(obj->i2c,0x00)) goto END_AND_QUIT;
        }

        I2CSoft_End(obj->i2c);        
    }
    return 1;

END_AND_QUIT:
    I2CSoft_End(obj->i2c);
    return 0;
}

/**
 * @brief Another String Display function featuring entering new line when encountering '\n', and clearing afterwards cols.
 * 
 * @param obj 
 * @param str 
 * @param start_page 
 * @param start_col 
 * @param font 
 * @return int 
 */
int OLED_ShowASCIIString_AutoLine(OLEDSetting* obj,const char* str,int start_page,int start_col,OLED_FontSetting* font)//自动换行
{
    if(!OLED_Verify(obj) || !str || !FontVerify(font) || start_page < 0 || start_col < 0) return 0;

    //求长度
    int len = 0;
    while(str[len]) len++;

    //逐行显示
    int line_cnt = 0;
    int head = 0;
    for(int i = 0;str[i];i++)
    {
        if(str[i] == '\n')
        {
            if(!OLED_ShowASCIICharArray_AutoClear(obj,str + head,i - head,
            start_page + line_cnt * font->page_per_char,
            start_col,
            font))
            {
                return 0;
            }
            else
            {
                head = i + 1;
                line_cnt++;
            }
        }
    }
    if(!OLED_ShowASCIICharArray_AutoClear(obj,str + head,len - head,
            start_page + line_cnt * font->page_per_char,
            start_col,
            font)) return 0;
    return 1;
}

/*FONT FONT FONT FONT FONT FONT */

/**
 * @brief check of font struct if valid
 * 
 * @param obj 
 * @return int 
 */
static inline int FontVerify(OLED_FontSetting* obj)
{
    if(!obj || !obj->table || obj->page_per_char <= 0 || obj->col_per_char <= 0) return 0;
    return 1;
}

/**
 * @brief Get the Char Offsett. No verify.
 * 
 * @param obj 
 * @param ch 
 * @return uint8_t* 
 */
static inline const uint8_t* GetCharOffsett(OLED_FontSetting* obj,char ch)
{
    if(ch < obj->first_char || ch > obj->first_char + obj->n_char - 1) return NULL;//越界不予计算
    return obj->table + 
    (ch - obj->first_char) * (obj->page_per_char * obj->col_per_char);
}

/**
 * @brief initialize a ASCIIFont Struct
 * 
 * @param dst 
 * @param Table 
 * @param N_char 
 * @param Page_per_char 
 * @param Col_per_char 
 * @param First first char.
 * @return int 
 */
int OLED_Font_Init(OLED_FontSetting* dst,const uint8_t* Table,int N_char,int Page_per_char,int Col_per_char,char First)
{
    if(!dst || !Table || Page_per_char <= 0 || Col_per_char <= 0) return 0;
    dst->table = Table;
    dst->n_char  = N_char;
    dst->page_per_char = Page_per_char;
    dst->col_per_char = Col_per_char;
    dst->first_char = First;
    return 1;
}