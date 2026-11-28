#include "str_format.h"

typedef unsigned int uint;
typedef unsigned long long ull;
typedef long long ll;

static unsigned int lenOf(const char* str)
{
    if(!str) return 0;
    uint i = 0;
    while(str[i]) i++;
    return i;
}

static void reverse(char* str)
{
    if(!str || !str[0]) return;
    uint i = 0, j = lenOf(str) - 1;
    while(i < j)
    {
        char tmp = str[i];
        str[i] = str[j];
        str[j] = tmp;
        i++;
        j--;
    }
}

/*转换*/

char* uitos(char* dst,unsigned int ui)
{
    if(!dst) return ((void*)0);
    if(ui == 0)
    {
        dst[0] = '0';
        dst[1] = '\0';
        return dst;
    }
    int i = 0;
    while(ui != 0)
    {
        dst[i++] = ui % 10 + '0';
        ui /= 10;
    }
    dst[i] = '\0';
    reverse(dst);
    return dst;
}

char* itos(char* dst,int i)
{
    if(!dst) return ((void*)0);
    if(i < 0)
    {
        dst[0] = '-';
        return uitos(dst + 1,(uint)(-(i + 1)) + 1);
    }
    else return uitos(dst,i);
}

char* ulltos(char* dst,unsigned long long ui)
{
    if(!dst) return ((void*)0);
    if(ui == 0)
    {
        dst[0] = '0';
        dst[1] = '\0';
        return dst;
    }
    int i = 0;
    while(ui != 0)
    {
        dst[i++] = ui % 10 + '0';
        ui /= 10;
    }
    dst[i] = '\0';
    reverse(dst);
    return dst;
}

char* lltos(char* dst,long long i)
{
    if(!dst) return ((void*)0);
    if(i < 0)
    {
        dst[0] = '-';
        return ulltos(dst + 1,(ull)(-(i + 1)) + 1);
    }
    else return ulltos(dst,i);
}

char* lftos(char* dst,double lf,unsigned int precision)
{
    if(!dst) return ((void*)0);
    if(precision > 15) precision = 15;

    /* 编译期常量表，只读段，不占栈 */
    static const unsigned long long POW10[] = {
        1ULL, 10ULL, 100ULL, 1000ULL, 10000ULL,
        100000ULL, 1000000ULL, 10000000ULL, 100000000ULL, 1000000000ULL,
        10000000000ULL, 100000000000ULL, 1000000000000ULL, 10000000000000ULL,
        100000000000000ULL, 1000000000000000ULL,
        10000000000000000ULL, 100000000000000000ULL,
        1000000000000000000ULL, 10000000000000000000ULL
    };

    char* p = dst;

    if(lf < 0.0)
    {
        *p++ = '-';
        lf = -lf;
    }

    unsigned long long ip = (unsigned long long)lf;
    double fp = lf - (double)ip;

    unsigned long long fi = 0;
    if(precision > 0)
    {
        unsigned long long ps = POW10[precision];
        /* 一次性乘到目标精度再四舍五入，误差只影响最后一位 */
        fi = (unsigned long long)(fp * (double)ps + 0.5);
        if(fi >= ps)          /* 0.999... 进位到整数 */
        {
            fi = 0;
            ip++;
        }
    }

    /* 整数部分 */
    if(ip == 0)
    {
        *p++ = '0';
    }
    else
    {
        /* 找最高位，循环次数 = 实际位数 */
        int n = 0;
        while(n < 19 && ip >= POW10[n + 1]) n++;

        for(int i = n; i >= 0; i--)
        {
            unsigned int d = (unsigned int)(ip / POW10[i]);
            *p++ = (char)('0' + d);
            ip -= (unsigned long long)d * POW10[i];
        }
    }

    /* 小数部分 */
    if(precision > 0)
    {
        *p++ = '.';
        unsigned long long d = POW10[precision - 1];
        while(d)
        {
            *p++ = (char)('0' + (unsigned int)(fi / d));
            fi %= d;
            d /= 10;
        }
    }

    *p = '\0';
    return dst;
}

char* lftos_trim(char* dst,double lf,unsigned int precision)
{
    if(!dst) return ((void*)0);

    lftos(dst, lf, precision);   /* 先正常写 */

    if(precision == 0) return dst;   /* 没有小数点，无需处理 */

    char* p = dst + lenOf(dst) - 1;  /* 指向末尾 '\0' 前一个字符 */

    /* 往回删尾随 '0' */
    while(p > dst && *p == '0')
    {
        *p-- = '\0';
    }

    /* 如果末尾是小数点，也删掉 */
    if(*p == '.')
    {
        *p = '\0';
    }

    return dst;
}

char* ftos(char* dst,float f,unsigned int precision)
{
    if(!dst) return ((void*)0);

    /* 范围检查放最前，保证失败时完全不碰 dst */
    if(f != f)                     return ((void*)0);   /* NaN */
    if(f >=  4294967296.0f)        return ((void*)0);   /* 正超范围 */
    if(f <= -4294967296.0f)        return ((void*)0);   /* 负超范围 */

    if(precision > 7) precision = 7;

    /* 表缩到 10 项，只读段 40 字节 */
    static const unsigned long POW10[] = {
        1UL, 10UL, 100UL, 1000UL, 10000UL,
        100000UL, 1000000UL, 10000000UL,
        100000000UL, 1000000000UL
    };

    char* p = dst;

    if(f < 0.0f)
    {
        *p++ = '-';
        f = -f;
    }

    unsigned long ip = (unsigned long)f;
    float fp = f - (float)ip;

    unsigned long fi = 0;
    if(precision > 0)
    {
        unsigned long ps = POW10[precision];
        fi = (unsigned long)(fp * (float)ps + 0.5f);
        if(fi >= ps)
        {
            fi = 0;
            ip++;
        }
    }

    /* 整数部分 */
    if(ip == 0)
    {
        *p++ = '0';
    }
    else
    {
        int n = 0;
        while(n < 9 && ip >= POW10[n + 1]) n++;

        for(int i = n; i >= 0; i--)
        {
            unsigned long d = ip / POW10[i];
            *p++ = (char)('0' + d);
            ip -= d * POW10[i];
        }
    }

    /* 小数部分，全在 32 位内完成 */
    if(precision > 0)
    {
        *p++ = '.';
        unsigned long d = POW10[precision - 1];
        while(d)
        {
            *p++ = (char)('0' + fi / d);
            fi %= d;
            d /= 10;
        }
    }

    *p = '\0';
    return dst;
}


char* ftos_trim(char* dst,float f,unsigned int precision)
{
    if(!dst) return ((void*)0);

    ftos(dst, f, precision);

    if(precision == 0) return dst;

    char* p = dst + lenOf(dst) - 1;

    while(p > dst && *p == '0')
    {
        *p-- = '\0';
    }
    if(*p == '.')
    {
        *p = '\0';
    }

    return dst;
}

/*拼接*/

char* uicats(char* str,unsigned int ui)
{
    if(!str) return ((void*)0);
    return uitos(str + lenOf(str),ui);
}

char* icats(char* str,int i)
{
    if(!str) return ((void*)0);
    return itos(str + lenOf(str),i);
}

char* ullcats(char* str,unsigned long long ui)
{
    if(!str) return ((void*)0);
    return ulltos(str + lenOf(str),ui);
}

char* llcats(char* str,long long i)
{
    if(!str) return ((void*)0);
    return lltos(str + lenOf(str),i);
}

char* lfcats(char* str,double lf,unsigned int precision)
{
    if(!str) return ((void*)0);
    return lftos(str + lenOf(str),lf,precision);
}

char* lfcats_trim(char* str,double lf,unsigned int precision)
{
    if(!str) return ((void*)0);
    return lftos_trim(str + lenOf(str), lf, precision);
}

char* fcats(char* str,float f,unsigned int precision)
{
    if(!str) return ((void*)0);
    return ftos(str + lenOf(str), f, precision);
}

char* fcats_trim(char* str,float f,unsigned int precision)
{
    if(!str) return ((void*)0);
    return ftos_trim(str + lenOf(str), f, precision);
}

