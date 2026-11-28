#pragma once

//整形系列
char* uitos(char* dst,unsigned int ui);
char* itos(char* dst,int i);
char* ulltos(char* dst,unsigned long long ui);
char* lltos(char* dst,long long i);
char* uicats(char* str,unsigned int ui);
char* icats(char* str,int i);
char* ullcats(char* str,unsigned long long ui);
char* llcats(char* str,long long i);

//浮点系列
char* lftos(char* dst,double lf,unsigned int precision);
char* lfcats(char* str,double lf,unsigned int precision);
char* lftos_trim(char* dst,double lf,unsigned int precision);
char* lfcats_trim(char* str,double lf,unsigned int precision);

char* ftos(char* dst,float f,unsigned int precision);
char* fcats(char* str,float f,unsigned int precision);
char* ftos_trim(char* dst,float f,unsigned int precision);
char* fcats_trim(char* str,float f,unsigned int precision);