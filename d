      
#include "pid_menu.h"
#include "pid_param.h"
#include "oled.h"
#include "key.h"
#include <stdio.h>
#include <string.h>

static uint8_t selected=0;
static uint8_t running=0;
static uint16_t refresh_count=0;
static const char * const item_name[4]={"KP","KI","KD","BASE"};

static void Fixed2(char *out,const char *name,float value)
{
    int32_t n=(int32_t)(value*100.0f+0.5f);
    sprintf(out,"%s%d.%02d",name,(int)(n/100),(int)(n%100));
}
static void Fixed3(char *out,const char *name,float value)
{
    int32_t n=(int32_t)(value*1000.0f+0.5f);
    sprintf(out,"%s%d.%03d",name,(int)(n/1000),(int)(n%1000));
}
static void Adjust(uint8_t key)
{
    if(selected==0)
    {
        PID_Kp += (key==KEY2_EVENT)?0.01f:-0.01f;
        if(PID_Kp<0.0f) PID_Kp=0.0f;
        if(PID_Kp>5.0f) PID_Kp=5.0f;
    }
    else if(selected==1)
    {
        PID_Ki += (key==KEY2_EVENT)?0.001f:-0.001f;
        if(PID_Ki<0.0f) PID_Ki=0.0f;
        if(PID_Ki>1.0f) PID_Ki=1.0f;
    }
    else if(selected==2)
    {
        PID_Kd += (key==KEY2_EVENT)?0.01f:-0.01f;
        if(PID_Kd<0.0f) PID_Kd=0.0f;
        if(PID_Kd>5.0f) PID_Kd=5.0f;
    }
    else
    {
        if(key==KEY2_EVENT) PID_BaseSpeed+=10;
        else PID_BaseSpeed-=10;
        if(PID_BaseSpeed<0) PID_BaseSpeed=0;
        if(PID_BaseSpeed>800) PID_BaseSpeed=800;
    }
}
static void Display(void)
{
    char s[22];
    Fixed2(s,"KP:",PID_Kp);
    {
        char t[12];
        Fixed3(t," KI:",PID_Ki);
        strcat(s,t);
    }
    OLED_ShowString(1,1,s);

    Fixed2(s,"KD:",PID_Kd);
    sprintf(s+strlen(s)," BASE:%03d",PID_BaseSpeed);
    OLED_ShowString(2,1,s);

    sprintf(s,"ERR:%+5d LOST:%d",PID_LineError,PID_LineLost);
    OLED_ShowString(3,1,s);

    sprintf(s,"IR:%d%d%d%d SEL:%-4s %-4s",
        (PID_SensorState>>3)&1,(PID_SensorState>>2)&1,
        (PID_SensorState>>1)&1,PID_SensorState&1,
        item_name[selected],running?"RUN":"STOP");
    OLED_ShowString(4,1,s);
}
void PID_Menu_Init(void)
{
    Key_Init();
    OLED_Init();
    selected=0;
    running=0;
    Display();
}
void PID_Menu_Task(void)
{
    uint8_t key=Key_Scan();
    if(key==KEY1_EVENT) selected=(uint8_t)((selected+1)%4);
    else if(key==KEY2_EVENT || key==KEY3_EVENT) Adjust(key);
    else if(key==KEY4_EVENT) running=!running;

    refresh_count++;
    if(key!=KEY_NONE || refresh_count>=20)
    {
        refresh_count=0;
        Display();
    }
}
uint8_t PID_Menu_IsRunning(void){return running;}

    