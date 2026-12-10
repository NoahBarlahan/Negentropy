#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
template<class T>T min(T a,T b){return a<b?a:b;}
#define DRAM_ATTR
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
#define portENTER_CRITICAL_ISR(x) ((void)0)
#define portEXIT_CRITICAL_ISR(x) ((void)0)
#define ESP_ARDUINO_VERSION_MAJOR 2
using portMUX_TYPE=int;
uint32_t clockUs=1000000;
int pins[40]={},duties[2]={},servoPins[2]={};
uint32_t pwmReadyAt=0;
uint32_t micros(){return clockUs;}
uint32_t millis(){return clockUs/1000;}
void digitalWrite(int pin,int v){pins[pin]=v;}
int digitalRead(int pin){return pins[pin];}
void pinMode(int,int){}
void delay(int ms){clockUs+=ms*1000;}
double ledcSetup(int,int,int){return 50;}
void ledcWrite(int channel,uint32_t duty){duties[channel]=duty;pwmReadyAt=clockUs+20000;}
void ledcAttachPin(int pin,int channel){servoPins[channel]=pin;duties[channel]=0;}
uint32_t ledcRead(int channel){return clockUs>=pwmReadyAt?duties[channel]:0;}
uint32_t ledcReadFreq(int){return 49;} // quantized frequency readback
struct hw_timer_t{} timer;
hw_timer_t* timerBegin(int,int,bool){return &timer;}
void timerAttachInterrupt(hw_timer_t*,void(*)(),bool){}
void timerAlarmWrite(hw_timer_t*,int,bool){}
void timerAlarmEnable(hw_timer_t*){}
struct SerialMock {
 void begin(int){} int availableForWrite(){return 64;}
 size_t write(uint8_t*,size_t n){return n;}
 int available(){return 0;} int read(){return -1;}
} Serial;
