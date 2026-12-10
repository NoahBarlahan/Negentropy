#pragma once
struct WireMock {
 uint8_t registers[256]={};int deviceAddress=0x69,address=0,reg=0,index=0;
 bool begin(int,int){return true;} void setClock(int){} void setTimeOut(int){}
 void beginTransmission(int a){address=a;} void write(uint8_t r){reg=r;}
 int endTransmission(bool){return address==deviceAddress?0:2;}
 size_t requestFrom(uint8_t a,size_t n,bool){index=0;return a==deviceAddress?n:0;}
 int available(){return 0;} int read(){return registers[(reg+index++)&255];}
} Wire;
