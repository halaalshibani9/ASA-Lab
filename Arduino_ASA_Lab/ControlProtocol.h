#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
static uint16_t controlCRC(const char* s) {
  uint16_t crc=0xffff;
  while(*s){crc^=(uint16_t)(uint8_t)*s++<<8;for(uint8_t i=0;i<8;i++)crc=(crc&0x8000)?(uint16_t)((crc<<1)^0x1021):(uint16_t)(crc<<1);}
  return crc;
}
static bool readUInt(const char* s,unsigned long& n){
  if(!*s)return false; n=0;
  while(*s){if(*s<'0'||*s>'9')return false;unsigned long k=*s++-'0';if(n>(0xffffffffUL-k)/10UL)return false;n=n*10UL+k;}
  return true;
}
static bool verifyCRC(char* s){
  char* comma=strrchr(s,',');unsigned long n;
  if(!comma||!readUInt(comma+1,n)||n>65535UL)return false;
  *comma='\0';return controlCRC(s)==n;
}
