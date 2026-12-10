#pragma once
#include <string.h>
struct Preferences {
 struct Entry {char key[16]={};unsigned char bytes[128]={};size_t length=0;};
 Entry entries[16];
 bool failWrites=false,corruptWrites=false;
 Entry *find(const char *key){for(auto &e:entries)if(e.length&&!strcmp(e.key,key))return &e;return nullptr;}
 bool begin(const char*,bool){return true;}
 size_t getBytesLength(const char *key){auto e=find(key);return e?e->length:0;}
 size_t getBytes(const char *key,void *out,size_t n){
  auto e=find(key);if(!e||n<e->length)return 0;
  memcpy(out,e->bytes,e->length);return e->length;
 }
 size_t putBytes(const char *key,const void *data,size_t n){
  if(failWrites||n>128||strlen(key)>15)return 0;
  auto e=find(key);if(!e)for(auto &candidate:entries)if(!candidate.length){e=&candidate;break;}
  if(!e)return 0;
  strcpy(e->key,key);memcpy(e->bytes,data,n);e->length=n;
  if(corruptWrites&&n)e->bytes[0]^=1;
  return n;
 }
 bool isKey(const char *key){return find(key)!=nullptr;}
 bool remove(const char *key){auto e=find(key);if(e)e->length=0;return true;}
};
