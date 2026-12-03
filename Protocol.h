#pragma once
#include "LineReader.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cstdint>
#include <cstddef>
#include <cerrno>
#include <climits>

// Linea: sesion,id,verbo,datos*CRC16\n
// CRC16-CCITT-FALSE cubre todo lo anterior a '*'. Sesion/id decimales.
// ACK = aceptado; DONE = accion terminada. No implica ENA deshabilitado.
namespace Protocol {
constexpr std::size_t FRAME_SIZE = 192;
struct Frame {
    uint32_t session = 0, id = 0;
    char verb[20] = {};
    char data[112] = {};
};
inline uint16_t crc16(const char *data, std::size_t length) {
    uint16_t crc = 0xffff;
    for (std::size_t i=0; i<length; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint8_t>(data[i])) << 8;
        for (int b=0;b<8;++b) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}
inline bool number(const char *text, uint32_t &out) {
    if (!text || !*text) return false;
    for (const char *p=text;*p;++p) if (*p<'0'||*p>'9') return false;
    errno=0; char *end=nullptr;
    const unsigned long value=std::strtoul(text,&end,10);
    if (errno || *end || value>UINT32_MAX) return false;
    out=static_cast<uint32_t>(value);return true;
}
inline bool parse(const char *line, Frame &out) {
    if (!line || std::strlen(line)>=FRAME_SIZE) return false;
    const char *star=std::strchr(line,'*');
    if (!star || std::strlen(star+1)!=4) return false;
    uint16_t check=0;
    for (const char *p=star+1;*p;++p) {
        const int nibble=(*p>='0'&&*p<='9')?*p-'0':(*p>='A'&&*p<='F')?*p-'A'+10:-1;
        if(nibble<0)return false;
        check=static_cast<uint16_t>((check<<4)|nibble);
    }
    if(check!=crc16(line,static_cast<std::size_t>(star-line)))return false;
    char body[FRAME_SIZE];const auto size=static_cast<std::size_t>(star-line);
    std::memcpy(body,line,size);body[size]='\0';
    char *first=std::strchr(body,','); if(!first)return false;*first++='\0';
    char *second=std::strchr(first,',');if(!second)return false;*second++='\0';
    char *third=std::strchr(second,',');if(!third)return false;*third++='\0';
    if(!number(body,out.session)||!number(first,out.id)||!*second ||
       std::strlen(second)>=sizeof(out.verb)||std::strlen(third)>=sizeof(out.data))return false;
    for(const char *p=second;*p;++p)if((*p<'A'||*p>'Z')&&*p!='_')return false;
    std::strcpy(out.verb,second);std::strcpy(out.data,third);return true;
}
inline bool send(SimpleUART &uart,uint32_t session,uint32_t id,const char *verb,const char *data="") {
    if(!verb||!data||std::strpbrk(verb,",*\r\n")||std::strpbrk(data,"*\r\n"))return false;
    char line[FRAME_SIZE];
    const int n=std::snprintf(line,sizeof(line),"%lu,%lu,%s,%s",
        static_cast<unsigned long>(session),static_cast<unsigned long>(id),verb,data);
    if(n<0 || static_cast<std::size_t>(n)+7>sizeof(line))return false;
    const auto check=crc16(line,static_cast<std::size_t>(n));
    const int tail=std::snprintf(line+n,sizeof(line)-n,"*%04X\n",static_cast<unsigned>(check));
    uart.write(line,static_cast<uint32_t>(n+tail));return true;
}
constexpr int64_t HEARTBEAT_US=500000LL;
constexpr int64_t LINK_TIMEOUT_US=5000000LL;
constexpr int64_t RETRY_US=2000000LL;
}
