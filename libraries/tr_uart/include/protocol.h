#pragma once
#include <stdint.h>
#include <string.h>
#include <cmath>

namespace tr {
enum class Kind : uint8_t { command = 1, feedback = 2 };
struct Packet {
    Kind kind;
    uint8_t module, flags;
    uint32_t session, sequence, time_ms;
    float angle_rad, velocity_mps;
    int32_t ticks;
};
// v1: version, kind, module, flags; LE session, sequence, time, angle, velocity,
// cumulative ticks; CRC-16/CCITT-FALSE over first 28 bytes, stored LE.
constexpr unsigned raw_size = 30;
struct Frame { uint8_t bytes[raw_size + 2]; unsigned size; };
inline void put32(uint8_t *p, uint32_t x) {
    for (unsigned i=0; i<4; ++i) p[i] = static_cast<uint8_t>(x >> (8*i));
}
inline uint32_t get32(const uint8_t *p) {
    uint32_t x=0; for (unsigned i=0; i<4; ++i) x |= uint32_t(p[i]) << (8*i); return x;
}
inline void put_float(uint8_t *p, float f) {
    static_assert(sizeof(float)==4, "wire requires binary32"); uint32_t x; memcpy(&x,&f,4); put32(p,x);
}
inline float get_float(const uint8_t *p) { uint32_t x=get32(p); float f; memcpy(&f,&x,4); return f; }
inline uint16_t crc16(const uint8_t *p, unsigned n) {
    uint16_t crc=0xffff;
    while(n--) { crc ^= uint16_t(*p++) << 8; for(unsigned i=0;i<8;++i) crc=(crc&0x8000)?(crc<<1)^0x1021:crc<<1; }
    return crc;
}
inline Frame encode(const Packet &p) {
    uint8_t raw[raw_size]={1,static_cast<uint8_t>(p.kind),p.module,p.flags};
    put32(raw+4,p.session); put32(raw+8,p.sequence); put32(raw+12,p.time_ms);
    put_float(raw+16,p.angle_rad); put_float(raw+20,p.velocity_mps); put32(raw+24,uint32_t(p.ticks));
    auto crc=crc16(raw,28); raw[28]=uint8_t(crc); raw[29]=uint8_t(crc>>8);
    Frame out; unsigned pos=1, code=0;
    for(auto b:raw) { if(b) out.bytes[pos++]=b; else { out.bytes[code]=uint8_t(pos-code); code=pos++; } }
    out.bytes[code]=uint8_t(pos-code); out.bytes[pos++]=0; out.size=pos; return out;
}
inline bool decode(const Frame &f, Packet &p) {
    if(f.size!=sizeof(f.bytes) || f.bytes[f.size-1]!=0) return false;
    uint8_t raw[raw_size]; unsigned pos=0, n=0;
    while(pos<f.size-1) {
        unsigned code=f.bytes[pos++]; if(!code || code-1>f.size-1-pos) return false;
        for(unsigned j=1;j<code;++j) { if(!f.bytes[pos] || n==raw_size) return false; raw[n++]=f.bytes[pos++]; }
        if(pos<f.size-1) { if(n==raw_size) return false; raw[n++]=0; }
    }
    if(n!=raw_size || raw[0]!=1 || (raw[1]!=1 && raw[1]!=2) || raw[2]<1 || raw[2]>3 || !get32(raw+4) || crc16(raw,28)!=(raw[28]|uint16_t(raw[29])<<8)) return false;
    float angle=get_float(raw+16), velocity=get_float(raw+20); if(!std::isfinite(angle)||!std::isfinite(velocity)) return false;
    auto bits=get32(raw+24); int32_t ticks; memcpy(&ticks,&bits,4);
    p={Kind(raw[1]),raw[2],raw[3],get32(raw+4),get32(raw+8),get32(raw+12),angle,velocity,ticks}; return true;
}
}
