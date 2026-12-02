#pragma once
#include "protocol.h"

namespace tr {
struct Report { float vx,vy,yaw_rate; uint32_t at_ms; };
struct Location { float x,y; };
struct Authority { bool configured,estop_clear,enabled,ready[3]; };
inline Frame command(uint8_t id, Location r, Report stick, Authority a, uint32_t session, uint32_t seq, uint32_t now) {
    Packet p{Kind::command,id,0,session,seq,now,0,0,0};
    if(a.configured && a.estop_clear && a.enabled && a.ready[0] && a.ready[1] && a.ready[2] && now-stick.at_ms<150) {
        const float x=stick.vx-stick.yaw_rate*r.y, y=stick.vy+stick.yaw_rate*r.x;
        if(std::isfinite(x) && std::isfinite(y)) {
            const float speed=std::hypot(x,y);
            if(std::isfinite(speed)) { p.flags=1; p.angle_rad=std::atan2(y,x); p.velocity_mps=speed; }
        }
    }
    return encode(p);
}
struct Output { bool enabled; float angle_rad,speed_mps; };
struct Measurement { float angle_rad,speed_mps; int32_t ticks; uint32_t at_ms; uint8_t flags; };
inline Frame feedback(uint8_t id,uint32_t session,uint32_t seq,Measurement m) {
    return encode({Kind::feedback,id,m.flags,session,seq,m.at_ms,m.angle_rad,m.speed_mps,m.ticks});
}
template<class Sink>
inline void apply(const Frame &f,uint8_t id,bool qualified,uint32_t session,Sink sink) {
    Packet p; Output out{};
    if(qualified && decode(f,p) && p.kind==Kind::command && p.session==session && p.module==id && p.flags==1)
        out={true,p.angle_rad,p.velocity_mps};
    sink(out);
}
}
