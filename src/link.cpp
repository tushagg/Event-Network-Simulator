#include "net_sim.h"
#include <algorithm>

using namespace netsim;

// Link::transmit implementation
bool Link::transmit(const std::string& srcId, const std::string& dstId, const Packet& pkt, double nowMs, Simulator& sim){
    Channel* ch = nullptr;
    if(srcId==a && dstId==b) ch=&ab;
    else if(srcId==b && dstId==a) ch=&ba;
    else return false; // invalid direction

    double sMs = serMs(pkt.sizeBytes, ch->bwMbps);
    double backlogMs = std::max(0.0, ch->nextFreeMs - nowMs);
    if(backlogMs > ch->bufferMaxMs){
        ch->drops++;
        sim.incrDropped(pkt.src, pkt.dst);
        return false;
    }

    double startMs = std::max(nowMs, ch->nextFreeMs);
    double arrival = startMs + sMs + ch->propMs;
    ch->nextFreeMs = startMs + sMs;
    ch->busyAccumMs += sMs;

    sim.deliverToNodeAt(dstId, pkt, arrival);
    return true;
}
