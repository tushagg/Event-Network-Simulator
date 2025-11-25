#include "net_sim.h"
#include <algorithm>

using namespace netsim;

// Router::onArrive
void Router::onArrive(Packet pkt, const std::string& fromNeighborId, double nowMs){
    if(--pkt.ttl <= 0){
        sim_->incrDropped(pkt.src, pkt.dst);
        return;
    }
    if(pkt.dst == id_){
        // delivered to router (rare). Typically computers are endpoints.
        sim_->incrDelivered(pkt.src, pkt.dst, nowMs - pkt.tCreateMs);
        return;
    }
    std::string nh = pickNextHop(pkt.dst);
    if(nh.empty()){
        // if directly connected
        for(auto* L : links_){
            std::string other = (L->a==id_ ? L->b : L->a);
            if(other==pkt.dst){ nh=other; break; }
        }
        if(nh.empty()){ sim_->incrDropped(pkt.src, pkt.dst); return; }
    }
    bool ok = sim_->forwardVia(id_, nh, pkt);
    if(!ok) sim_->incrDropped(pkt.src, pkt.dst);
}

// Computer::scheduleFlows
void Computer::scheduleFlows(double nowMs){
    for(const auto& f : flows_){
        if(nowMs <= f.endMs){
            double t0 = std::max(nowMs, f.startMs);
            Event e; e.tMs = t0; e.type = EventType::GENERATE; e.genNodeId=id_; e.genFlowKey=f.key;
            sim_->schedule(e);
        }
    }
}

// Computer::onArrive
void Computer::onArrive(Packet pkt, const std::string& fromNeighborId, double nowMs){
    if(pkt.dst==id_){
        rxPackets++;
        sim_->incrDelivered(pkt.src, pkt.dst, nowMs - pkt.tCreateMs);
        return;
    }
    // If not destination, forward via routing decision (acts like host routing through default gateway)
    std::string nh = sim_->chooseNeighborFor(id_, pkt.dst);
    if(nh.empty()){ sim_->incrDropped(pkt.src, pkt.dst); return; }
    bool ok = sim_->forwardVia(id_, nh, pkt);
    if(!ok) sim_->incrDropped(pkt.src, pkt.dst);
}
