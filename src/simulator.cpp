#include "net_sim.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <algorithm>

using namespace netsim;

// Utility: increment delivered (needs nowMs from sim to record lastDelivery)
void Simulator::incrDelivered(const std::string& s, const std::string& d, double lat){
    auto &fs = flowStats[flowKey(s,d)];
    fs.delivered++; fs.sumLatencyMs += lat; fs.lastDeliveryMs = nowMs;
}

// Routing: Dijkstra
void Simulator::dijkstraFrom(const std::string& srcId, const std::string& metric,
                             std::unordered_map<std::string,double>& dist,
                             std::unordered_map<std::string,std::string>& parent){
    // Edge cost function
    auto edgeCost = [&](Link* L, const std::string& u, const std::string& v){
        if(metric=="hops") return 1.0;
        // latency metric: prop + serialization for default 1500B
        double prop = (L->a==u && L->b==v) ? L->ab.propMs : L->ba.propMs;
        double bw   = (L->a==u && L->b==v) ? L->ab.bwMbps : L->ba.bwMbps;
        double ser  = Link::serMs(1500, bw);
        return prop + ser;
    };

    const double INF = 1e100;
    dist.clear(); parent.clear();
    for(auto &kv : nodes){ dist[kv.first]=INF; parent[kv.first]=""; }

    struct QN{ double d; std::string id; bool operator<(QN const& o) const { return d>o.d; } };
    std::priority_queue<QN> q;
    dist[srcId]=0; q.push({0,srcId});

    while(!q.empty()){
        auto [du,u] = q.top(); q.pop();
        if(du!=dist[u]) continue;
        for(auto* L : adj[u]){
            std::string v = (L->a==u?L->b:L->a);
            double w = edgeCost(L,u,v);
            if(dist[v] > du + w){ dist[v]=du+w; parent[v]=u; q.push({dist[v], v}); }
        }
    }
}

void Simulator::computeAllRouting(const std::string& metric){
    routingMetric = metric;
    // For every router, compute next hops to all nodes
    for(auto &kv : nodes){
        if(!kv.second->isRouter()) continue;
        Router* r = dynamic_cast<Router*>(kv.second.get());
        std::unordered_map<std::string,double> dist; std::unordered_map<std::string,std::string> parent;
        dijkstraFrom(r->id(), metric, dist, parent);
        // For each destination, find next hop from r
        for(auto &kv2 : nodes){
            std::string dst = kv2.first; if(dst==r->id()) continue;
            // Reconstruct path dst -> ... -> r, then reverse
            std::vector<std::string> path; std::string cur = dst; if(parent[cur].empty() && cur!=r->id()){
                // unreachable
                continue;
            }
            while(!cur.empty() && cur!=r->id()){ path.push_back(cur); cur = parent[cur]; }
            if(cur!=r->id()) continue; // unreachable
            std::reverse(path.begin(), path.end());
            if(!path.empty()){
                // First hop from r is path[0]
                r->setNextHop(dst, path.front());
            }
        }
    }
}

void Simulator::run(double durationMs){
    simStartMs = nowMs;
    endMs = nowMs + durationMs;
    while(!pq.empty()){
        Event e = pq.top();
        if(e.tMs > endMs) break;
        pq.pop();
        nowMs = e.tMs;
        if(e.type==EventType::GENERATE){
            // Generate packet from Computer
            auto it = nodes.find(e.genNodeId);
            if(it==nodes.end()) continue;
            Computer* c = dynamic_cast<Computer*>(it->second.get());
            if(!c) continue;
            auto fit = c->flowByKey_.find(e.genFlowKey);
            if(fit==c->flowByKey_.end()) continue;
            const FlowSpec &f = fit->second;
            if(nowMs < f.startMs - 1e-9 || nowMs > f.endMs + 1e-9) continue; // window check

            Packet p;
            p.id = nextPktId();
            p.src = c->id();
            p.dst = f.dst;
            p.sizeBytes = f.bytes;
            p.tCreateMs = nowMs;

            // Send to first neighbor (if multiple, use the one dictated by routing for dst if exists)
            std::string nh = chooseNeighborFor(c->id(), f.dst);
            if(nh.empty()){
                incrDropped(p.src, p.dst);
            } else {
                Link* link = findLink(c->id(), nh);
                if(link){ // transmit in direction c->nh
                    bool ok = link->transmit(c->id(), nh, p, nowMs, *this);
                    if(ok){
                        incrSent(p.src, p.dst);
                        c->txPackets++;
                    } else {
                        incrDropped(p.src, p.dst);
                    }
                }
            }

            // schedule next generation for this flow (deterministic spacing)
            double intervalMs = 1000.0 / std::max(1e-9, f.pps);
            Event next{ nowMs + intervalMs, EventType::GENERATE };
            next.genNodeId = c->id(); next.genFlowKey = f.key;
            schedule(next);
        } else if(e.type==EventType::ARRIVE){
            auto it = nodes.find(e.recvNodeId);
            if(it==nodes.end()) continue;
            Node* n = it->second.get();
            n->onArrive(e.pkt, /*from*/"", nowMs);
        }
    }

    // Advance time to end for utilization calc
    nowMs = endMs;
    printReport();
}

std::string Simulator::chooseNeighborFor(const std::string& src, const std::string& dst){
    // If src is a Router -> use its table; if Computer -> consult its adjacent routers
    Node* n = nodes[src].get();
    if(!n) return {};
    if(n->isRouter()){
        auto* r = dynamic_cast<Router*>(n);
        std::string nh = r->pickNextHop(dst);
        if(!nh.empty()) return nh;
    } else {
        // find any neighbor that is next hop according to any attached router's table
        for(auto* L : n->links()){
            std::string other = (L->a==src ? L->b : L->a);
            auto it = nodes.find(other); if(it==nodes.end()) continue;
            if(it->second->isRouter()){
                auto* r = dynamic_cast<Router*>(it->second.get());
                std::string nh = r->pickNextHop(dst);
                if(!nh.empty()) return other;
            }
        }
    }
    // fallback: if directly connected to destination
    if(findLink(src,dst)) return dst;
    // else pick any neighbor (last resort)
    if(!n->links().empty()){
        auto* L = n->links().front();
        return (L->a==src?L->b:L->a);
    }
    return {};
}

bool Simulator::forwardVia(const std::string& from, const std::string& to, Packet p){
    Link* L = findLink(from, to);
    if(!L) return false;
    return L->transmit(from, to, p, nowMs, *this);
}

void Simulator::deliverToNodeAt(const std::string& recvNodeId, const Packet& pkt, double tMs){
    Event e; e.tMs = tMs; e.type = EventType::ARRIVE; e.recvNodeId = recvNodeId; e.pkt = pkt;
    schedule(e);
}

// Reporting
void Simulator::printReport(){
    std::cout.setf(std::ios::fixed); std::cout<<std::setprecision(3);
    std::cout << "\n===== Simulation Report =====\n";
    std::cout << "Duration: " << (endMs - simStartMs) << " ms\n";

    // Flow stats
    std::cout << "\n-- Flows --\n";
    for(auto &kv : flowStats){
        const std::string &k = kv.first; auto &fs = kv.second;
        double avg = fs.delivered? (fs.sumLatencyMs / fs.delivered) : 0.0;
        std::cout << k << ": sent=" << fs.sent
             << ", delivered=" << fs.delivered
             << ", dropped=" << fs.dropped
             << ", avg_latency_ms=" << avg << "\n";
    }

    // Link utilization
    std::cout << "\n-- Links --\n";
    for(auto &Lup : links){
        auto* L = Lup.get();
        double dur = (endMs - simStartMs);
        double uAB = 100.0 * (L->ab.busyAccumMs / std::max(1.0, dur));
        double uBA = 100.0 * (L->ba.busyAccumMs / std::max(1.0, dur));
        std::cout << L->a << "<->" << L->b
             << "  a->b util=" << uAB << "% drops=" << L->ab.drops
             << "  b->a util=" << uBA << "% drops=" << L->ba.drops
             << "\n";
    }

    // Node stats (computers)
    std::cout << "\n-- Computers --\n";
    for(auto &kv : nodes){
        if(!kv.second->isComputer()) continue;
        Computer* c = dynamic_cast<Computer*>(kv.second.get());
        std::cout << c->id() << ": tx=" << c->txPackets << ", rx=" << c->rxPackets << "\n";
    }
    std::cout << "============================\n";
}

// Config parsing / load
bool Simulator::loadConfig(const std::string& path){
    std::ifstream in(path); if(!in) return false;
    std::string line; std::vector<std::string> lines;
    while(std::getline(in,line)){
        auto t = util::trim(line);
        if(t.empty() || t[0]=='#') continue;
        lines.push_back(t);
    }

    std::string metric = "latency";
    double durationMs = 5000;
    uint64_t seed = 12345;

    struct PendingLink{ std::string A,B; double bw,del,buf; };
    std::vector<PendingLink> pendLinks;

    struct PendingFlow{ std::string s,d; double pps; size_t bytes; double start,end; };
    std::vector<PendingFlow> pendFlows;

    // First pass: nodes, links, sim, metric, flows
    for(const std::string& ln : lines){
        auto toks = util::split_ws(ln);
        if(toks.empty()) continue;
        if(toks[0]=="node" && toks.size()>=3){
            std::string id = toks[1]; std::string type = toks[2];
            if(type=="router") addNode<Router>(id);
            else if(type=="computer") addNode<Computer>(id);
        } else if(toks[0]=="link" && toks.size()>=3){
            std::string A=toks[1], B=toks[2]; auto kv = util::kvparse(toks,3);
            double bw = kv.count("bw")? util::parse_bw_mbps(kv["bw"]) : 100.0;
            double del= kv.count("delay")? util::parse_time_ms(kv["delay"]) : 1.0;
            double buf= kv.count("buf")? util::parse_time_ms(kv["buf"]) : 10.0;
            pendLinks.push_back({A,B,bw,del,buf});
        } else if(toks[0]=="metric" && toks.size()>=2){
            metric = toks[1];
        } else if(toks[0]=="sim"){
            auto kv = util::kvparse(toks,1);
            if(kv.count("duration")) durationMs = util::parse_time_ms(kv["duration"]);
            if(kv.count("seed")) seed = util::parse_u64(kv["seed"]);
        } else if(toks[0]=="flow" && toks.size()>=3){
            std::string s=toks[1], d=toks[2]; auto kv = util::kvparse(toks,3);
            double pps = kv.count("pps")? util::parse_rate_pps(kv["pps"]) : 10.0;
            size_t bytes = kv.count("size")? (size_t)std::stoull(kv["size"]) : 800ULL;
            double start = kv.count("start")? util::parse_time_ms(kv["start"]) : 0.0;
            double end = kv.count("end")? util::parse_time_ms(kv["end"]) : durationMs;
            pendFlows.push_back({s,d,pps,bytes,start,end});
        }
    }

    rng.seed(seed);
    // Sanity: need at least one node; else bail
    if(nodes.empty()){
        std::cerr << "Config error: no nodes defined\n";
        return false;
    }

    // Install links
    for(auto &pl : pendLinks){
        if(!nodes.count(pl.A) || !nodes.count(pl.B)){
            std::cerr << "Config link error: unknown node(s) for "<<pl.A<<"-"<<pl.B<<"\n";
            return false;
        }
        addLink(pl.A, pl.B, pl.bw, pl.del, pl.buf);
    }

    // Routing tables
    computeAllRouting(metric);

    // Flows
    for(auto &pf : pendFlows){
        if(!nodes.count(pf.s) || !nodes.count(pf.d)){
            std::cerr << "Config flow error: unknown node(s) for "<<pf.s<<"->"<<pf.d<<"\n";
            continue;
        }
        Computer* c = dynamic_cast<Computer*>(nodes[pf.s].get());
        if(!c){ std::cerr << "Flow src is not a computer: "<<pf.s<<"\n"; continue; }
        FlowSpec f; f.key = flowKey(pf.s,pf.d); f.dst=pf.d; f.pps=pf.pps; f.bytes=pf.bytes; f.startMs=pf.start; f.endMs=pf.end;
        c->addFlow(f);
    }

    // Schedule Computer flows
    for(auto &kv : nodes){ if(kv.second->isComputer()) dynamic_cast<Computer*>(kv.second.get())->scheduleFlows(nowMs); }

    // Run
    run(durationMs);
    return true;
}

// Demo builders
void Simulator::buildDemo(const std::string& which){
    // Common params
    double bw=100, dEdge=1, dCore=2, buf=20;

    if(which=="star"){
        int N=6;
        auto* R = addNode<Router>("R"); (void)R;
        for(int i=1;i<=N;++i){
            std::string Ci = std::string("C")+std::to_string(i);
            addNode<Computer>(Ci);
            addLink("R", Ci, bw, dEdge, buf);
        }
        computeAllRouting("latency");
        for(int i=1;i<=N;++i){
            std::string s = std::string("C")+std::to_string(i);
            for(int j=1;j<=N;++j){ if(i==j) continue; std::string d = std::string("C")+std::to_string(j);
                auto* c = dynamic_cast<Computer*>(nodes[s].get());
                FlowSpec f; f.key=flowKey(s,d); f.dst=d; f.pps=30; f.bytes=800; f.startMs=0; f.endMs=5000; c->addFlow(f);
            }
        }
    } else if(which=="ring"){
        int N=6;
        std::vector<std::string> Rs; Rs.reserve(N);
        for(int i=0;i<N;++i){ std::string r = std::string("R")+std::to_string(i+1); addNode<Router>(r); Rs.push_back(r); }
        for(int i=0;i<N;++i){ std::string A=Rs[i], B=Rs[(i+1)%N]; addLink(A,B,bw,dCore,buf); }
        for(int i=0;i<N;++i){ std::string c = std::string("C")+std::to_string(i+1); addNode<Computer>(c); addLink(c, Rs[i], bw, dEdge, buf); }
        computeAllRouting("latency");
        for(int i=0;i<N;++i){ std::string s=std::string("C")+std::to_string(i+1); std::string d=std::string("C")+std::to_string((i+3)%N+1);
            auto* c = dynamic_cast<Computer*>(nodes[s].get()); FlowSpec f; f.key=flowKey(s,d); f.dst=d; f.pps=20; f.bytes=1000; f.startMs=0; f.endMs=5000; c->addFlow(f); }
    } else if(which=="line"){
        int N=6; std::vector<std::string> Rs; for(int i=0;i<N;++i){ std::string r = std::string("R")+std::to_string(i+1); addNode<Router>(r); Rs.push_back(r);} 
        for(int i=0;i<N-1;++i) addLink(Rs[i], Rs[i+1], bw, dCore, buf);
        addNode<Computer>("C1"); addLink("C1", Rs.front(), bw, dEdge, buf);
        addNode<Computer>("C2"); addLink("C2", Rs.back(),  bw, dEdge, buf);
        computeAllRouting("latency");
        auto* c1 = dynamic_cast<Computer*>(nodes["C1"].get()); FlowSpec f1; f1.key=flowKey("C1","C2"); f1.dst="C2"; f1.pps=50; f1.bytes=800; f1.startMs=0; f1.endMs=5000; c1->addFlow(f1);
        auto* c2 = dynamic_cast<Computer*>(nodes["C2"].get()); FlowSpec f2; f2.key=flowKey("C2","C1"); f2.dst="C1"; f2.pps=50; f2.bytes=800; f2.startMs=0; f2.endMs=5000; c2->addFlow(f2);
    } else if(which=="mesh"){
        std::vector<std::string> Rs = {"R1","R2","R3","R4"};
        for(auto &r:Rs) addNode<Router>(r);
        for(size_t i=0;i<Rs.size();++i) for(size_t j=i+1;j<Rs.size();++j) addLink(Rs[i], Rs[j], bw, dCore, buf);
        std::vector<std::string> Cs = {"C1","C2","C3","C4"};
        for(size_t i=0;i<Cs.size();++i){ addNode<Computer>(Cs[i]); addLink(Cs[i], Rs[i], bw, dEdge, buf);} 
        computeAllRouting("latency");
        auto add = [&](std::string s,std::string d){ auto* c = dynamic_cast<Computer*>(nodes[s].get()); FlowSpec f; f.key=flowKey(s,d); f.dst=d; f.pps=40; f.bytes=900; f.startMs=0; f.endMs=5000; c->addFlow(f); };
        add("C1","C3"); add("C3","C1"); add("C2","C4"); add("C4","C2");
    } else {
        std::cerr << "Unknown demo: "<<which<<"\n"; return; }

    for(auto &kv : nodes){ if(kv.second->isComputer()) dynamic_cast<Computer*>(kv.second.get())->scheduleFlows(nowMs); }
    run(5000);
}
