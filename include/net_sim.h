#ifndef NET_SIM_H
#define NET_SIM_H

#include <string>
#include <vector>
#include <queue>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <map>
#include <set>
#include <memory>
#include <random>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>

// Minimal common header that declares all core types.
// Implementations are split across .cpp files in src/
// Keep declarations here to avoid circular includes in .cpp files.

namespace netsim {

// Utilities (small, inline helpers)
namespace util {
    inline std::string trim(const std::string &s){
        size_t i=0, j=s.size();
        while(i<j && std::isspace((unsigned char)s[i])) ++i;
        while(j>i && std::isspace((unsigned char)s[j-1])) --j;
        return s.substr(i,j-i);
    }
    inline std::vector<std::string> split_ws(const std::string &s){
        std::vector<std::string> out; std::string t; std::istringstream iss(s);
        while(iss >> t) out.push_back(t);
        return out;
    }
    inline std::unordered_map<std::string,std::string> kvparse(const std::vector<std::string>& toks, size_t from){
        std::unordered_map<std::string,std::string> m;
        for(size_t i=from;i<toks.size();++i){
            auto &x = toks[i];
            auto pos = x.find('=');
            if(pos==std::string::npos) continue;
            std::string k = x.substr(0,pos);
            std::string v = x.substr(pos+1);
            m[k]=v;
        }
        return m;
    }
    inline bool ends_with(const std::string &s, const std::string &suf){
        if(s.size()<suf.size()) return false;
        return std::equal(suf.rbegin(),suf.rend(),s.rbegin());
    }
    inline double parse_time_ms(std::string v){
        if(ends_with(v,"ms")) v=v.substr(0,v.size()-2);
        else if(ends_with(v,"s")) return std::stod(v.substr(0,v.size()-1))*1000.0;
        return std::stod(v);
    }
    inline double parse_bw_mbps(std::string v){
        if(ends_with(v,"Mbps")) v=v.substr(0,v.size()-4);
        else if(ends_with(v,"M")) v=v.substr(0,v.size()-1);
        return std::stod(v);
    }
    inline double parse_rate_pps(std::string v){
        if(ends_with(v,"pps")) v=v.substr(0,v.size()-3);
        return std::stod(v);
    }
    inline uint64_t parse_u64(const std::string &v){ return (uint64_t) std::stoull(v); }
} // namespace util


// Packet ---------------------------------------------------------
struct Packet {
    uint64_t id{};
    std::string src;
    std::string dst;
    size_t sizeBytes{800};
    double tCreateMs{0};
    int ttl{64};
};

// Events ---------------------------------------------------------
enum class EventType { GENERATE, ARRIVE };

struct Event {
    double tMs{0};
    EventType type{EventType::ARRIVE};
    // For GENERATE
    std::string genNodeId; // Computer that generates
    std::string genFlowKey; // flow key to identify flow in the computer
    // For ARRIVE
    std::string recvNodeId;
    Packet pkt;
    // Ordering by time (min-heap via greater comparator)
    bool operator<(Event const& other) const { return tMs > other.tMs; }
};

// Forward declaration
class Simulator;

// Link -----------------------------------------------------------
class Link {
public:
    struct Channel {
        double bwMbps{100};
        double propMs{1};
        double bufferMaxMs{10};
        double nextFreeMs{0};
        double busyAccumMs{0};
        uint64_t drops{0};
    };

    std::string a, b; // endpoints
    Channel ab, ba; // a->b, b->a

    Link(std::string A, std::string B, double bwMbps, double propMs, double bufMs)
        : a(std::move(A)), b(std::move(B))
    {
        ab.bwMbps = ba.bwMbps = bwMbps;
        ab.propMs = ba.propMs = propMs;
        ab.bufferMaxMs = ba.bufferMaxMs = bufMs;
    }

    // Serialization time for a packet, in ms
    static double serMs(size_t bytes, double bwMbps){
        double seconds = (bytes * 8.0) / (bwMbps * 1e6);
        return seconds * 1000.0;
    }

    // Transmit from srcId to dstId (must be this link endpoints)
    // Returns true if scheduled; false if dropped due to buffer backlog
    bool transmit(const std::string& srcId, const std::string& dstId, const Packet& pkt, double nowMs, Simulator& sim);
};

// Node -----------------------------------------------------------
class Node {
protected:
    std::string id_;
    Simulator* sim_{};
    std::vector<Link*> links_;
public:
    explicit Node(std::string id): id_(std::move(id)) {}
    virtual ~Node() = default;
    void attachSim(Simulator* s){ sim_ = s; }
    const std::string& id() const { return id_; }
    void addLink(Link* l){ links_.push_back(l); }
    const std::vector<Link*>& links() const { return links_; }

    virtual bool isRouter() const { return false; }
    virtual bool isComputer() const { return false; }

    virtual void onArrive(Packet pkt, const std::string& fromNeighborId, double nowMs) = 0;
};

// Router ---------------------------------------------------------
class Router : public Node {
public:
    using Node::Node;
    bool isRouter() const override { return true; }

    // destId -> nextHopNeighborId
    std::unordered_map<std::string,std::string> fwd_;

    void setNextHop(const std::string& dst, const std::string& nh){ fwd_[dst]=nh; }

    std::string pickNextHop(const std::string& dst) const {
        auto it = fwd_.find(dst);
        if(it!=fwd_.end()) return it->second;
        return std::string{};
    }

    void onArrive(Packet pkt, const std::string& fromNeighborId, double nowMs) override;
};

// Computer (Traffic Generator + Endpoint) ------------------------
struct FlowSpec {
    std::string key;       // unique per-computer flow key
    std::string dst;       // destination node id
    double pps{10};   // packets per second
    size_t bytes{800};
    double startMs{0};
    double endMs{10000};
};

class Computer : public Node {
public:
    using Node::Node;
    bool isComputer() const override { return true; }

    std::vector<FlowSpec> flows_;
    std::unordered_map<std::string,FlowSpec> flowByKey_;

    // Stats
    uint64_t rxPackets{0};
    uint64_t txPackets{0};

    void addFlow(const FlowSpec& f){
        flows_.push_back(f);
        flowByKey_[f.key]=f;
    }

    void scheduleFlows(double nowMs);

    void onArrive(Packet pkt, const std::string& fromNeighborId, double nowMs) override;
};

// Simulator ------------------------------------------------------
class Simulator {
public:
    // Construction / setup
    std::unordered_map<std::string, std::unique_ptr<Node>> nodes; // id -> Node
    std::vector<std::unique_ptr<Link>> links;

    // Fast lookup
    std::unordered_map<std::string, std::vector<Link*>> adj; // nodeId -> links

    // Events
    std::priority_queue<Event> pq;
    double nowMs{0};
    double endMs{5000};

    // Randomness
    std::mt19937_64 rng{12345};

    // Metrics
    uint64_t pktIdCounter{1};
    struct FlowStats {
        uint64_t sent{0};
        uint64_t delivered{0};
        uint64_t dropped{0};
        double   sumLatencyMs{0};
        double   lastDeliveryMs{0};
    };
    // key: src+"->"+dst
    std::unordered_map<std::string, FlowStats> flowStats;

    // For link utilization
    double simStartMs{0};

    // Default routing metric
    std::string routingMetric{"latency"};

    // --------------- API ---------------
    template<class T, class...Args>
    T* addNode(const std::string& id, Args&&...args){
        auto n = std::make_unique<T>(id, std::forward<Args>(args)...);
        n->attachSim(this);
        T* raw = n.get();
        nodes[id] = std::move(n);
        return raw;
    }

    Link* addLink(const std::string& a, const std::string& b, double bwMbps, double propMs, double bufMs){
        auto l = std::make_unique<Link>(a,b,bwMbps,propMs,bufMs);
        Link* raw = l.get();
        links.push_back(std::move(l));
        nodes[a]->addLink(raw);
        nodes[b]->addLink(raw);
        adj[a].push_back(raw);
        adj[b].push_back(raw);
        return raw;
    }

    void schedule(Event e){ pq.push(std::move(e)); }

    uint64_t nextPktId(){ return pktIdCounter++; }

    Link* findLink(const std::string& x, const std::string& y){
        auto it = adj.find(x); if(it==adj.end()) return nullptr;
        for(auto* L: it->second){ if( (L->a==x && L->b==y) || (L->a==y && L->b==x)) return L; }
        return nullptr;
    }

    std::string flowKey(const std::string& s, const std::string& d){ return s+"->"+d; }

    void incrSent(const std::string& s, const std::string& d){ flowStats[flowKey(s,d)].sent++; }
    void incrDelivered(const std::string& s, const std::string& d, double lat);
    void incrDropped(const std::string& s, const std::string& d){ flowStats[flowKey(s,d)].dropped++; }

    // Routing table computation (Dijkstra)
    void computeAllRouting(const std::string& metric="latency");

    // Driving the simulation
    void run(double durationMs);

    // neighbor decision for src towards dst using router tables nearby
    std::string chooseNeighborFor(const std::string& src, const std::string& dst);

    // Deliver packet to neighbor (called by nodes)
    bool forwardVia(const std::string& from, const std::string& to, Packet p);

    void deliverToNodeAt(const std::string& recvNodeId, const Packet& pkt, double tMs);

    // Reporting
    void printReport();

    // Routing helpers
    void dijkstraFrom(const std::string& srcId, const std::string& metric,
                      std::unordered_map<std::string,double>& dist,
                      std::unordered_map<std::string,std::string>& parent);

    // Config parsing / demos
    bool loadConfig(const std::string& path);
    void buildDemo(const std::string& which);
};

} // namespace netsim

#endif // NET_SIM_H
