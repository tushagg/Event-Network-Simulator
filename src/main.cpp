#include "net_sim.h"
#include <iostream>

using namespace netsim;

int main(int argc, char** argv){
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);

    Simulator sim;

    if(argc>=2){
        std::string arg1 = argv[1];
        if(arg1.rfind("--demo-",0)==0){
            std::string which = arg1.substr(7); // after --demo-
            sim.buildDemo(which);
            return 0;
        } else {
            if(!sim.loadConfig(arg1)){
                std::cerr << "Failed to load config: "<<arg1<<"\n";
                return 1;
            }
            return 0;
        }
    }

    // If no args, print help and run a tiny star demo
    std::cout << "Usage: ./net_sim <config.txt>\n"
            "       ./net_sim --demo-star|--demo-ring|--demo-line|--demo-mesh\n\n";
    sim.buildDemo("star");
    return 0;
}
