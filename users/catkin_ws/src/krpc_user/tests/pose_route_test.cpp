#include "../include/pose_route.h"
#include <cassert>
#include <random>
#include <algorithm>
int main() {
    std::mt19937 rng(725);
    for (int n=1;n<=6;++n) for (int trial=0;trial<8;++trial) {
        std::vector<int> groups,order;
        for (int i=0;i<n;++i) { groups.push_back(i); groups.push_back(i); order.push_back(i); }
        int start=groups.size(), goal=start+1;
        std::vector<std::vector<double>> cost(goal+1,std::vector<double>(goal+1));
        for (auto& row:cost) for (double& v:row) v=rng()%100;
        double best=1e9;
        do {
            for (int mask=0;mask<(1<<n);++mask) {
                int from=start; double total=0;
                for (int i:order) { int to=2*i+((mask>>i)&1); total+=cost[from][to]; from=to; }
                best=std::min(best,total+cost[from][goal]);
            }
        } while (std::next_permutation(order.begin(),order.end()));
        int visited=0,from=start; double total=0;
        for (int to:bestPoseRoute(groups,n,cost)) {
            assert(!(visited&(1<<groups[to]))); visited|=1<<groups[to];
            total+=cost[from][to]; from=to;
        }
        assert(visited==(1<<n)-1 && total+cost[from][goal]==best);
    }
}
