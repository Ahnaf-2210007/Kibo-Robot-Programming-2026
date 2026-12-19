#include "../include/route_planner.h"
#include <cassert>
#include <numeric>
#include <random>

int main() {
    std::mt19937 random(42);
    assert(optimalRoute({{0,1},{1,0}}).empty());
    for (int n=1; n<=8; ++n) {
        for (int trial=0; trial<12; ++trial) {
            std::vector<std::vector<double>> cost(n+2, std::vector<double>(n+2));
            for (auto& row : cost) for (auto& value : row) value = random()%100 + 1;
            auto length = [&](const std::vector<int>& order) {
                double result = 0;
                int current = n;
                for (int next : order) { result += cost[current][next]; current = next; }
                return result + cost[current][n+1];
            };
            std::vector<int> permutation(n);
            std::iota(permutation.begin(),permutation.end(),0);
            double best = std::numeric_limits<double>::infinity();
            do { best = std::min(best,length(permutation)); }
            while (std::next_permutation(permutation.begin(),permutation.end()));
            const auto route = optimalRoute(cost);
            assert(static_cast<int>(route.size()) == n);
            auto sorted = route;
            std::sort(sorted.begin(),sorted.end());
            for (int i=0; i<n; ++i) assert(sorted[i] == i);
            assert(std::abs(length(route)-best) < 1e-9);
        }
    }
    bool rejected = false;
    try { optimalRoute({{0},{1,0}}); } catch (const std::runtime_error&) { rejected = true; }
    assert(rejected);
}
