#pragma once
#include <vector>
#include <limits>
#include <stdexcept>
#include <cmath>
#include <functional>
#include <chrono>
struct RouteBudgetExceeded:std::runtime_error{RouteBudgetExceeded():std::runtime_error("Route compute budget exhausted") {}};

// Each vertex is one allowed pose. Visit one vertex per checkpoint group.
// The last two matrix vertices are the measured start and fixed goal.
inline std::vector<int> bestPoseRoute(const std::vector<int>& group, int groups,
                                     const std::vector<std::vector<double>>& cost, double budget_seconds=0.35) {
    auto began=std::chrono::steady_clock::now();unsigned work=0;
    const int poses = static_cast<int>(group.size());
    if (groups < 0 || groups > 16 || cost.size() != group.size()+2)
        throw std::invalid_argument("Invalid route dimensions");
    for (const auto& row : cost) {
        if (row.size()!=cost.size()) throw std::invalid_argument("Invalid route matrix");
        for (double c : row) if (std::isnan(c) || c<0) throw std::invalid_argument("Invalid edge cost");
    }
    std::vector<int> sizes(groups);
    for (int g : group) {
        if (g<0 || g>=groups) throw std::invalid_argument("Invalid checkpoint group");
        ++sizes[g];
    }
    for (int n : sizes) if (!n) throw std::invalid_argument("Empty checkpoint group");
    const int full=(1<<groups)-1, stride=poses+1;
    std::vector<double> memo(static_cast<size_t>(full+1)*stride,-1);
    std::vector<int> choice(memo.size(),-1);
    std::function<double(int,int)> solve = [&](int visited,int from) -> double {
        if((++work&1023)==0 && std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()>budget_seconds)throw RouteBudgetExceeded();
        if (visited==full) return cost[from][poses+1];
        const auto index=static_cast<size_t>(visited)*stride+from;
        if (memo[index]>=0) return memo[index];
        double best=std::numeric_limits<double>::infinity();
        for (int to=0;to<poses;++to) {
            const int bit=1<<group[to];
            if (visited & bit) continue;
            double time=cost[from][to]+solve(visited|bit,to);
            if (time<best) { best=time; choice[index]=to; }
        }
        return memo[index]=best;
    };
    if (!std::isfinite(solve(0,poses))) throw std::runtime_error("No feasible checkpoint route within configured boundaries");
    std::vector<int> route;
    int from=poses, visited=0;
    while (visited!=full) {
        from=choice[static_cast<size_t>(visited)*stride+from];
        route.push_back(from);
        visited |= 1<<group[from];
    }
    return route;
}
