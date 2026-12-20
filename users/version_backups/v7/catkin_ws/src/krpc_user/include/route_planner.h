#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

// Matrix order: intermediate checkpoints, start, goal. Goal is always last.
inline std::vector<int> optimalRoute(const std::vector<std::vector<double>>& cost) {
    if (cost.size() < 2 || cost.size() > 18) throw std::runtime_error("Unsupported route size");
    const int n = static_cast<int>(cost.size()) - 2;
    for (const auto& row : cost) {
        if (row.size() != cost.size()) throw std::runtime_error("Invalid cost matrix");
        for (double value : row)
            if (!std::isfinite(value) || value < 0) throw std::runtime_error("Invalid route cost");
    }
    if (n == 0) return {};
    const int count = 1 << n;
    std::vector<std::vector<double>> dp(count, std::vector<double>(n, std::numeric_limits<double>::infinity()));
    std::vector<std::vector<int>> parent(count, std::vector<int>(n, -1));
    for (int i = 0; i < n; ++i) dp[1 << i][i] = cost[n][i];
    for (int mask = 1; mask < count; ++mask) {
        for (int i = 0; i < n; ++i) {
            if (!(mask & (1 << i))) continue;
            for (int j = 0; j < n; ++j) {
                if (mask & (1 << j)) continue;
                const int next = mask | (1 << j);
                const double candidate = dp[mask][i] + cost[i][j];
                if (candidate < dp[next][j]) {
                    dp[next][j] = candidate;
                    parent[next][j] = i;
                }
            }
        }
    }
    int last = 0;
    for (int i = 1; i < n; ++i)
        if (dp[count-1][i] + cost[i][n+1] < dp[count-1][last] + cost[last][n+1]) last = i;
    std::vector<int> route;
    for (int mask = count - 1; mask; ) {
        route.push_back(last);
        const int previous = parent[mask][last];
        mask ^= 1 << last;
        last = previous;
    }
    std::reverse(route.begin(), route.end());
    return route;
}
