#include "../include/judge_geometry.h"
#include <cassert>
#include <iostream>
#include <iomanip>
int main() {
    using namespace judge_geometry;
    const auto ideal=evaluate({{0,0,0}},{{0,0,0,1}},{{1,0,0}},{{0,0,0,1}});
    assert(ideal.centering==0 && ideal.roll==0);
    const double h=std::acos(-1.0)/12;
    const auto rolled=evaluate({{0,0,0}},{{std::sin(h),0,0,std::cos(h)}},{{1,0,0}},{{0,0,0,1}});
    assert(std::abs(rolled.roll-30)<1e-9);
    bool rejected=false;
    try { evaluate({{0,0,0}},{{0,0,0,1}},{{0,0,0}},{{0,0,0,1}}); }
    catch(const std::runtime_error&) { rejected=true; }
    assert(rejected);
    Vector p,m;
    Quaternion q,t;
    while (std::cin >> p[0] >> p[1] >> p[2]) {
        for(double& v:q) std::cin >> v;
        for(double& v:m) std::cin >> v;
        for(double& v:t) std::cin >> v;
        const auto result=evaluate(p,q,m,t);
        std::cout << std::setprecision(17) << result.centering << ' ' << result.roll << '\n';
    }
}
