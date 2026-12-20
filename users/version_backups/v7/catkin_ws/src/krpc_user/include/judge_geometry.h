#pragma once
#include <array>
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace judge_geometry {
using Vector = std::array<double,3>;
using Quaternion = std::array<double,4>;
inline Quaternion normalize(Quaternion q) {
    double n=0;
    for (double v:q) { if (!std::isfinite(v)) throw std::runtime_error("Invalid quaternion"); n+=v*v; }
    n=std::sqrt(n);
    if (n<1e-9) throw std::runtime_error("Zero quaternion");
    for (double& v:q) v/=n;
    return q;
}
inline double twist(Quaternion q, const Vector& axis) {
    q=normalize(q);
    if (q[3]<0) for (double& v:q) v=-v;
    return 2*std::atan2(q[0]*axis[0]+q[1]*axis[1]+q[2]*axis[2],q[3])*180/std::acos(-1.0);
}
struct Angles { double centering; double roll; };
inline Angles evaluate(const Vector& position, const Quaternion& orientation,
                       const Vector& marker, const Quaternion& target) {
    Vector axis;
    double n=0;
    for (int i=0;i<3;++i) { axis[i]=marker[i]-position[i]; n+=axis[i]*axis[i]; }
    n=std::sqrt(n);
    if (!std::isfinite(n) || n<1e-9) throw std::runtime_error("Invalid marker direction");
    for (double& v:axis) v/=n;
    const auto q=normalize(orientation);
    const Vector forward={{1-2*(q[1]*q[1]+q[2]*q[2]),
                           2*(q[0]*q[1]+q[3]*q[2]),2*(q[0]*q[2]-q[3]*q[1])}};
    double dot=0;
    for (int i=0;i<3;++i) dot+=forward[i]*axis[i];
    const double centering=std::acos(std::max(-1.0,std::min(1.0,dot)))*180/std::acos(-1.0);
    const double difference=twist(q,axis)-twist(target,axis);
    const double roll=std::abs(std::remainder(difference,360.0));
    return {centering,roll};
}
}
