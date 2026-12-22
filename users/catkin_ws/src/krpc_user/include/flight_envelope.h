#pragma once
#include <tf/transform_datatypes.h>
#include <vector>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace flight_envelope {
struct Box { tf::Vector3 lower, upper; };
class Envelope {
public:
    bool enabled=false;
    double clearance=0.12;
    Box room;
    std::vector<Box> obstacles;
    static void validate(const Box& b) {
        for(int i=0;i<3;++i)
            if(!std::isfinite(b.lower[i]) || !std::isfinite(b.upper[i]) || b.lower[i]>=b.upper[i])
                throw std::runtime_error("Invalid verified boundary box");
    }
    bool inside(const tf::Vector3& p) const {
        if(!enabled) return true;
        for(int i=0;i<3;++i)
            if(p[i]<room.lower[i]+clearance || p[i]>room.upper[i]-clearance) return false;
        for(const auto& b:obstacles) {
            bool contained=true;
            for(int i=0;i<3;++i) contained=contained && p[i]>=b.lower[i]-clearance && p[i]<=b.upper[i]+clearance;
            if(contained) return false;
        }
        return true;
    }
    bool segmentFree(const tf::Vector3& a,const tf::Vector3& b) const {
        if(!enabled) return true;
        if(!inside(a) || !inside(b)) return false;
        for(const auto& box:obstacles) {
            double entry=0,exit=1;
            bool hit=true;
            for(int i=0;i<3;++i) {
                const double d=b[i]-a[i],lo=box.lower[i]-clearance,hi=box.upper[i]+clearance;
                if(std::abs(d)<1e-10) { if(a[i]<lo || a[i]>hi) { hit=false; break; } }
                else {
                    double x=(lo-a[i])/d,y=(hi-a[i])/d;
                    if(x>y) std::swap(x,y);
                    entry=std::max(entry,x); exit=std::min(exit,y);
                    if(entry>exit) { hit=false; break; }
                }
            }
            if(hit) return false;
        }
        return true;
    }
};
}
