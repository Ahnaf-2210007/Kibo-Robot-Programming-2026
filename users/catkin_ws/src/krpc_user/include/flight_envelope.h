#pragma once
#include <tf/transform_datatypes.h>
#include <vector>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>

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
    double freeDistance(const tf::Vector3& start,const tf::Vector3& axis,double maximum)const{
        if(!enabled)return maximum;
        if(!inside(start))return 0;
        double lo=0,hi=maximum;
        for(int i=0;i<32;++i){double mid=(lo+hi)/2;if(segmentFree(start,start+axis*mid))lo=mid;else hi=mid;}
        return lo;
    }
    std::vector<tf::Vector3> path(const tf::Vector3& start,const tf::Vector3& finish) const {
        if(segmentFree(start,finish))return {finish};
        if(!inside(start)||!inside(finish)||obstacles.size()>12)return {};
        std::vector<tf::Vector3> nodes{start,finish};
        for(const auto& box:obstacles)for(int bits=0;bits<8;++bits){
            tf::Vector3 p;
            for(int k=0;k<3;++k)p[k]=(bits&(1<<k))?box.upper[k]+clearance+0.015:box.lower[k]-clearance-0.015;
            if(inside(p))nodes.push_back(p);
        }
        std::vector<double> distance(nodes.size(),std::numeric_limits<double>::infinity());
        std::vector<int> parent(nodes.size(),-1);std::vector<bool> done(nodes.size());distance[0]=0;
        for(size_t step=0;step<nodes.size();++step){
            int from=-1;for(size_t i=0;i<nodes.size();++i)if(!done[i]&&(from<0||distance[i]<distance[from]))from=i;
            if(from<0||!std::isfinite(distance[from]))break;if(from==1)break;done[from]=true;
            for(size_t j=0;j<nodes.size();++j)if(!done[j]&&segmentFree(nodes[from],nodes[j])){
                double next=distance[from]+(nodes[j]-nodes[from]).length();
                if(next<distance[j]){distance[j]=next;parent[j]=from;}
            }
        }
        if(parent[1]<0)return {};
        std::vector<tf::Vector3> result;for(int at=1;at!=0;at=parent[at])result.push_back(nodes[at]);
        std::reverse(result.begin(),result.end());return result;
    }

};
}
