#pragma once
#include <geometry_msgs/Pose.h>
#include "robot_state.h"
#include <vector>
namespace pose_candidates {
inline std::vector<geometry_msgs::Pose> generate(const geometry_msgs::Pose& nominal,const std::vector<geometry_msgs::Pose>& neighbors,double offset){
    std::vector<geometry_msgs::Pose> out{nominal};
    for(int axis=0;axis<3;++axis)for(int sign:{-1,1}){auto p=nominal;if(axis==0)p.position.x+=sign*offset;if(axis==1)p.position.y+=sign*offset;if(axis==2)p.position.z+=sign*offset;out.push_back(p);}
    tf::Vector3 origin(nominal.position.x,nominal.position.y,nominal.position.z);
    for(const auto& n:neighbors){tf::Vector3 d(n.position.x-origin.x(),n.position.y-origin.y(),n.position.z-origin.z());if(d.length()<1e-6)continue;d*=offset/d.length();auto p=nominal;p.position.x+=d.x();p.position.y+=d.y();p.position.z+=d.z();out.push_back(p);}
    for(int sign:{-1,1}){auto p=nominal;tf::Quaternion q;tf::quaternionMsgToTF(p.orientation,q);q=q*tf::Quaternion(tf::Vector3(1,0,0),sign*std::acos(-1.0)/90);tf::quaternionTFToMsg(q,p.orientation);out.push_back(p);}
    return out;
}

} // namespace pose_candidates
