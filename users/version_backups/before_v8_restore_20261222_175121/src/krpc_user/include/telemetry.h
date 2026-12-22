#pragma once
#include "robot_state.h"
#include <iomanip>
#include <sstream>
namespace wrench_control {
inline std::string jsonVector(const tf::Vector3& v){std::ostringstream s;s<<std::fixed<<std::setprecision(6)<<"["<<v.x()<<","<<v.y()<<","<<v.z()<<"]";return s.str();}
inline std::string jsonQuaternion(const tf::Quaternion& q){std::ostringstream s;s<<std::fixed<<std::setprecision(6)<<"["<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"]";return s.str();}
}
