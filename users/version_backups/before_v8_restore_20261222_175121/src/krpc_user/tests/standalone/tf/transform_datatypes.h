#pragma once
// Numerical test adapter only. Production and catkin tests use the real ROS tf.
#include <cmath>
#include <geometry_msgs/Pose.h>
namespace tf {
class Vector3 {
    double a_[3];
public:
    Vector3():a_{0,0,0}{} Vector3(double x,double y,double z):a_{x,y,z}{}
    double x()const{return a_[0];} double y()const{return a_[1];} double z()const{return a_[2];}
    double& operator[](int i){return a_[i];}const double& operator[](int i)const{return a_[i];}
    double dot(const Vector3& b)const{return x()*b.x()+y()*b.y()+z()*b.z();}
    double length2()const{return dot(*this);}double length()const{return std::sqrt(length2());}
    Vector3 operator-()const{return {-x(),-y(),-z()};}
    Vector3& operator+=(const Vector3& b){for(int i=0;i<3;++i)a_[i]+=b[i];return *this;}
    Vector3& operator-=(const Vector3& b){for(int i=0;i<3;++i)a_[i]-=b[i];return *this;}
    Vector3& operator*=(double b){for(double& x:a_)x*=b;return *this;}
    Vector3& operator/=(double b){return *this*=1/b;}
    Vector3 cross(const Vector3& b)const{return {y()*b.z()-z()*b.y(),z()*b.x()-x()*b.z(),x()*b.y()-y()*b.x()};}
    Vector3 normalized()const{auto v=*this;return v/=length();}Vector3& normalize(){return *this/=length();}
};
inline Vector3 operator+(Vector3 a,const Vector3& b){return a+=b;}
inline Vector3 operator-(Vector3 a,const Vector3& b){return a-=b;}
inline Vector3 operator*(Vector3 a,double b){return a*=b;}
inline Vector3 operator*(double b,Vector3 a){return a*=b;}
inline Vector3 operator/(Vector3 a,double b){return a/=b;}
class Quaternion {
    double x_,y_,z_,w_;
public:
    Quaternion():x_(0),y_(0),z_(0),w_(1){}
    Quaternion(double x,double y,double z,double w):x_(x),y_(y),z_(z),w_(w){}
    Quaternion(const Vector3& axis,double angle){auto v=axis.normalized()*std::sin(angle/2);x_=v.x();y_=v.y();z_=v.z();w_=std::cos(angle/2);}
    double x()const{return x_;}double y()const{return y_;}double z()const{return z_;}double w()const{return w_;}
    Quaternion& normalize(){double n=std::sqrt(x_*x_+y_*y_+z_*z_+w_*w_);x_/=n;y_/=n;z_/=n;w_/=n;return *this;}
    Quaternion inverse()const{return {-x_,-y_,-z_,w_};}
};
inline Quaternion operator*(const Quaternion& a,const Quaternion& b){
    return {a.w()*b.x()+a.x()*b.w()+a.y()*b.z()-a.z()*b.y(),
            a.w()*b.y()-a.x()*b.z()+a.y()*b.w()+a.z()*b.x(),
            a.w()*b.z()+a.x()*b.y()-a.y()*b.x()+a.z()*b.w(),
            a.w()*b.w()-a.x()*b.x()-a.y()*b.y()-a.z()*b.z()};
}
inline Vector3 quatRotate(const Quaternion& q,const Vector3& v){auto r=q*Quaternion(v.x(),v.y(),v.z(),0)*q.inverse();return {r.x(),r.y(),r.z()};}
inline void quaternionMsgToTF(const geometry_msgs::Quaternion& q,Quaternion& r){r={q.x,q.y,q.z,q.w};}
inline void quaternionTFToMsg(const Quaternion& q,geometry_msgs::Quaternion& r){r.x=q.x();r.y=q.y();r.z=q.z();r.w=q.w();}
inline void vector3TFToMsg(const Vector3& v,geometry_msgs::Vector3& r){r.x=v.x();r.y=v.y();r.z=v.z();}
}
