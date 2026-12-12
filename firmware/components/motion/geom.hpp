#pragma once

#include "motion.hpp"

namespace mr6::geo {
using V = std::array<double,3>;
using R = std::array<V,3>;
using Quat = std::array<double,4>; // w, x, y, z
struct Frame { V p; R r; };
constexpr double rad = 0.01745329251994329576924;
Frame frame(const Config& cfg,const Axes& q) noexcept;
Frame from_pose(const Pose& p) noexcept;
Pose to_pose(const Frame& f) noexcept;
Quat to_quat(const R& m) noexcept;
double separation(const Frame& a,const Frame& b) noexcept;
int branch(const Config&,const Axes&) noexcept; // Jacobian determinant sign; 0 = near rank loss
double rotation_deg(const Frame& a,const Frame& b) noexcept;
Frame lerp(const Frame& a,const Frame& b,double s) noexcept;
bool inverse(const Config&,const Frame&,const Axes&,Axes&,std::string&,PreflightGuard=nullptr,void* ctx=nullptr);
}
