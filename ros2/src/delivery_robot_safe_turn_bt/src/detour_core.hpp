#pragma once
// Pure grid geometry, independent of ROS. Unknown and lethal map cells are unsafe.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>
namespace delivery_detour {
struct Grid {
  int width=0,height=0;
  double resolution=0.0, origin_x=0.0, origin_y=0.0, origin_yaw=0.0;
  const std::vector<int8_t>* data=nullptr;
};
struct Waypoint {double x=0.0,y=0.0, score=0.0;};
inline bool footprint_free(const Grid& g,double x,double y,double radius=0.18) {
  if (!g.data || g.width<4 || g.height<4 || g.resolution<=0.0 ||
      g.data->size()!=static_cast<size_t>(g.width)*g.height ||
      !std::isfinite(x)||!std::isfinite(y)||radius<0) return false;
  const double c=std::cos(g.origin_yaw),s=std::sin(g.origin_yaw);
  const double dx=x-g.origin_x,dy=y-g.origin_y;
  const double gx=(c*dx+s*dy)/g.resolution;
  const double gy=(-s*dx+c*dy)/g.resolution;
  const double rr=radius/g.resolution;
  const int ix=static_cast<int>(std::floor(gx));
  const int iy=static_cast<int>(std::floor(gy));
  const int range=static_cast<int>(std::ceil(rr))+1;
  if(ix-range<0 || iy-range<0 || ix+range>=g.width || iy+range>=g.height) return false;
  for(int yy=iy-range; yy<=iy+range; ++yy)
    for(int xx=ix-range; xx<=ix+range; ++xx) {
      if(std::hypot(xx+0.5-gx,yy+0.5-gy)>rr+0.5)continue;
      const int v=(*g.data)[static_cast<size_t>(yy)*g.width+xx];
      if(v<0 || v>=90) return false;
    }
  return true;
}
inline bool choose_via(const Grid& g,double rx,double ry,double tx,double ty,
                       bool left,Waypoint& out) {
  const double dx=tx-rx,dy=ty-ry,length=std::hypot(dx,dy);
  if (!std::isfinite(length)||length<0.75)return false;
  const double ux=dx/length,uy=dy/length, sign=left?1.0:-1.0;
  const double ahead[]={1.20,0.90,1.50,0.65};
  const double lateral[]={0.55,0.75,0.40,0.90};
  double best=std::numeric_limits<double>::infinity();
  bool found=false;
  for(double f:ahead){
    if(f>length-0.15)continue;
    for(double l:lateral){
      const double x=rx+f*ux-sign*l*uy;
      const double y=ry+f*uy+sign*l*ux;
      if(!footprint_free(g,x,y,0.18))continue;
      if(std::hypot(x-tx,y-ty)<0.24)continue;
      const double score=std::abs(f-1.05)*0.45+l*0.45;
      if(score<best){out={x,y,score};best=score;found=true;}
    }
  }
  return found;
}
} // namespace delivery_detour
