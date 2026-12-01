#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <cstdint>
#include <string_view>
namespace nav502 {
constexpr double PI=3.14159265358979323846;
// V5.17 user-declared circular body radius <= 16 cm; geometry must be physically measured.
// 1cm per-side sampling allowance; independent Collision Monitor unchanged.
constexpr double PHYSICAL=0.16, PLAN=0.17, HALF=0.17, BODY=0.16, SAMPLE=.01, ANGLE_TOL=20*PI/180;
constexpr double PREFIX=.20, DEVIATION=.08, NEAR_ADVANCE=.05;
static_assert(HALF+SAMPLE<=0.1800001 && BODY+SAMPLE<=0.1700001);
// Narrow *planning trial*, never the physical collision envelope.
constexpr double TRIAL_BODY=.06, TRIAL_PLAN=.07, TRIAL_WARNING=.08;
static_assert(TRIAL_WARNING+SAMPLE<=.0900001);
// Local stop event debounce, not a collision check and not a stop command.
struct MotionBlockGate {
  bool timing=false; int64_t since_ms=0;
  void reset(){timing=false;since_ms=0;}
  bool update(bool action,bool demand,bool output_zero,bool robot_zero,int64_t now_ms){
    if(!(action&&demand&&output_zero&&robot_zero)){reset();return false;}
    if(!timing||now_ms<since_ms){timing=true;since_ms=now_ms;}
    return now_ms-since_ms>=500;
  }
};
struct Pose {double x=0,y=0,a=0;};
struct Point {double x,y;};
struct Block {const char* reason="CLEAR";Point point{};int i=-1,j=-1,value=-999;};
inline bool finite(Pose p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.a);}
inline double norm(double a){return std::atan2(std::sin(a),std::cos(a));}
inline double dist(Pose a,Pose b){return std::hypot(a.x-b.x,a.y-b.y);}
inline Pose advance(Pose p,double d){return {p.x+d*std::cos(p.a),p.y+d*std::sin(p.a),p.a};}
inline bool within(Point q,Pose p,double half){double c=std::cos(p.a),s=std::sin(p.a),x=q.x-p.x,y=q.y-p.y;return std::abs(c*x+s*y)<=half+1e-9&&std::abs(-s*x+c*y)<=half+1e-9;}
// OccupancyGrid values: 100 lethal, -1 unknown; do NOT treat all inflated cells as obstacles.
struct Grid {
  int w=0,h=0; double res=0; Pose origin; std::vector<int8_t> data;
  bool valid()const{return w>0&&h>0&&res>=.005&&res<=.20&&finite(origin)&&data.size()==size_t(w)*size_t(h);}
  Point local(Point q)const{double c=std::cos(origin.a),s=std::sin(origin.a),x=q.x-origin.x,y=q.y-origin.y;return {c*x+s*y,-s*x+c*y};}
  // A scan hit close to an occupied cell of the saved map is not a *new* hit.
  // This classification is only used for early warnings, never hard checks.
  bool known_obstacle(Point q,double tol=.075)const{
    if(!valid()||!std::isfinite(q.x)||!std::isfinite(q.y))return false;
    auto p=local(q);int x0=std::max(0,int(std::floor((p.x-tol)/res))),x1=std::min(w-1,int(std::floor((p.x+tol)/res)));
    int y0=std::max(0,int(std::floor((p.y-tol)/res))),y1=std::min(h-1,int(std::floor((p.y+tol)/res)));
    for(int j=y0;j<=y1;++j)for(int i=x0;i<=x1;++i){if(data[size_t(j)*w+i]<65)continue;
      double dx=std::max({i*res-p.x,0.,p.x-(i+1)*res}),dy=std::max({j*res-p.y,0.,p.y-(j+1)*res});
      if(std::hypot(dx,dy)<=tol)return true;}
    return false;
  }
  bool clear(Pose p,double half,bool unknown=true,Block* block=nullptr)const{
    if(!valid()||!finite(p)){if(block)block->reason="GRID_INVALID";return false;}
    auto q=local({p.x,p.y});p={q.x,q.y,norm(p.a-origin.a)};
    double c=std::abs(std::cos(p.a)),s=std::abs(std::sin(p.a));
    double radius=half*(c+s),r=radius+res*.5;
    if(p.x-radius<0||p.y-radius<0||p.x+radius>=w*res||p.y+radius>=h*res){if(block)block->reason="GRID_OUT_OF_BOUNDS";return false;}
    int x0=std::max(0,int(std::floor((p.x-r)/res))),x1=std::min(w-1,int(std::floor((p.x+r)/res)));
    int y0=std::max(0,int(std::floor((p.y-r)/res))),y1=std::min(h-1,int(std::floor((p.y+r)/res)));
    // Separating axes for a grid cell square and rotated footprint, includes edge contact.
    for(int j=y0;j<=y1;++j)for(int i=x0;i<=x1;++i){
      auto v=data[size_t(j)*w+i];if(v<100&&!(unknown&&v<0))continue;
      Point t{(i+.5)*res,(j+.5)*res};
      if(std::abs(t.x-p.x)<=radius+res*.5+1e-9&&std::abs(t.y-p.y)<=radius+res*.5+1e-9&&within(t,p,half+res*.5*(c+s))){if(block){block->reason=v<0?"GRID_UNKNOWN":"GRID_LETHAL";block->i=i;block->j=j;block->value=v;double co=std::cos(origin.a),si=std::sin(origin.a);block->point={origin.x+co*t.x-si*t.y,origin.y+si*t.x+co*t.y};}return false;}
    }return true;
  }

  // V5.19.1: exact disk-to-occupied-cell intersection for the user's circular
  // recovery footprint. Previous Grid::clear() used an oriented SQUARE with
  // half-width PHYSICAL + SAMPLE and rejected rear-wall corners unnecessarily.
  // This check still rejects any lethal/unknown cell that intersects the disk,
  // including those behind the robot. No costmap cells are altered.
  bool clear_disk(Pose p,double radius,bool unknown=true,Block* block=nullptr)const{
    if(!valid()||!finite(p)||!std::isfinite(radius)||radius<=0){if(block)block->reason="GRID_INVALID";return false;}
    const auto q=local({p.x,p.y});
    if(q.x-radius<0||q.y-radius<0||q.x+radius>=w*res||q.y+radius>=h*res){
      if(block)block->reason="GRID_OUT_OF_BOUNDS";return false;
    }
    const int x0=std::max(0,int(std::floor((q.x-radius)/res)));
    const int x1=std::min(w-1,int(std::floor((q.x+radius)/res)));
    const int y0=std::max(0,int(std::floor((q.y-radius)/res)));
    const int y1=std::min(h-1,int(std::floor((q.y+radius)/res)));
    for(int j=y0;j<=y1;++j)for(int i=x0;i<=x1;++i){
      const int v=int(data[size_t(j)*w+i]);
      if(v<100 && !(unknown&&v<0))continue;
      const double cx=(i+.5)*res,cy=(j+.5)*res;
      const double dx=std::max(0.,std::abs(q.x-cx)-res*.5);
      const double dy=std::max(0.,std::abs(q.y-cy)-res*.5);
      if(std::hypot(dx,dy)<=radius+1e-10){
        if(block){
          block->reason=v<0?"GRID_UNKNOWN":"GRID_LETHAL";
          block->i=i;block->j=j;block->value=v;
          const double co=std::cos(origin.a),si=std::sin(origin.a);
          block->point={origin.x+co*cx-si*cy,origin.y+si*cx+co*cy};
        }
        return false;
      }
    }
    return true;
  }
};
struct Scene {
  Grid grid,static_map;std::vector<Point> scan;
  std::vector<Point> novel_scan()const{std::vector<Point> out;out.reserve(scan.size());for(auto p:scan)if(!static_map.known_obstacle(p))out.push_back(p);return out;}
  bool clear(Pose p,double half,bool unknown=true,Block* block=nullptr)const{
    if(!grid.clear(p,half,unknown,block))return false;
    for(auto q:scan)if(within(q,p,half)){if(block){block->reason="SCAN";block->point=q;}return false;}
    return true;
  }
  // Round footprint swept-motion guard used ONLY for bounded forward/reverse
  // escape actions; all other navigation checks remain exactly as V5.19.
  bool escape_segment_round(Pose a,Pose b,double physical_radius,bool unknown=true,Block* block=nullptr)const{
    if(!finite(a)||!finite(b)||!std::isfinite(physical_radius)||physical_radius<=0){
      if(block)block->reason="INVALID_SEGMENT";return false;
    }
    const double d=dist(a,b),da=norm(b.a-a.a);
    if(d>.30||std::abs(da)>1e-4){if(block)block->reason="ESCAPE_NOT_STRAIGHT";return false;}
    const int n=std::max(1,int(std::ceil(d/.01)));
    const double r=physical_radius+SAMPLE;
    for(int i=0;i<=n;++i){
      const double t=double(i)/n;
      Pose p{a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t,a.a};
      if(!grid.clear_disk(p,r,unknown,block))return false;
      for(auto q:scan)if(std::hypot(q.x-p.x,q.y-p.y)<=r+1e-10){
        if(block){block->reason="SCAN";block->point=q;}return false;
      }
    }
    return true;
  }
  bool segment(Pose a,Pose b,double half,bool unknown=true,Block* block=nullptr)const{
    if(!finite(a)||!finite(b)){if(block)block->reason="INVALID_SEGMENT";return false;}
    double d=dist(a,b),da=norm(b.a-a.a);if(d>100){if(block)block->reason="INVALID_SEGMENT";return false;}
    int n=std::max(1,int(std::ceil(std::max(d/.01,std::abs(da)/.02))));
    // Conservative sample padding accounts for the maximum motion between samples.
    for(int i=0;i<=n;++i){double t=double(i)/n;if(!clear({a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t,a.a+da*t},half+SAMPLE,unknown,block))return false;}
    return true;
  }
  bool spin(Pose p,double delta,double half=BODY)const{if(!std::isfinite(delta)||std::abs(delta)>PI+.001)return false;Pose b=p;b.a+=delta;return segment(p,b,half);}
  bool translation(Pose p,double distance,double half=BODY)const{return segment(p,advance(p,distance),half);}
  bool side(Pose p,double delta,double d=.30,double half=BODY)const{
    if(!spin(p,delta,half))return false;Pose q=p;q.a+=delta;Pose e=advance(q,d);
    return translation(q,d,half)&&spin(e,-delta,half);
  }
  double side_choice(Pose p,double half=BODY)const{
    double best=0,score=-1;
    for(double a:{PI/2,-PI/2})if(side(p,a,.30,half)){
      Pose q=p;q.a+=a;double free=.30;for(double d=.35;d<=.80;d+=.05){if(!translation(q,d,half))break;free=d;}
      if(free>score){score=free;best=a;}
    }return best;
  }
  double heading(Pose p,double bearing,double distance)const{
    double best=std::numeric_limits<double>::quiet_NaN(),score=1e9;
    for(double deg:{30.,-30.,45.,-45.,60.,-60.,90.,-90.,120.,-120.,150.,-150.,180.}){
      double a=deg*PI/180;Pose q=p;q.a+=a;
      if(!spin(p,a)||!translation(q,distance,HALF))continue;
      double cost=std::abs(norm(q.a-bearing))+.30*std::abs(a);
      if(cost<score){score=cost;best=a;}
    }return best;
  }
  struct RouteCheck {bool valid=false;bool hit=false;Point point{};Pose at{};Block block{};};
  // Check only remaining route; native Nav2 independently validates its global costmap.
  // Interpolate stored path orientations (not invented spins at corners or from robot to path).
  RouteCheck route_hits(Pose robot,const std::vector<Pose>& path,const std::vector<Point>& points,double half,bool check_grid=false)const{
    RouteCheck result;
    if(path.empty()||path.size()>12000||!finite(robot))return result;
    for(auto p:path)if(!finite(p))return result;
    size_t k=0;Pose start=path.front();double best=dist(robot,start);
    for(size_t i=0;i+1<path.size();++i){auto a=path[i],b=path[i+1];double dx=b.x-a.x,dy=b.y-a.y,l=dx*dx+dy*dy;if(l<1e-12)continue;
      double t=std::clamp(((robot.x-a.x)*dx+(robot.y-a.y)*dy)/l,0.,1.);
      Pose p{a.x+t*dx,a.y+t*dy,a.a+t*norm(b.a-a.a)};double d=dist(robot,p);
      if(d<best-1e-9){best=d;k=i;start=p;}}
    if(best>.20)return result;
    result.valid=true;
    auto hit=[&](Pose p){if(check_grid&&!grid.clear(p,half+SAMPLE,true,&result.block)){result.hit=true;result.point=result.block.point;result.at=p;return true;}for(auto q:points)if(within(q,p,half+SAMPLE)){result.hit=true;result.point=q;result.at=p;return true;}return false;};
    // Actual pose is checked; do not fabricate a spin to the nearest path pose.
    if(hit(robot)||hit(start))return result;
    for(size_t i=k+1;i<path.size();++i){auto b=path[i];double d=dist(start,b),da=norm(b.a-start.a);if(d>100){result.valid=false;return result;}
      int n=std::max(1,int(std::ceil(std::max(d/.01,std::abs(da)/.02))));
      for(int j=1;j<=n;++j){double t=double(j)/n;if(hit({start.x+(b.x-start.x)*t,start.y+(b.y-start.y)*t,start.a+da*t}))return result;}start=b;
    }
    return result;
  }
  // A bounded local prefix is only a retention permission, never a new global route.
  // Fail closed for deviations, unknown or lethal cells and all scan points.
  bool execution_clear(Pose robot,const std::vector<Pose>& path,double horizon=PREFIX,Block* block=nullptr)const{
    if(block)block->reason="INVALID_PATH";
    if(!finite(robot)||path.empty()||path.size()>12000||!std::isfinite(horizon)||horizon<=0)return false;
    for(auto p:path)if(!finite(p))return false;
    size_t k=0;Pose start=path.front();double best=dist(robot,start);
    for(size_t i=0;i+1<path.size();++i){auto a=path[i],b=path[i+1];double dx=b.x-a.x,dy=b.y-a.y,l=dx*dx+dy*dy;if(l<1e-12)continue;
      double t=std::clamp(((robot.x-a.x)*dx+(robot.y-a.y)*dy)/l,0.,1.);
      Pose p{a.x+t*dx,a.y+t*dy,a.a+t*norm(b.a-a.a)};double d=dist(robot,p);
      if(d<best-1e-9){best=d;k=i;start=p;}}
    if(best>DEVIATION){if(block)block->reason="DEVIATION_GT_8CM";return false;}
    if(!segment(robot,start,PHYSICAL,true,block))return false;
    double left=horizon;
    for(size_t i=k+1;i<path.size();++i){Pose b=path[i];double d=dist(start,b);if(d>100)return false;
      if(d>left){double t=left/d;b={start.x+(b.x-start.x)*t,start.y+(b.y-start.y)*t,start.a+norm(b.a-start.a)*t};return segment(start,b,PHYSICAL,true,block);}
      if(!segment(start,b,PHYSICAL,true,block))return false;
      left-=d;start=b;if(left<=1e-9)return true;
    }return true;
  }
  bool near_obstruction(Pose robot)const{Block b; if(segment(robot,advance(robot,NEAR_ADVANCE),PHYSICAL,false,&b))return false;return std::string_view(b.reason)=="SCAN"||std::string_view(b.reason)=="GRID_LETHAL";}
  bool reverse_escape(Pose robot)const{return translation(robot,-.40,PHYSICAL);}
  RouteCheck hard_route(Pose robot,const std::vector<Pose>& path)const{return route_hits(robot,path,scan,PHYSICAL);}
  RouteCheck physical_grid_route(Pose robot,const std::vector<Pose>& path)const{return route_hits(robot,path,{},PHYSICAL,true);}
  RouteCheck trial_warning_route(Pose robot,const std::vector<Pose>& path)const{return route_hits(robot,path,novel_scan(),TRIAL_WARNING);}
  RouteCheck novel_hard_route(Pose robot,const std::vector<Pose>& path)const{if(!static_map.valid())return {};return route_hits(robot,path,novel_scan(),PHYSICAL);}
  RouteCheck warning_route(Pose robot,const std::vector<Pose>& path)const{return route_hits(robot,path,novel_scan(),HALF);}
};
}
