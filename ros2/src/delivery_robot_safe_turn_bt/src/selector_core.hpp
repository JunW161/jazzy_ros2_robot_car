#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

// Pure, unit-testable geometry. Not a motion command or collision safety layer.
namespace delivery_safe_turn {
struct Point {double x;double y;};
inline double norm(double a) {return std::atan2(std::sin(a), std::cos(a));}
inline bool clear_sweep(const std::vector<Point>& pts,double angle,double extent=0.17) {
  if (!std::isfinite(angle) || std::abs(angle)>3.2) return false;
  const int n=std::max(2,static_cast<int>(std::ceil(std::abs(angle)/0.035)));
  for (int i=0;i<=n;i++) {
    const double a=angle*static_cast<double>(i)/n,c=std::cos(a),s=std::sin(a);
    for (const auto &p:pts) {
      if (!std::isfinite(p.x)||!std::isfinite(p.y)) return false;
      const double x=c*p.x+s*p.y, y=-s*p.x+c*p.y;
      if (std::abs(x)<extent && std::abs(y)<extent) return false;
    }
  }
  return true;
}
inline double forward_cost(const std::vector<Point>&pts,double angle) {
  const double c=std::cos(angle),s=std::sin(angle);
  double sum=0.0;
  for (const auto&p:pts) {
    const double x=c*p.x+s*p.y, y=-s*p.x+c*p.y;
    if (x>0.0 && x<1.0 && std::abs(y)<0.45) sum+=1.0/(0.25+std::hypot(x,y));
  }
  return sum;
}
// Return signed angle. A large obstructed preferred rotation is replaced by a
// small safe opposite-side escape turn, followed by GLOBAL replanning. 0 means
// no safe scan-swept arc exists (failure, never force motion).
inline double choose(double goal_angle,const std::vector<Point>& pts) {
  if (pts.size()<3 || !std::isfinite(goal_angle)) return 0.0;
  const double shortest=norm(goal_angle);
  if (std::abs(shortest)<0.30) {
    constexpr double probe=0.72;
    const bool l=clear_sweep(pts,probe),r=clear_sweep(pts,-probe);
    if (!l && !r) return 0.0;
    if (l && r) return forward_cost(pts,probe)<=forward_cost(pts,-probe)?probe:-probe;
    return l?probe:-probe;
  }
  // Shortest angular distance to the next waypoint / destination.
  if (clear_sweep(pts,shortest)) return shortest;
  // Opposite-direction partial turn: do NOT attempt an unbounded >180 deg turn
  // when this recovery's purpose is to open a new path for SmacPlanner2D.
  const double alternative=std::copysign(0.85,-shortest);
  if (clear_sweep(pts,alternative)) return alternative;
  return 0.0;
}

// Startup-only heading alignment: only turn for LARGE goal bearing errors.
// Keep recovery choose() unchanged; a near-goal recovery can still probe arcs.
inline double choose_startup(double goal_angle,const std::vector<Point>&pts) {
  if(pts.size()<3 || !std::isfinite(goal_angle))return 0.0;
  const double shortest=norm(goal_angle);
  if(std::abs(shortest)<1.05)return 0.0;
  if(clear_sweep(pts,shortest))return shortest;
  // A short opposite turn can open a safer corridor. Never auto-command
  // a blind >180-degree spin; Nav2 Spin and Collision Monitor still check.
  const double alternative=std::copysign(0.65,-shortest);
  return clear_sweep(pts,alternative)?alternative:0.0;
}
} // namespace delivery_safe_turn
