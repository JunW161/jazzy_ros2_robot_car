#pragma once
// Host-testable, optional static-friction feedforward for low-speed wheel commands.
// Returned value is PWM MAGNITUDE; upstream motor drive applies signed direction.
#include <cmath>
namespace LowSpeedFF {
inline float compute(float rpmMagnitude,float stopRpm,float firstKnotRpm,
                     float pwmAtFirstKnot,float measuredBreakawayPwm,float pwmMax) {
  if (!std::isfinite(rpmMagnitude)||!std::isfinite(stopRpm)||
      !std::isfinite(firstKnotRpm)||!std::isfinite(pwmAtFirstKnot)||
      !std::isfinite(measuredBreakawayPwm)||!std::isfinite(pwmMax)||
      stopRpm<0.0f||firstKnotRpm<=stopRpm||pwmMax<=0.0f) return 0.0f;
  if (rpmMagnitude<stopRpm) return 0.0f;
  if (pwmAtFirstKnot<0.0f||pwmAtFirstKnot>pwmMax) return 0.0f;
  const float ratio=std::fmin(1.0f,std::fmax(0.0f,rpmMagnitude/firstKnotRpm));
  // Missing / unvalidated calibration is a NO-OP: exact old linear FF.
  if (measuredBreakawayPwm<=0.0f||
      measuredBreakawayPwm>=pwmAtFirstKnot||
      measuredBreakawayPwm>pwmMax)
    return pwmAtFirstKnot*ratio;
  const float duty=measuredBreakawayPwm*(1.0f-ratio)+pwmAtFirstKnot*ratio;
  return std::fmin(pwmMax,std::fmax(0.0f,duty));
}
}  // namespace LowSpeedFF
