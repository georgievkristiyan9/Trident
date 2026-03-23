#pragma once

#include <algorithm>
#include <cmath>
#include <string>

namespace robosub_control
{

/**
 * @brief Generic PID controller with anti-windup and derivative filtering.
 *
 * Usage:
 *   PIDController depth_pid("depth");
 *   depth_pid.setGains(kp, ki, kd);
 *   double u = depth_pid.update(error, dt);
 */
class PIDController
{
public:
  explicit PIDController(const std::string & name = "pid")
  : name_(name), kp_(0), ki_(0), kd_(0),
    integral_(0), prev_error_(0), prev_derivative_(0),
    output_min_(-1.0), output_max_(1.0),
    integral_limit_(10.0), derivative_alpha_(0.2),
    initialized_(false)
  {}

  void setGains(double kp, double ki, double kd)
  {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
  }

  void setOutputLimits(double min, double max)
  {
    output_min_ = min;
    output_max_ = max;
  }

  void setIntegralLimit(double limit) { integral_limit_ = limit; }

  /// @param alpha 0=no filtering (pure derivative), 1=no derivative response
  void setDerivativeFilter(double alpha) { derivative_alpha_ = alpha; }

  void reset()
  {
    integral_    = 0.0;
    prev_error_  = 0.0;
    prev_derivative_ = 0.0;
    initialized_ = false;
  }

  /**
   * @brief Compute PID output.
   * @param error   Setpoint minus measurement
   * @param dt      Time step in seconds
   * @return        Control output, clamped to [output_min_, output_max_]
   */
  double update(double error, double dt)
  {
    if (dt <= 0.0) return 0.0;

    // Proportional
    double p = kp_ * error;

    // Integral with anti-windup clamping
    integral_ += ki_ * error * dt;
    integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);

    // Derivative with low-pass filter (avoids derivative kick on setpoint change)
    double raw_derivative = 0.0;
    if (initialized_) {
      raw_derivative = (error - prev_error_) / dt;
    }
    double filtered_derivative = derivative_alpha_ * prev_derivative_ +
                                 (1.0 - derivative_alpha_) * raw_derivative;
    double d = kd_ * filtered_derivative;

    prev_error_      = error;
    prev_derivative_ = filtered_derivative;
    initialized_     = true;

    double output = p + integral_ + d;
    return std::clamp(output, output_min_, output_max_);
  }

  const std::string & name() const { return name_; }
  double integral()          const { return integral_; }

private:
  std::string name_;
  double kp_, ki_, kd_;
  double integral_;
  double prev_error_;
  double prev_derivative_;
  double output_min_, output_max_;
  double integral_limit_;
  double derivative_alpha_;
  bool initialized_;
};

}  // namespace robosub_control
