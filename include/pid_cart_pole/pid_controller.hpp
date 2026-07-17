#pragma once

namespace cart_pole_controller
{

class PidController
{
public:
  PidController(double Kp, double Ki, double Kd, double dt,
                double out_min, double out_max, double int_max);

  double step(double reference, double measurement);
  void reset();

private:
  double Kp_;
  double Ki_;
  double Kd_;
  double dt_;

  double out_min_;
  double out_max_;
  double int_max_;

  double integral_ = 0.0;
  double prev_error_ = 0.0;
  bool first_ = true;
};

}  // namespace cart_pole_controller
