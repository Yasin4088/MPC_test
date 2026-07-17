#include "acados_mpc_controller.hpp"

#include <iostream>

namespace cart_pole_controller
{

// ──────────────────────────────────────────────
// acados 控制器入口
// ──────────────────────────────────────────────
AcadosMpcController::AcadosMpcController(const MpcConfig & cfg)
  : cfg_(cfg), fallback_(cfg)
{
  // TODO(acados):
  // 1) 接入 acados 生成 solver 的 create/set/solve/get 接口
  // 2) 将 using_acados_backend_ 置为 true
  using_acados_backend_ = false;
}

// ──────────────────────────────────────────────
// 设置模型
// ──────────────────────────────────────────────
void AcadosMpcController::setModel(const Eigen::Matrix4d & A_c, const Eigen::Vector4d & B_c)
{
  if (using_acados_backend_) {
    // TODO(acados): 将模型/参数传入 acados solver
    (void)A_c;
    (void)B_c;
    return;
  }

  // 当前工程未接入 acados 生成代码时, 使用同一组参数回退到线性 MPC。
  fallback_.setModel(A_c, B_c);
}

// ──────────────────────────────────────────────
// 求解控制量
// ──────────────────────────────────────────────
double AcadosMpcController::solveControl(const Eigen::Vector4d & x0)
{
  if (using_acados_backend_) {
    // TODO(acados): 调用 acados 求解并返回第一步控制量
    (void)x0;
    return 0.0;
  }

  if (!warned_fallback_) {
    std::cout << "[AcadosMpcController] acados backend unavailable, fallback to linear MPC.\n";
    warned_fallback_ = true;
  }

  // 对外保持 acados 风格接口, 内部执行 fallback_ 的第一步滚动时域控制。
  return fallback_.solveControl(x0);
}

}  // namespace cart_pole_controller
