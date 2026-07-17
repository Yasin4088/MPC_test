#pragma once

#include "mpc_controller.hpp"

#include <Eigen/Dense>

namespace cart_pole_controller
{

/**
 * @brief acados 控制器入口（当前实现为可无缝切换接口）。
 *
 * 说明：
 * - 若工程中接入了 acados 生成 solver，可在本类中启用真实 acados 后端；
 * - 当前默认回退到已有 LinearMpcController，保证项目可直接编译运行。
 */
class AcadosMpcController
{
public:
  explicit AcadosMpcController(const MpcConfig & cfg);

  /**
   * @brief 设置控制器内部使用的线性化模型。
   *
   * 当前 fallback 会直接转发给 LinearMpcController;
   * 后续接入 acados 时, 可在这里同步更新 solver 参数。
   */
  void setModel(const Eigen::Matrix4d & A_c, const Eigen::Vector4d & B_c);

  /**
   * @brief 求解当前状态对应的控制力。
   */
  [[nodiscard]] double solveControl(const Eigen::Vector4d & x0);

  /**
   * @brief 返回当前是否正在使用真实 acados 后端。
   */
  [[nodiscard]] bool usingAcadosBackend() const { return using_acados_backend_; }

private:
  MpcConfig cfg_;
  LinearMpcController fallback_;
  bool using_acados_backend_ = false;
  bool warned_fallback_ = false;
};

}  // namespace cart_pole_controller
