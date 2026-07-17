#include "mpc_controller.hpp"

#include <algorithm>
#include <stdexcept>

namespace cart_pole_controller
{

// ──────────────────────────────────────────────
// 构造与参数校验
// ──────────────────────────────────────────────
LinearMpcController::LinearMpcController(const MpcConfig & cfg)
  : cfg_(cfg)
{
  if (cfg_.horizon <= 0 || cfg_.dt <= 0.0 || cfg_.u_min >= cfg_.u_max) {
    throw std::invalid_argument("MpcConfig is invalid.");
  }
  if (cfg_.R <= 0.0) {
    throw std::invalid_argument("MPC weight R must be positive.");
  }
}

// ──────────────────────────────────────────────
// 设置线性模型并预计算预测矩阵
// ──────────────────────────────────────────────
void LinearMpcController::setModel(const Eigen::Matrix4d & A_c, const Eigen::Vector4d & B_c)
{
  // 当前实现使用一阶前向欧拉离散化:
  //   A_d = I + dt * A_c,  B_d = dt * B_c
  // 对本演示的小步长 dt 已足够直观、轻量。
  A_d_ = Eigen::Matrix4d::Identity() + cfg_.dt * A_c;
  B_d_ = cfg_.dt * B_c;
  buildPredictionMatrices();
  model_ready_ = true;
}

// ──────────────────────────────────────────────
// 构造滚动时域预测矩阵
// ──────────────────────────────────────────────
void LinearMpcController::buildPredictionMatrices()
{
  const int nx = 4;
  const int N = cfg_.horizon;

  Sx_.setZero(nx * N, nx);
  Su_.setZero(nx * N, N);

  // 预先计算 A_d 的各阶幂, 后续填充 Sx/Su 时复用。
  std::vector<Eigen::Matrix4d> Apow(N + 1, Eigen::Matrix4d::Identity());
  for (int k = 1; k <= N; ++k) {
    Apow[k] = A_d_ * Apow[k - 1];
  }

  // 预测展开:
  //   x1 = A x0 + B u0
  //   x2 = A^2 x0 + A B u0 + B u1
  //   ...
  // 将所有未来状态堆叠后得到 X = Sx*x0 + Su*U。
  for (int k = 0; k < N; ++k) {
    Sx_.block(nx * k, 0, nx, nx) = Apow[k + 1];
    for (int j = 0; j <= k; ++j) {
      const Eigen::Vector4d term = Apow[k - j] * B_d_;
      Su_.block(nx * k, j, nx, 1) = term;
    }
  }

  // Q_bar/R_bar 是把单步代价扩展到 N 步预测时域后的块对角矩阵。
  Q_bar_.setZero(nx * N, nx * N);
  for (int k = 0; k < N - 1; ++k) {
    Q_bar_.block(nx * k, nx * k, nx, nx) = cfg_.Q;
  }
  Q_bar_.block(nx * (N - 1), nx * (N - 1), nx, nx) = cfg_.Qf;

  R_bar_ = cfg_.R * Eigen::MatrixXd::Identity(N, N);
}

// ──────────────────────────────────────────────
// 控制输入限幅
// ──────────────────────────────────────────────
Eigen::VectorXd LinearMpcController::clipInput(const Eigen::VectorXd & u) const
{
  Eigen::VectorXd clipped = u;
  for (int i = 0; i < clipped.size(); ++i) {
    clipped(i) = std::clamp(clipped(i), cfg_.u_min, cfg_.u_max);
  }
  return clipped;
}

// ──────────────────────────────────────────────
// 求解当前状态下的第一步控制量
// ──────────────────────────────────────────────
double LinearMpcController::solveControl(const Eigen::Vector4d & x0)
{
  if (!model_ready_) {
    throw std::runtime_error("MPC model is not set.");
  }

  // 将 X = Sx*x0 + Su*U 代入二次型代价函数, 得到:
  //   min_U  1/2 U^T H U + g^T U
  // 本实现省略常数项, 只需要 H 和 g 即可求最优控制序列。
  const Eigen::VectorXd x_stack = Sx_ * x0;
  const Eigen::MatrixXd H = 2.0 * (Su_.transpose() * Q_bar_ * Su_ + R_bar_);
  const Eigen::VectorXd g = 2.0 * Su_.transpose() * Q_bar_ * x_stack;

  Eigen::VectorXd u = Eigen::VectorXd::Zero(cfg_.horizon);

  // 用最大特征值估计梯度下降步长, 保证迭代足够稳定。
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(H);
  const double eig_max = es.eigenvalues().maxCoeff();
  const double alpha = 1.0 / std::max(eig_max, 1e-6);

  // 投影梯度法:
  //   U <- clip(U - alpha * grad)
  // clip 操作等价于把控制序列投影回力限幅约束。
  for (int iter = 0; iter < cfg_.max_solver_iters; ++iter) {
    const Eigen::VectorXd grad = H * u + g;
    u = clipInput(u - alpha * grad);
  }

  // 滚动时域控制只执行第一步, 下一帧重新测量状态后再求解。
  return std::clamp(u(0), cfg_.u_min, cfg_.u_max);
}

}  // namespace cart_pole_controller
