#pragma once

#include <Eigen/Dense>
#include <vector>

namespace cart_pole_controller
{

/**
 * @brief MPC 参数集合。
 *
 * 状态顺序与动力学模型一致:
 *   x = [y, theta, y_dot, theta_dot]^T
 *
 * 代价函数形式:
 *   J = Σ(x_k^T Q x_k + u_k^T R u_k) + x_N^T Qf x_N
 *
 * 其中 Q/Qf 越大, 对应状态越希望快速压回 0;
 * R 越大, 控制输入越平滑但响应会更保守。
 */
struct MpcConfig
{
  int horizon = 30;
  double dt = 0.02;
  double u_min = -120.0;
  double u_max = 120.0;
  int max_solver_iters = 120;

  Eigen::Matrix4d Q = (Eigen::Vector4d() << 8.0, 200.0, 2.0, 20.0).finished().asDiagonal();
  Eigen::Matrix4d Qf = (Eigen::Vector4d() << 10.0, 300.0, 4.0, 30.0).finished().asDiagonal();
  double R = 0.2;
};

class LinearMpcController
{
public:
  explicit LinearMpcController(const MpcConfig & cfg);

  /**
   * @brief 设置连续线性模型, 并离散化为 x[k+1] = A_d x[k] + B_d u[k]。
   */
  void setModel(const Eigen::Matrix4d & A_c, const Eigen::Vector4d & B_c);

  /**
   * @brief 根据当前状态求解第一步控制量。
   *
   * MPC 每次只执行预测序列的第一个 u[0], 下一帧会重新测量状态并再次求解。
   */
  [[nodiscard]] double solveControl(const Eigen::Vector4d & x0);

private:
  // 构造有限时域预测矩阵:
  //   X = Sx * x0 + Su * U
  // 其中 X 堆叠未来 N 步状态, U 堆叠未来 N 步控制输入。
  void buildPredictionMatrices();

  // 将控制序列投影回允许力范围 [u_min, u_max]。
  [[nodiscard]] Eigen::VectorXd clipInput(const Eigen::VectorXd & u) const;

  MpcConfig cfg_;
  bool model_ready_ = false;

  Eigen::Matrix4d A_d_ = Eigen::Matrix4d::Identity();
  Eigen::Vector4d B_d_ = Eigen::Vector4d::Zero();

  Eigen::MatrixXd Sx_;
  Eigen::MatrixXd Su_;
  Eigen::MatrixXd Q_bar_;
  Eigen::MatrixXd R_bar_;
};

}  // namespace cart_pole_controller
