# MPC-test
北航Transistor战队2026考核题

第一问与第二问的学习笔记见`./assets/学习笔记`。
第三问生成的可执行文件为`./bin/opencv_mpc_cart_pole_demo`,直接终端输入运行即可。

相关目录结构为：

```text
MPC_test/
├── CMakeLists.txt                 # CMake 构建配置
├── README.md                     
├── config/                        
│   ├── cart_pole_mpc.yaml         # MPC 控制器参数
│   └── cart_pole_pid.yaml         # PID 控制器参数
├── include/                       
│   ├── mpc_cart_pole/             # MPC / acados MPC 控制器头文件
│   │   ├── acados_mpc_controller.hpp
│   │   └── mpc_controller.hpp
│   └── pid_cart_pole/             # 倒立摆模型、PID 与配置加载头文件
│       ├── pid_cart_pole.hpp
│       ├── pid_config_loader.hpp
│       └── pid_controller.hpp
├── src/                           
│   ├── mpc_cart_pole/             # MPC 控制器与 OpenCV 可视化演示
│   │   ├── acados_mpc_controller.cpp
│   │   ├── mpc_controller.cpp
│   │   └── opencv_mpc_cart_pole_demo.cpp
│   └── pid_cart_pole/             # PID 控制器、模型与 OpenCV 可视化演示
│       ├── opencv_pid_cart_pole_demo.cpp
│       ├── pid_cart_pole.cpp
│       ├── pid_config_loader.cpp
│       └── pid_controller.cpp
├── assets/                        
│   ├── images/                    # 笔记配图
│   ├── 学习笔记/                   # PID、LQR、MPC、acados 学习笔记
│   └── 推导过程/                   # 倒立摆动力学推导
└── bin/                           # 编译生成的可执行文件
```