# 全向 MPC 核心

`mpc.hpp` 为可独立测试的求解器；产品装配与地形防护见
`../../nav_common/controller/factory.cpp`，参数见
`../../nav_common/controller/backends/mpc/config.yaml`。

目标函数：

```
sum_k ||x[k+1]-xref[k]||²_Q
    + R ||u[k]-uref[k]||² + S ||u[k]-u[k-1]||²
```

末步状态权重乘 terminal_weight；x[k+1]=x[k]+step_s*u[k]。
限制 `hypot(vx,vy)<=max_speed` 和 `abs(wz)<=max_yaw_rate`。
世界系输入在产品中旋转为车体系输出。`u[-1]` 是上周期优化首输入。
固定迭代数控制运算上限；`Solution.residual` 为投影步变化量，不是 KKT 残差。
`mpc_tracking` 检验闭环收敛、速度限制、重置及非法输入；
`motion_factories` 检验实际工厂和控制消息合同。
