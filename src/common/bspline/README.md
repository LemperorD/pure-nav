# 公共 B 样条优化库

`pure_nav_bspline` 提供二维曲线拟合、采样、曲率查询与平滑优化，位于 common 层，
仅依赖 Eigen3，不依赖导航工厂、规划器、控制器或 YAML。各模块按需链接：

```cmake
target_link_libraries(your_module PRIVATE pure_nav_bspline)
```

```cpp
#include "bspline_optimizer/bspline_optimizer.hpp"

bspline_optimizer::BSplineOptimizer optimizer;
if (optimizer.fit(points)) { // std::vector<std::pair<double, double>>
    auto result = optimizer.optimize(100);
    // result.smoothed_path
}
```

公共头文件、命名空间和库名保持不变。每个调用方持有自己的优化器实例。
可选代价地图和 ESDF 通过 `state()` 注入，指针所指数据必须覆盖调用期间；
`fit()` 会重置状态，因此应在拟合成功后注入。使用代价地图时路径坐标以格元为单位，
世界坐标转换及最终碰撞检查由调用方负责。

独立构建与运行现有算法测试（需要 Eigen3 和 GTest）：

```sh
cmake -S src/common/bspline -B build-bspline
cmake --build build-bspline -j4
ctest --test-dir build-bspline --output-on-failure
```

仅使用库时可设置 `-DPURE_NAV_BUILD_TESTS=OFF`，无需 GTest。
