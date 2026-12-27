# FAST-LIVO（fast_livo）编译说明

来源：gitee 镜像 `evo-matrix_robotics/fastlivo2`（核心 fast_livo）+ `codepool_admin/FAST-LIVO2-RTK-ROS2` 的 thirdparty/vikit_common + vikit_ros。

依赖（已装）：
- PCL / Eigen / OpenCV / Ceres / yaml-cpp（系统）
- cv_bridge / pcl_ros / image_transport / tf2（ros-humble）
- livox_ros_driver2（pb2025_nvwa_ws）
- Sophus：源码装到 ~/sophus_install（新版模板化 Sophus，无 sudo）

关键改动（把旧版非模板 Sophus a621ff API 迁到新版模板 Sophus）：
1. `#include <sophus/se3.h>` → `<sophus/se3.hpp>`（同理 so3）
2. `Sophus::SE3` → `Sophus::SE3d`、`Sophus::SO3` → `Sophus::SO3d`
3. `.rotation_matrix()` → `.rotationMatrix()`
4. 删除 `using namespace Sophus;`（模板化后会导致命名空间泄漏/重定义）

编译命令：
```bash
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash
export CMAKE_PREFIX_PATH=$HOME/sophus_install:$CMAKE_PREFIX_PATH
cd /data/workspace/fastlivo_ws
colcon build --symlink-install --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_STANDARD_REQUIRED=ON
```

运行（仿真闭环）：
```bash
/data/workspace/meic_sim/physim/scripts/run_fastlivo.sh
```
