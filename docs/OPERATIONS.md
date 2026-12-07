# 导航、标定和自主巡检

导航脚本使用 Linux、ROS 2 Foxy 及 colcon。从仓库根目录运行 `bash scripts/install_release_dependencies.sh --dry-run` 查看依赖，配置好系统后按首页顺序构建。`integrations/ros2_bridge` 对接 STM32 底盘。更换硬件时先核对旋转中心、雷达安装角度、车身边界、里程计、速度方向和速度映射。

**已有地图。** 设置 `WHEELED_MAP_PATH` 为自己场地 PCD 的绝对路径，`WHEELED_CONFIG` 指向自己的底盘配置。从 `bash scripts/start_wheeled_astar2d_navigation.sh --dry-run` 检查点云和初始位姿，再选择目标确认规划。静态模式中实时扫描用于定位。动态 Hybrid 入口 `scripts/start_wheeled_hybrid_navigation.sh` 配合在线障碍信息重新规划。

**未知场地。** `src/navigation/wheeled_survey/config/task1_survey.yaml` 给出一个虚构的 12 × 8 米矩形。设置实际边界、底盘起点、车头朝向和确认平整的起步区域半径，调整扫描环间距。`scripts/start_wheeled_survey.sh --check-config` 校验参数，`--dry-run` 用传感器观察路线。巡检节点根据当前可观测支撑面选可达的前沿。凸起、下陷、过陡坡面和未知区分别处理。覆盖率是观测统计，无法继续推进时可返回 `PARTIAL_NO_FRONTIER`。通过 `/survey/status` 查看状态，用 `/survey/save` 保存本场 PCD。

**几何与外参。** 仓库里的安装位置为合成示例。用实际安装数据配置 `sensor_offset_x/y`、安装高度和雷达旋转，车体系为 X 前、Y 左、Z 上。相机内参、相机到底盘外参和 FAST-Calib 标定板尺寸均需匹配当前设备。可选自体表面掩膜必须来自本车；配置模板的独立设备掩膜路径为空。局部跟踪的 `paths/` 文件是 `path_generator.m` 生成的运动基元查找表。
