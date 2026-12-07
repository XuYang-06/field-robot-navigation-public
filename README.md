# Field Robot Navigation · 移动机器人导航与场地巡检

给定场地 PCD 和初始位姿，机器人如何定位并驶向目标？如果还没有地图，机器人如何边走边观察可通行地面？本库提供这两条 ROS 2 工作流。参考实现使用 MID-360、轮式差速底盘和 Jetson，建图、地图匹配、规划与底盘协议分属不同的包。

## 按任务找源码

| 工作 | 数据如何流动 | 实现 |
|---|---|---|
| 估计运动并建图 | 雷达点云、IMU → 激光惯性里程计与配准点云 → PCD | [建图](src/mapping)、[在线地图记录](src/localization/online_mapping_navigation) |
| 在已有地图中定位 | 初始位姿和现场扫描 → PCD 配准 → 全局位姿、定位就绪状态 | [定位](src/localization)、[初始位姿参考点说明](src/localization/ndt_initial_localizer) |
| 选择和跟踪路线 | 地图、障碍、当前位姿和目标 → 路径 → 速度请求。二维 A* 支持差速车在拐角原地转向，另有 Hybrid A* 和 FAR 入口 | [轮式规划与跟踪](src/navigation/wheeled_hybrid_nav)、[FAR](src/navigation/far_planner) |
| 自主测绘 | 根据场地边界生成由外到内的矩形环，在已观测的支撑面上选择可达目标，记录地图、覆盖率及未访问区域 | [巡检节点和参数](src/navigation/wheeled_survey)、[工作流程](docs/OPERATIONS.md) |
| 判断地面能否通行 | 地面高度与支撑范围 → 地面、凸起、下陷或未知。坑洞判定依赖实际观测，缺少回波的区域保留为未知 | [地形证据](src/navigation/wheeled_nav/wheeled_nav/terrain_evidence.py)、[坑洞与坡面](docs/OPERATIONS.md) |
| 接入设备 | 雷达和相机驱动发布 ROS 数据，底盘适配器转换速度指令 | [传感器驱动](src/drivers)、[轮式底盘配置](src/navigation/wheeled_nav/config)、[串口桥](integrations/ros2_bridge) |

**选运行模式。** 固定场地已有 PCD、底盘支持原地转向时，可从静态二维 A* 开始。该入口用实时雷达定位，规划障碍来自静态图，临时放入的物体不会写进该障碍层。需要在线融合障碍时使用动态导航入口。新场地没有 PCD 时，回字巡检从配置的底盘初始位姿开始累积地形。算法对照与限制见[二维 A*](src/navigation/wheeled_hybrid_nav)、[Hybrid A*](src/navigation/wheeled_hybrid_nav) 和[自主巡检](docs/OPERATIONS.md)。

## 在电脑上运行巡检核心测试

在仓库根目录、已安装 NumPy、SciPy 和 PyYAML 的 Python 环境中执行。测试用合成地形检查矩形环、坑洼、缺失回波和覆盖统计，不需要 ROS 或硬件。

```bash
PYTHONPATH=src/navigation/wheeled_nav python3 -m unittest discover \
  -s src/navigation/wheeled_survey/test -p test_survey_core.py
```

## 在机器人上运行

导航构建脚本使用 Linux、ROS 2 Foxy 与 colcon，部分轮式覆盖层使用 ARM64 系统路径。先按[部署手册](docs/OPERATIONS.md)准备依赖。地图文件和设备参数由现场提供。以下从仓库根目录运行，按照依赖顺序构建轮式工作区。

```bash
export GO2_INSTALL_BASE="$PWD/install_wheeled"
export GO2_BUILD_BASE="$PWD/build_wheeled"
export GO2_LOG_BASE="$PWD/log_wheeled"
bash scripts/build_workspace.sh
bash scripts/build_wheeled_hybrid.sh
bash scripts/build_wheeled_astar2d.sh
bash scripts/build_wheeled_survey.sh
```

- **已有地图**。将 `WHEELED_MAP_PATH` 设为现场 PCD 的绝对路径，将 `WHEELED_CONFIG` 指向实测轮式参数。运行 `bash scripts/start_wheeled_astar2d_navigation.sh --dry-run`，在 RViz 设置底盘中心、朝向和目标，检查定位与路径。动态 Hybrid 入口为 `scripts/start_wheeled_hybrid_navigation.sh`。
- **新场地测绘**。复制[巡检配置](src/navigation/wheeled_survey/config/task1_survey.yaml)，填写 `arena.bounds`、`start_body_xyyaw`、`start_support_radius` 和环间距，将 `WHEELED_SURVEY_CONFIG` 指向该副本。运行 `bash scripts/start_wheeled_survey.sh --check-config` 核对配置，再用 `--dry-run` 接入传感器观察。上车后使用同一入口的 `--motion` 进行自主测绘。
- **保存与诊断**。巡检期间可观察 `/survey/status` 并调用 `/survey/save`。覆盖不足且没有可达前沿会报告 `PARTIAL_NO_FRONTIER`。定位、轮式控制和地图保存的详细步骤见[巡检运行手册](docs/OPERATIONS.md)与[轮式配置说明](docs/OPERATIONS.md)。

[相机与雷达标定](calibration/fast_calib)给出 FAST-Calib 流程。换底盘后需测量雷达相对旋转中心的安装位姿、车体外廓、速度映射与串口或总线接口。已有硬件参数属于对应参考车。[系统集成与配置模板](https://github.com/XuYang-06/field-robotics-stack-public)提供跨模块配置入口。[第三方组件说明](THIRD_PARTY_NOTICES_CN.md)列出上游来源。
