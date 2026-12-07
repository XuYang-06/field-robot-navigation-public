# 第三方源码与版本说明

发行包保留各第三方源码目录中的许可证和版权声明。项目内包的来源及许可证还可从各 `package.xml` 和源码文件头核对；整个工程包含多种许可证，未重新赋予统一的 MIT 许可证。

| 组件 | 发行路径 | 固定来源 / 版本 | 许可证文件 |
| --- | --- | --- | --- |
| Livox SDK2 | `third_party/Livox-SDK2` | 项目当前保留的 SDK2 源码 | `LICENSE.txt` 及 `3rdparty` 子目录 |
| Livox ROS Driver2 | `src/drivers/livox_ros_driver2` | 项目当前 ROS2 适配版 | `LICENSE.txt` |
| TEASER++ | `third_party/teaserpp` | MIT-SPARK/TEASER-plusplus `52a9c52ee7d4c838c5e8a75458c33178be5bfb70` | `LICENSE` |
| PMC | `third_party/teaserpp_deps/pmc` | jingnanshi/pmc `a2dfd612a501bca83c47206255dbbff619481f97` | `LICENSE.md`，GPL-3.0-or-later |
| tinyply | `third_party/teaserpp_deps/tinyply` | ddiakopoulos/tinyply `4495bb5757346f60f9910b8fcf848c878a8d54aa` | `source/tinyply.h` 内公共领域声明及备用许可 |
| Spectra | `third_party/teaserpp_deps/spectra` | jingnanshi/spectra `5c4fb1de050847988faaaaa50f60e7d3d5f16143` | `LICENSE`，MPL-2.0 |
| CycloneDDS | `third_party/cyclonedds` | eclipse-cyclonedds/cyclonedds `9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd`，0.10.2 | `LICENSE` / `NOTICE.md`，EPL-2.0 或 EDL-1.0 |
| NDT-OMP | `src/third_party/ndt_omp` | 项目 ROS2 移植版 | `LICENSE`，BSD 2-Clause |
| Point-LIO / IKFoM | `src/mapping/point_lio_unilidar` | 项目 MID-360 适配版 | 包目录 `LICENSE`、`include/IKFoM/LICENSE` |
| FAR Planner | `src/navigation/far_planner` | 项目 ROS2 移植及当前导航改进 | `package.xml` 声明 BSD，保留源码版权信息 |

TEASER++ 的三个 FetchContent 依赖随包附带；构建时从项目内目录读取，避免不同日期下载到不同 PMC/tinyply 源码。每个附带组件的 `UPSTREAM_REVISION` 记录上游版本。系统 ROS、PCL、Eigen、OpenCV、Qt、Python 与 apt 软件包由新机器安装，不在本包内复制二进制。
