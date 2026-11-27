# SchurVINS 在 RK3576 上的离线双目惯性 VIO

## 1.1 概述

在 RK3576（Ubuntu 22.04 LTS，ARM64／`aarch64`）上，从离线 RAW 序列读取双目鱼眼图像和 IMU 数据，导出 TUM 格式轨迹。以下命令在 `SchurVINS` 仓库根目录执行。安装系统依赖需要 `sudo` 权限，构建使用 CMake，无需 ROS。[构建定义](CMakeLists.txt)

## 1.2 安装依赖

### 1.2.1 系统依赖

```bash
# 更新 APT 软件包索引
sudo apt update
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 无 | 不适用 | 输入为已配置的 APT 软件源，输出为本地软件包索引 | 依赖系统的软件源配置 |

```bash
# 安装编译工具、Git 和 C++ 开发库
sudo apt install \
  build-essential \
  cmake \
  git \
  libeigen3-dev \
  libopencv-dev \
  libboost-all-dev \
  libyaml-cpp-dev \
  libgoogle-glog-dev \
  libgflags-dev
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 位置参数 `<软件包>...` | 指定要安装的软件包 | 输入值 | 无默认包名，支持已配置软件源中的包名 |

### 1.2.2 第三方源码

若依赖目录尚未准备好，先创建 `thirdparty/`，再执行缺少的依赖所对应的克隆命令。[源码位置](CMakeLists.txt) [依赖仓库](dependencies.yaml)

```bash
# 创建第三方依赖目录
mkdir \
  -p \
  thirdparty
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-p`、`--parents` | 按需创建父目录并允许目标目录已存在 | 行为控制项 | 默认关闭 |
| 位置参数 `<目录>` | 指定要创建的目录 | 输出目录 | 必填，无默认值 |

```bash
# 获取 minkindr 源码
git clone \
  --depth 1 \
  https://github.com/ethz-asl/minkindr.git \
  thirdparty/minkindr
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--depth <深度>` | 限制获取的提交历史深度 | 输入值 | 默认完整克隆，支持正整数 |
| 位置参数 `<仓库>` | 指定源码仓库 | 输入值 | 必填，无默认值 |
| 位置参数 `<目录>` | 指定克隆目标目录 | 输出目录 | 省略时由仓库名推导，本项目要求使用上面指定的路径 |

```bash
# 获取 fast_neon 源码
git clone \
  --depth 1 \
  https://github.com/uzh-rpg/fast_neon.git \
  thirdparty/fast_neon
```

## 1.3 构建离线程序

```bash
# 生成 Release 构建文件
cmake \
  -S . \
  -B build \
  -DCMAKE_BUILD_TYPE=Release
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-S <目录>` | 指定含有顶层 `CMakeLists.txt` 的源码目录 | 输入目录 | 此处为当前仓库根目录 `.` |
| `-B <目录>` | 指定生成构建文件的目录 | 输出目录 | 此处指定为 `build` |
| `-D CMAKE_BUILD_TYPE=<类型>` | 设置单配置生成器的构建类型 | 输入值 | 本项目在未设置或为空时使用 `Release` |

```bash
# 并行编译离线程序
cmake --build \
  build \
  -j 2
```

构建完成后，可执行文件为 `./build/schurvins_raw_runner` 和 `./build/schurvins_raw_batch_runner`。[构建目标](CMakeLists.txt)

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 位置参数 `<构建目录>` | 指定上一步生成的构建目录 | 输入兼输出目录 | 必填，无默认值 |
| `-j <任务数>`、`--parallel <任务数>` | 限制并行构建任务数 | 行为控制项 | 省略时由环境变量 `CMAKE_BUILD_PARALLEL_LEVEL` 或构建工具决定。板端示例使用 `2` |

## 1.4 回放 RAW 并导出 TUM 轨迹

RAW 序列目录须包含 `images/`。下列两个带表头的逗号分隔文件优先从 `aligned/` 成对读取，也可以一起放在序列根目录。[RAW 读取代码](schurvins_app/src/raw_dataset.cpp)

- `image_timestamps.txt` 需要 `image_file` 和 `cam_time_ns`。图像路径相对 `images/`。每张图横向拼接，左半为 `cam0`，右半为 `cam1`。若标定中的单目分辨率为 `W×H`，输入图像须为 `2W×H`。
- `imu.csv` 需要 `time_ns`、`gyro_x_rad_s`、`gyro_y_rad_s`、`gyro_z_rad_s`、`acc_x_m_s2`、`acc_y_m_s2`、`acc_z_m_s2`。角速度为 rad/s，加速度为 m/s²。

两份文件的时间戳分别使用严格递增的非负整数纳秒。应用 IMU 时间偏移后，相机与 IMU 须有可用的时间交集，回放所需的相邻 IMU 样本间隔须小于 0.5 秒。[回放代码](schurvins_app/src/raw_replay.cpp) [IMU 间隔上限](svo/include/svo/schur_vins.h)

标定 YAML 须匹配采集设备。每个相机都要提供以下 `cam0`／`cam1` 字段，IMU 要提供偏置以及根级噪声参数。[标定读取代码](schurvins_app/src/calibration_loader.cpp) [标定默认值](schurvins_app/include/schurvins_app/calibration_loader.hpp)

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `cam0.distortion_model`、`cam1.distortion_model` | 畸变模型 | 输入值 | 必填，仅支持 `fisheye` |
| `cam0.intrinsics`、`cam1.intrinsics` | 单目内参 | 输入值 | 必填，四项 `[fx, fy, cx, cy]`，焦距为正 |
| `cam0.distortion_coeffs`、`cam1.distortion_coeffs` | 鱼眼畸变系数 | 输入值 | 必填，四项 `[k1, k2, k3, k4]` |
| `cam0.resolution`、`cam1.resolution` | 单目原始分辨率 | 输入值 | 必填，`[宽, 高]` 为正偶数，两目尺寸一致 |
| `cam0.T_cam_imu`、`cam1.T_cam_imu` | IMU 到对应相机的变换 | 输入值 | 必填，4×4 刚体变换矩阵，平移以毫米填写 |
| `imu.accelerometer_bias` | 加速度计偏置 | 输入值 | 必填，三个分量，单位 m/s² |
| `imu.gyroscope_bias` | 陀螺仪偏置 | 输入值 | 必填，三个分量，单位 °/s |
| `accelerometer_noise_density`、`gyroscope_noise_density` | 加速度计和陀螺仪噪声密度 | 输入值 | 必填，均为有限正数 |
| `accelerometer_random_walk`、`gyroscope_random_walk` | 加速度计和陀螺仪偏置随机游走 | 输入值 | 必填，均为有限正数 |
| `update_rate` | IMU 采样率 | 输入值 | 默认 `200` Hz，支持有限正数 |
| `ROS.ImuTimeOffsetSec` | 加到 IMU 时间戳上的偏移量 | 输入值 | 默认 `0` 秒，支持 `[-10, 10]` 秒，算法配置中若设置 `imu_time_offset_sec` 则以其为准 |

执行前，将示例中的 `/path/to/raw_sequence` 和 `/path/to/calib.yaml` 换成实际路径。路径参数支持绝对路径、相对路径和 `~/`。

```bash
# 回放离线双目图像和 IMU 数据，将 TUM 轨迹写入 output
./build/schurvins_raw_runner \
  --in_raw /path/to/raw_sequence \
  --calibration /path/to/calib.yaml \
  --config ./schurvins_app/config/schurvins_stereo_fisheye.yaml \
  --outdir ./output
```

成功时，终端的 `[Output] TUM trajectory:` 后会显示生成文件的路径。文件无表头，每行是 `timestamp tx ty tz qx qy qz qw`。时间戳取原始相机时间，换算成秒并保留九位小数。平移单位是米，位姿为 IMU 在世界坐标系中的位姿 `T_world_imu`。[运行入口](schurvins_app/src/main.cpp) [轨迹写入代码](schurvins_app/src/trajectory_writer.cpp)

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--in_raw <目录>` | 指定 RAW 序列 | 输入目录 | 必填，无默认值 |
| `--calibration <文件>` | 指定双目相机和 IMU 的标定 YAML | 输入文件 | 必填，无默认值 |
| `--config <文件>` | 指定算法 YAML | 输入文件 | 必填，无默认值。示例使用[半分辨率配置](schurvins_app/config/schurvins_stereo_fisheye.yaml)，保留原始分辨率时可改用[全分辨率配置](schurvins_app/config/schurvins_stereo_fisheye_high_accuracy.yaml) |
| `--outdir <目录>` | 指定轨迹目录 | 输出目录 | 省略或传入空值时使用 `./output/<序列名>_schurvins_<YYYYMMDD_HHMMSS>/`。两种方式均在输出目录内生成 `<序列名>_schurvins_<YYYYMMDD_HHMMSS>.txt`，同名时在扩展名前追加 `_1`、`_2` 等后缀 |
| `-h`、`--help` | 显示命令行帮助并退出 | 行为控制项 | 默认关闭 |

## 1.5 用多个配置回放同一 RAW 序列

```bash
# 对配置目录中的每个 YAML 回放一次，并保存轨迹和日志
./build/schurvins_raw_batch_runner \
  --in_raw /path/to/raw_sequence \
  --calibration /path/to/calib.yaml \
  --config_dir ./schurvins_app/config \
  --outdir ./output
```

使用 `--config_dir <目录>` 指定算法配置目录。程序按文件名顺序回放目录顶层的 `.yaml` 和 `.yml` 文件，扩展名不区分大小写。`--outdir` 省略或为空时使用 `./output`。

两类输出共用基名。序列名取 RAW 目录名，配置名去掉扩展名，时间戳取批次启动时的本地时间。重名时同时在两个文件的扩展名前追加 `_1`、`_2` 等后缀。

```text
<outdir>/tum/<序列名>_<配置名>_<YYYYMMDD_HHMMSS>.txt
<outdir>/log/<序列名>_<配置名>_<YYYYMMDD_HHMMSS>.log
```

每个配置的标准输出和标准错误写入对应的日志，程序确认日志写入成功后发布 TUM 轨迹。每次成功后，终端打印 `vio_average_fps` 和 `e2e_average_fps`，两项分别用处理帧数除以 VIO 计算耗时和截至轨迹数据同步完成的耗时。终端写入失败时仍可从日志读取这些统计。

启用 `trace_statistics` 时，每次回放在 `trace_dir`（默认为 `/tmp`）下创建独立目录。该轮日志会记录 `trace_frontend.csv` 的路径。

单项失败时保留日志并继续回放。批次结束汇报成功和失败数量，有失败时退出码为 `1`。按 `Ctrl+C` 或向批次发送 `SIGTERM` 会终止当前回放，清理临时轨迹，并分别以 `130` 或 `143` 退出。已发布的轨迹与日志可供查看。
