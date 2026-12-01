# 手眼标定算法实现

程序把同一时刻的棋盘格图像和机器人末端位姿配成一组。它先从每张有效图像求出棋盘格到相机的变换，再调用 OpenCV 的 Shah 方法求手眼矩阵。开启非线性优化时，Ceres 用同名棋盘角点在固定坐标系中的重合程度细化矩阵。内参、每帧棋盘格位姿和手眼矩阵在不同阶段计算。

## 1. 代码入口

| 入口 | 实现 |
| --- | --- |
| 桌面端 | [CalibrationSession.cs](desktop/CalibrationSession.cs#L79) 自然排序图像文件名，按位姿文件有效行顺序逐一配对，通过 UTF-8 标准输入调用 [CalibrationRunner.cpp](desktop/CalibrationRunner.cpp#L209)。 |
| C++ SDK | [HandEyeCalibrationSDK.h](include/HandEyeCalibrationSDK.h) 暴露 `setCalibrateData`、`setChessboardParams`、`readCameraIntrinsics`、`calibrateHandEye` 和结果读取接口。[SDK 实现](source/HandEyeCalibrationSDK.cpp#L7) 使用一个进程内共享的标定对象。 |
| 算法核心 | [HandEyeCalibration::calibrate](source/HandEyeCalibration.cpp#L754) 负责角点检测、相机外参估计、手眼求解、可选优化和误差统计。SDK 和 Runner 都链接 [HandEyeCalibrationCore](CMakeLists.txt#L52)。 |

Runner 在读入时检查位姿数值是否有限、图像是否可解码以及图像分辨率是否一致。在线采集整理出的图像与位姿也进入同一标定流程。

## 2. 坐标系和位姿约定

用 `T_A←B` 表示把坐标从 B 系变换到 A 系的 4×4 齐次矩阵。向量采用列向量，组合变换从右向左作用。

```text
p_A = T_A←B · p_B
T_A←B = [ R  t ]     inv(T_A←B) = [ Rᵀ  −Rᵀt ]
        [ 0  1 ]                  [ 0      1  ]
```

| 符号 | 含义 |
| --- | --- |
| B、G、C、Q | 机器人基座、机器人末端（控制器选定的 TCP）、相机、棋盘格 |
| `Gᵢ = T_B←G,i` | 第 i 组机器人位姿。输入文件在两种安装方式下都使用这个方向。 |
| `Cᵢ = T_C←Q,i` | 第 i 张图像由 PnP 求出的棋盘格到相机变换。 |
| `X` | 最终输出的手眼变换，对应核心中的 `Hcg_`／`Hcg`。 |

每组机器人位姿输入为 `x y z rx ry rz`。平移使用 mm，方格边长也使用 mm。选择角度输入时，`readCalibrateData` 将后三项逐一换成弧度。选择 **XYZ 欧拉角**时，核心按 `Rz(rz) · Ry(ry) · Rx(rx)` 构造旋转矩阵。选择 **轴角**时，后三项组成 Rodrigues 旋转向量，其方向为转轴，模长为转角，由 `cv::Rodrigues` 转成旋转矩阵。相机 PnP 的 `rvec` 始终按 Rodrigues 向量处理。 [输入转换](source/HandEyeCalibration.cpp#L364) · [欧拉角和旋转向量转换](source/HandEyeCalibration.cpp#L1588)

## 3. 从图像到棋盘格外参

1. **提取角点。** 核心使用 8 位灰度图。SDK 传入三通道图像时按 BGR 转灰度。输入和检出角点后的有效样本均需至少 3 组。`findChessboardCornersSB` 使用 `CALIB_CB_ACCURACY`，每张成功的图像记录原始零基索引。`filterInvalidPose` 用同一批索引取机器人位姿，跳过未检出的图片时也跳过其对应位姿。 [角点和位姿筛选](source/HandEyeCalibration.cpp#L1012)
2. **生成棋盘模型。** 设水平内角点数为 `W`，竖直内角点数为 `H`，边长为 `s`。程序逐行生成 `(列号 × s, 行号 × s, 0)`，共 `W × H` 点。例如两套示例使用 `11 × 8` 个内角点、`s = 20 mm`，每帧对应 88 个三维点。 [棋盘模型生成](source/HandEyeCalibration.cpp#L1050)
3. **确定内参和畸变。** 可读取已有 YAML，或用所有有效帧的 2D/3D 对应点调用 `cv::calibrateCamera` 重算。内参矩阵的第一行是 `[fx, 0, cx]`，第二行是 `[0, fy, cy]`，第三行是 `[0, 0, 1]`。畸变顺序为 `[k1, k2, p1, p2, k3]`。桌面 Runner 接受 `1×5` 或 `5×1` 单通道畸变矩阵，SDK 的文件读取实现按 `5×1` 双精度矩阵取值。 [Runner 的 YAML 校验](desktop/CalibrationRunner.cpp#L73) · [SDK 的内参读取](source/HandEyeCalibration.cpp#L425)
4. **逐帧求位姿。** 两种内参模式最终都调用 `cv::solvePnP`，用当前帧的棋盘模型、检测像素、内参和畸变求 `rvec`、`tvec`。计算结果按 `[tx, ty, tz, rx, ry, rz]` 存入 `trvecs`，转换成 `Cᵢ` 后存入 `vecHc`。 [PnP 和投影](source/HandEyeCalibration.cpp#L1070)

## 4. Shah 初值与两种安装方式

两种安装方式都可以写成 `Hᵢ · X · Cᵢ = Y`。右侧的 `Y` 表示棋盘格到其固定参照坐标系的变换，采集过程中保持不变。代码将 `Hᵢ` 存入 `vecHg`。

| 安装方式 | `Hᵢ` | 输出 `X` | 固定的 `Y` | 变换链 |
| --- | --- | --- | --- | --- |
| 眼在手上 | `Gᵢ = T_B←G,i` | `T_G←C`，相机 → 末端 | `T_B←Q` | 棋盘格 → 相机 → 末端 → 基座 |
| 眼在手外 | `inv(Gᵢ) = T_G←B,i` | `T_B←C`，相机 → 基座 | `T_G←Q` | 棋盘格 → 相机 → 基座 → 末端 |

将式子整理为 `Cᵢ · inv(Y) = inv(X) · inv(Hᵢ)`，就可以直接使用 OpenCV 的机器人–世界／手眼方程 `Aᵢ · U = V · Bᵢ`。该 API 的参数沿用了眼在手上的坐标命名。 [OpenCV 的接口约定](https://legacy-docs.opencv.org/4.x/d9/d0c/group__calib3d.html)

| OpenCV 参数 | 本项目传入或得到的量 |
| --- | --- |
| `R_world2cam`、`t_world2cam` | `Aᵢ = Cᵢ`，棋盘格到相机 |
| `R_base2gripper`、`t_base2gripper` | `Bᵢ = inv(Hᵢ)`。眼在手上对应 `inv(Gᵢ)`，眼在手外对应 `Gᵢ`。 |
| `R_base2world`、`t_base2world` | `U = inv(Y)`，同时求得，当前不作为手眼结果输出。 |
| `R_gripper2cam`、`t_gripper2cam` | `V = inv(X)`，先由 `R_T2RT` 合成 4×4 矩阵，再求逆得到 `X`。 |

`cv::calibrateRobotWorldHandEye` 选用 `CALIB_ROBOT_WORLD_HAND_EYE_SHAH`。OpenCV 将各帧的旋转 Kronecker 积累加成 9×9 矩阵，使用 SVD 求两组旋转。随后固定旋转，将各帧的平移方程堆叠成 `3N × 6` 的线性系统，再用 SVD 求两组平移。消去固定量 `Y` 也可得到熟悉的相对运动关系 `(inv(Hⱼ) · Hᵢ) · X = X · (Cⱼ · inv(Cᵢ))`。当前代码直接将各帧绝对位姿传给 Shah。 [项目求解代码](source/HandEyeCalibration.cpp#L1113) · [OpenCV 的 Shah 实现](https://github.com/opencv/opencv/blob/4.x/modules/calib3d/src/calibration_handeye.cpp#L761) · [Shah 原论文](https://www.nist.gov/publications/solving-robot-worldhand-eye-calibration-problem-using-kronecker-product)

核心检查初始矩阵的尺寸和数值，并检查旋转矩阵的正交性与行列式是否接近 1。这些检查能发现部分求解失败。即使有效帧数量达标，采集姿态过于相似或一直绕同一轴运动，仍可能缺少足够约束。 [初值检查](source/HandEyeCalibration.cpp#L779)

## 5. Ceres 非线性细化

启用优化时，程序将 Shah 初值转换为参数 `[qx, qy, qz, qw, tx, ty, tz]`，每次评估残差时归一化四元数。对于第 i 帧的第 j 个模型角点 `pⱼ`，先计算 `Yᵢ(X) = Hᵢ · X · Cᵢ`，再得到固定参照系里的 `Pᵢⱼ(X) = Yᵢ(X) · pⱼ`。这里的三维点来自已知棋盘格模型，相机图像用于求每帧 PnP 位姿，流程不需要深度图。

当前目标函数只有一个残差块，包含六项。

| 残差分量 | 实际计算 |
| --- | --- |
| 平移 X、Y、Z | 对每个同名角点，分别求它在所有有效帧中的坐标极差 `maxᵢ(Pᵢⱼ) − minᵢ(Pᵢⱼ)`。每个轴将这些极差在所有角点上求和，单位 mm。 |
| 转角 Rx、Ry、Rz | 用 Eigen 的 `eulerAngles(0, 1, 2)` 分解 `Yᵢ(X)` 的旋转，每轴对所有帧取欧拉角极差，单位 rad。 |

`AutoDiffCostFunction<ResidualForPointCloud, 6, 7>` 自动求导，求解器采用线搜索 L-BFGS，迭代上限为 500。残差直接平方求和，代码中没有为 mm 和 rad 单独设置权重，也未设置鲁棒损失。此阶段只更新 `X`，已有内参和每帧 PnP 外参参与计算但保持固定。当前实现将求解后的参数写回，并检查矩阵元素是否有限，未根据 Ceres 的 `Summary` 另做回退。界面统计中的周期角差处理位于后续步骤。 [Ceres 残差实现](source/HandEyeCalibration.cpp#L466) · [求解器配置](source/HandEyeCalibration.cpp#L697)

## 6. 结果与误差统计

### 平均重投影误差（px）

对每个有效样本，`cv::projectPoints` 用该帧的 PnP 外参和相机内参、畸变将棋盘模型点投回图像。逐点取投影像素和检测像素间的二维欧氏距离，先在帧内求算术平均，再对有效帧平均。这个值由 PnP 阶段得到，反映棋盘格像素拟合情况。 [重投影计算](source/HandEyeCalibration.cpp#L1075)

### 平移一致性（mm）

程序用最终的 `X` 重新计算各个 `Yᵢ`，再将所有棋盘模型角点变到基座系（眼在手上）或末端系（眼在手外）。令 `N` 为有效帧数，`M` 为棋盘内角点数。对任一坐标轴，记第 i 帧第 j 个角点的坐标为 `pᵢⱼ`，跨帧平均为 `p̄ⱼ`。

| 指标 | 源码计算口径 |
| --- | --- |
| 最大 | 每个角点跨帧的极差，再取所有角点中的最大值 `maxⱼ(maxᵢ pᵢⱼ − minᵢ pᵢⱼ)`。 |
| 平均 | 每个角点跨帧到自身均值的平均绝对偏差，再对角点平均，即 `Σⱼ Σᵢ abs(pᵢⱼ − p̄ⱼ) / (M · N)`。 |
| SDK 的 `RMSE` | 先逐角点计算 `sqrt(Σᵢ (pᵢⱼ − p̄ⱼ)²) / N`，再对角点平均。源码的 `N` 位于平方根外。 |

### 转角一致性（°）

`rotationMatrixToEulerAngles` 将每帧 `Yᵢ` 的旋转按 XYZ 约定分解成度，范围为 `[−180°, 180°)`。接近欧拉角奇异姿态时，函数使用专门分支并令 Z 角为零。这里输出三个欧拉分量的一致性。 [欧拉角分解](source/HandEyeCalibration.cpp#L1693)

- **最大**按每轴任意两帧的最短角差取最大值，使用 `abs(std::remainder(θᵢ − θⱼ, 360.0))`。
- **平均**先取圆周均值 `atan2(Σsin θᵢ, Σcos θᵢ)`，再对每帧到该均值的最短角差求平均绝对值。若正弦、余弦合向量的模长不超过 `1e-12 × N`，代码用第一帧该轴角度作参考。
- **SDK 的 `RMSE`** 使用同一组带符号的最短角差，平方和开根后除以 `N`。

例如，同一轴上出现 `179.9°` 和 `−179.9°` 时，两样本的最大差约为 `0.2°`，各自到圆周均值的平均绝对差约为 `0.1°`。三轴统计基于标定样本反算后的离散程度，绝对定位精度需要独立数据验证。 [三维点和旋转回算](source/HandEyeCalibration.cpp#L830) · [误差统计](source/HandEyeCalibration.cpp#L1221) · [最短角差](source/HandEyeCalibration.cpp#L1335)

## 7. 接口输出和导出格式

Runner 用以 `HEC` 开头的 Tab 分隔记录返回 `VALID`（零基有效索引）、`MATRIX`（16 个按行排列的双精度数值）、`MAX`、`MEAN` 和 `REPROJECTION`。求解失败时用 `ERROR` 返回具体错误。桌面的误差列固定按 `X Y Z Rx Ry Rz` 排列。SDK 通过调用者提供的 `float[16]` 和 `float[6]` 缓冲区返回矩阵及误差，`errorType` 的 `0 / 1 / 2` 分别对应最大、平均和 `RMSE`。 [Runner 输出](desktop/CalibrationRunner.cpp#L235) · [SDK 结果接口](source/HandEyeCalibrationSDK.cpp#L58)

桌面导出的 TXT 则是四行四列，每行相邻元素用一个 ASCII 空格分隔。SDK 的 `saveHandEyeMatrix` 支持 INI 和 DAT。INI 用 `Element00` 至 `Element33` 保存六位小数，DAT 以行优先顺序保存 16 个双精度值。 [桌面导出](desktop/CalibrationSession.cs#L272) · [SDK 导出](source/HandEyeCalibration.cpp#L906)

## 8. D405 内参如何进入算法

在线相机程序读取所选彩色流的 `fx、fy、ppx、ppy`，导出为 OpenCV YAML。没有畸变时写五个零，正向 Brown–Conrady 使用 SDK 的五项系数。反向 Brown–Conrady 则对图像做 25×25 采样，由 RealSense 反投影获得理想归一化坐标，再用像素单位的加权线性最小二乘拟合 OpenCV 正向五项模型。程序用另一张 41×41 网格计算二维像素偏差，采样最大值超过 0.5 px 时拒绝导出该拟合结果。此处的像素偏差描述两个畸变映射的近似程度。导出的 YAML 由桌面 Runner 按第 3 节读取。 [D405 内参导出实现](desktop/online/camera_bridge.py#L32)

## 9. 两套示例实测

在 Windows x64 Release Runner 中使用随项目提供的两套数据，每套输入 15 组，均使用 11×8 内角点、20 mm 方格和 XYZ 欧拉角（度）。下面的转角列给出 `MAX` 的后三项，保留三位小数。 [眼在手上位姿](sample/SampleData/EyeInHand/pose_log.txt) · [眼在手外位姿](sample/SampleData/pose.txt)

| 安装方式 | 内参来源 | Ceres | 有效组数 | 重投影（px） | 最大 Rx / Ry / Rz（°） |
| --- | --- | --- | --- | --- | --- |
| 眼在手上 | 棋盘图像重算 | 关闭 | 14 | 0.076 | 0.024 / 0.032 / 0.016 |
| 眼在手上 | 棋盘图像重算 | 开启 | 14 | 0.076 | 0.023 / 0.035 / 0.015 |
| 眼在手外 | 示例 YAML | 关闭 | 15 | 0.149 | 0.183 / 0.364 / 0.157 |
| 眼在手外 | 示例 YAML | 开启 | 15 | 0.149 | 0.184 / 0.360 / 0.165 |

眼在手上示例的 `snapshot_007.png` 在这次运行中未检出配置的棋盘角点，`VALID` 跳过了零基索引 6。启用 Ceres 后，个别误差分量可能上升，因为优化目标同时包含六项残差，且平移残差的聚合方式与界面统计不同。
