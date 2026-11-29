# 仿真仓库说明（`sentry_simulation`）

本仿真仓库仅保留两类全向底盘平台与两类无噪声传感器链路，统一通过 `src/scripts/simlation.bash` 启动。

## 支持的车型与默认配置

| 车型 (`vehicle`) | 几何尺寸 | 驱动插件 | 默认地图 | 默认传感器 | 导航参数 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`omni`** | 圆形四全向轮：轮外缘半径 `0.30 m`、车身半径 `0.25 m`、总高 `0.25 m` | `MecanumDrive2` | `rmuc_2026`（适配 RMUC/RMUL 系列） | `mid360`（双 MID360 融合） | `navi2/params/navigation_omni.yaml` |
| **`swerve`** | 矩形四舵轮全向：`0.73 × 0.53 m`、基准高 `0.53 m` | `SwerveDrive` | `home_large`（适配 Home 系列） | `odin`（四路无噪声 Odin） | `navi2/params/navigation.yaml` |

## 支持的传感器链路（均无噪声）

- **`mid360`**：双 MID360 扫描 → `PointCloudAdapter` → `dual_mid360_fusion` → `point_lio` → `backend` 全局重定位 → `navi2`（MINCO + ROGMap v2）。
- **`odin`**：四路零噪声 Odin 点云 → `odin_multi_fusion`（Gazebo 真值反馈） → `navi2`（MINCO + ROGMap v2）。

## 启动方式

```bash
# 用法：bash src/scripts/simlation.bash [vehicle] [world] [sensor] [--headless] [--no-rviz]

# 默认：圆形全向小车 + rmuc_2026 + 双 MID360（全局重定位 + Point-LIO）
bash src/scripts/simlation.bash

# 圆形全向小车 + 其它 RMUC/RMUL 地图
bash src/scripts/simlation.bash omni rmuc_2025 mid360
bash src/scripts/simlation.bash omni rmul_2025 mid360

# 舵轮全向小车 + home_large + 无噪声 Odin（仿真真值）
bash src/scripts/simlation.bash swerve

# 任意组合（车型 + 地图 + 传感器）
bash src/scripts/simlation.bash swerve home_large mid360
bash src/scripts/simlation.bash omni rmuc_2026 odin
```

## 可用地图 (`world`)

- **RM 系列**：`rmuc_2026`、`rmuc_2025`、`rmuc_2024`、`rmul_2025`、`rmul_2024`
- **Home 系列**：`home_large`、`home_indoor`
