# 大创：风环境下无人机路径规划

> **UAV Path Planning Under Urban Wind Environments**
>
> 大创项目 | 北京东华门街道 | UrbanTALES 风场数据

---

## 项目结构

```
daiso/
├── README.md                          ← 你在这里
├── matlab/
│   └── uav_path_planning.m            ← 主程序：路径规划仿真（MATLAB）
├── preprocessing/
│   ├── process_wind_data.py           ← 数据预处理：.nc → .mat（Python）
│   └── requirements.txt               ← Python 依赖
├── data/
│   └── README.md                      ← 数据下载指南
└── output/
    └── .gitkeep                       ← .mat 输出文件放这里
```

---

## 快速开始

### 1. 下载风场数据

参见 [data/README.md](data/README.md)，从 UrbanTALES 下载北京东华门街道的 NetCDF 风场文件。

最低配置：**3 个风向 × 1 个高度层 = 3 个 .nc 文件**

### 2. 数据预处理（.nc → .mat）

```bash
cd preprocessing
pip install -r requirements.txt

# 将下载的 .nc 文件放到 preprocessing/ 目录下
# 修改 process_wind_data.py 中的 INPUT_FILES 路径
python process_wind_data.py

# 输出: output/beijing_wind_100x100.mat
```

### 3. 运行路径规划

在 MATLAB 中打开 `matlab/uav_path_planning.m`，按 `F5` 运行。

或命令行：
```matlab
>> run('matlab/uav_path_planning.m')
```

### 4. 切换风向

修改 `uav_path_planning.m` 第 24 行：

```matlab
WIND_DIR = 'd00';   % 北风
WIND_DIR = 'd90';   % 东风
WIND_DIR = 'd180';  % 南风
```

---

## 算法说明

本项目实现了三种路径规划算法的对比：

| 算法 | 代价函数 | 特点 |
|------|---------|------|
| **标准 A\*** | 仅距离 | Baseline，不考虑风 |
| **风感知 A\*** | 距离 + 风能耗 | 顺风奖励、逆风惩罚 |
| **风感知 Theta\*** | 距离 + 风能耗 + 拐点惩罚 | 视线优化、路径更平滑 |

### 核心公式

**代价函数**（论文 3.2 节）：

$$cost(edge) = \alpha \cdot d + \beta \cdot \max(0, \vec{w} \cdot \vec{e}) \cdot d + \gamma \cdot \Delta\theta$$

| 符号 | 含义 | 参数 |
|------|------|------|
| $d$ | 边长度 (m) | — |
| $\vec{w} \cdot \vec{e}$ | 风速在运动方向的分量 (m/s) | 正=逆风, 负=顺风 |
| $\alpha$ | 距离权重 | `ALPHA_DIST = 1.0` |
| $\beta$ | 风能耗权重 | `BETA_WIND = 0.8` |
| $\gamma$ | 拐点惩罚权重 | `GAMMA_TURN = 0.3` |

### 空域建模（论文 3.1 节）

- **离散化**: 均匀栅格法，100×100 格点
- **分辨率**: 20 m/格，覆盖 2km × 2km 城区
- **禁飞判定**: 建筑物 + TKE > 0.15 m²/s² 的强湍流区

---

## 典型实验结果

北京东华门街道，北风 0°，100×100 网格：

| 算法 | 路径长度 | 能耗 | 拐点 | 时间 |
|------|:--:|:--:|:--:|:--:|
| 标准 A\* | 1834 m | 36.7 | 18 | 0.03s |
| 风感知 A\* | 1834 m | 34.5 | 18 | 0.02s |
| 风感知 Theta\* | **1750 m** | **34.0** | **10** | 0.05s |
| **Theta\* 改进** | **-4.6%** | **-7.2%** | **-44%** | — |

---

## 参考文献

1. 赵嶷飞, 谷瑞嘉, 任新惠. 考虑城市低空风场的小型无人机路径规划方法[J]. 北京航空航天大学学报, 2026, 52(6): 1777-1788.
2. Nazarian N, Lu J, Lipson M, et al. UrbanTALES: A comprehensive dataset of Urban Turbulent Airflow using systematic Large Eddy Simulations[J]. 2025.
3. Zhou S, Wei H, Xia C, et al. U3DWind: A Low Altitude Wind Field Dataset and Benchmark for Urban Air Mobility[J]. arXiv:2607.04495, 2026.

---

## License

本项目的代码部分供大创项目使用。风场数据版权归 UrbanTALES 数据集原作者所有（CC BY-NC 4.0）。
