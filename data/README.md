# 风场数据下载指南

## 数据来源

**UrbanTALES** — 城市湍流大涡模拟公开数据集

- 网站: [https://urbantales.climate-resilientcities.com/](https://urbantales.climate-resilientcities.com/)
- 下载页: [https://urbantales.vercel.app/download_rea](https://urbantales.vercel.app/download_rea)
- 论文: Nazarian et al. (2025)
- 许可: CC BY-NC 4.0（引用原论文即可使用）

---

## 本课题使用的数据

| 属性 | 值 |
|------|-----|
| 城市 | 北京东华门街道 (CN-BE) |
| 网格 | 1056 × 816 |
| 分辨率 | 10 m |
| 高度层 | pedestrian level（行人高度 ~2m） |
| 文件格式 | NetCDF (.nc) |

---

## 最小下载清单

在下载页上筛选 `CN-BE`，每个风向文件夹（d00/d90/d180）内各下载 1 个文件：

| 风向文件夹 | 下载文件 | 大小 |
|-----------|---------|------|
| `CN-BE-V1_d00` | `CN-BE-V1_d00_ped.nc` | ~33 MB |
| `CN-BE-V1_d90` | `CN-BE-V1_d90_ped.nc` | ~33 MB |
| `CN-BE-V1_d180` | `CN-BE-V1_d180_ped.nc` | ~33 MB |

**总计约 100 MB，3 个文件。**

> 注意：每个文件夹里的 `_ts.nc`（时间序列）、`_p3d`（空文件）、`.png`（预览图）、`.csv`（廓线）都不需要下载。

---

## 下载后操作

1. 将 3 个 `.nc` 文件放到 `preprocessing/` 目录下
2. 运行预处理脚本：

```bash
cd preprocessing
pip install -r requirements.txt
python process_wind_data.py
```

3. 输出文件在 `output/beijing_wind_100x100.mat`

---

## 可选：更多风向

如需更多风向实验，可以额外下载：

| 风向 | 文件夹 |
|------|--------|
| 45° | `CN-BE-V1_d45` |
| 135° | `CN-BE-V1_d135` |
| 225° | `CN-BE-V1_d225` |
| 315° | `CN-BE-V1_d315` |

每个文件夹同样只下载 `_ped.nc` 文件，并在 `process_wind_data.py` 的 `INPUT_FILES` 中添加对应条目。

---

## 可选：更高飞行高度

UrbanTALES 目前主要提供 pedestrian level 数据。如需更高高度的风场数据，可使用 **U3DWind** 数据集（arXiv:2607.04495），该数据集提供多个飞行高度层（20m, 50m, 100m 等）。预处理脚本 `process_wind_data.py` 同样适用，只需修改输入文件名中的 `_ped` 后缀。
