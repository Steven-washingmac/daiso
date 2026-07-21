#!/usr/bin/env python3
"""
=============================================================================
 U3DWind / UrbanTALES 风场数据预处理脚本
 Wind Field Data Preprocessing for UAV Path Planning
=============================================================================

 功能 (What this does):
   从 UrbanTALES/U3DWind 下载的 NetCDF (.nc) 风场文件中：
     1. 读取三维风场 (U, V, 风速大小)
     2. 读取湍流动能 (TKE)
     3. 提取建筑掩码 (masked array → obstacle map)
     4. 裁剪子区域
     5. 降采样到指定分辨率
     6. 导出为 MATLAB .mat 文件

 用法 (Usage):
   python process_wind_data.py

 输入 (Input):
   将 .nc 文件放在本脚本同目录下，或修改下方 INPUT_FILES 列表

 输出 (Output):
   output/beijing_wind_100x100.mat  — 100×100 格点, 20m 分辨率
   output/beijing_wind_200x200.mat  — 200×200 格点, 10m 分辨率

 依赖 (Dependencies):
   pip install netCDF4 numpy scipy matplotlib

 数据来源 (Data Source):
   UrbanTALES: https://urbantales.climate-resilientcities.com/
   论文引用: Nazarian et al. (2025)
=============================================================================
"""

import netCDF4 as nc
import numpy as np
import scipy.io as sio
from scipy.ndimage import zoom
import os

# ============================================================
# 配置 (Configuration)
# ============================================================

# 输入文件列表: {标签: 文件路径}
# 支持多个风向，会分别处理并合并到一个 .mat 文件
INPUT_FILES = {
    'd00_north': 'CN-BE-V1_d00_ped.nc',
    'd90_east':  'CN-BE-V1_d90_ped.nc',
    'd180_south': 'CN-BE-V1_d180_ped.nc',
}

# 子区域裁剪: 原始网格中的 [行范围, 列范围]
# 北京东华门 1056×816 全网格, 选建筑密度 ~22% 的区域
CROP_Y_START, CROP_Y_END = 250, 450  # 行 (y方向)
CROP_X_START, CROP_X_END = 100, 300  # 列 (x方向)

# 输出目录
OUTPUT_DIR = '../output'

# 降采样因子 (0.5 → 200×200 变成 100×100)
DOWNSAMPLE_FACTOR = 0.5

# ============================================================
# 主处理 (Main Processing)
# ============================================================

def process_single_file(filepath, label):
    """
    处理单个 .nc 风场文件

    参数:
        filepath: .nc 文件路径
        label:    文件标签 (用于 .mat 变量命名)

    返回:
        dict: {
            'full':    完整网格数据,
            'sub_200': 裁剪后 200×200 子区域,
            'sub_100': 降采样后 100×100 子区域
        }
    """
    print(f'  [{label}] 读取 {os.path.basename(filepath)}...')

    ds = nc.Dataset(filepath)

    # --- 读取风速分量 ---
    # U3DWind/UrbanTALES 变量命名: uped(东向风速), vped(北向风速), Uped(风速大小)
    uped = ds['uped'][:]   # U 分量, MaskedArray (建筑区域=masked)
    vped = ds['vped'][:]   # V 分量
    Uped = ds['Uped'][:]   # 风速大小

    # --- 建筑掩码: masked 的格子 = 建筑物 ---
    obstacle = uped.mask  # True = 建筑/障碍物

    # --- 填充 masked 值为 0 ---
    uped_s = uped.filled(0.0)
    vped_s = vped.filled(0.0)
    Uped_s = Uped.filled(0.0)

    # --- 湍流动能 (TKE) ---
    if 'TKEped' in ds.variables:
        TKEped_s = ds['TKEped'][:].filled(0.0)
    else:
        print(f'    [警告] 文件中无 TKEped 变量, TKE 置零')
        TKEped_s = np.zeros_like(Uped_s)

    ds.close()

    full_rows, full_cols = uped.shape
    n_obs = obstacle.sum()
    print(f'    全网格: {full_cols}×{full_rows}, 建筑 {n_obs} ({n_obs/obstacle.size*100:.1f}%)')
    print(f'    风速范围: U[{uped.min():.2f}, {uped.max():.2f}], V[{vped.min():.2f}, {vped.max():.2f}]')

    # --- 裁剪子区域 ---
    sub = {}
    sub['obstacle'] = obstacle[CROP_Y_START:CROP_Y_END, CROP_X_START:CROP_X_END].astype(np.uint8)
    sub['wind_U']   = uped_s[CROP_Y_START:CROP_Y_END, CROP_X_START:CROP_X_END]
    sub['wind_V']   = vped_s[CROP_Y_START:CROP_Y_END, CROP_X_START:CROP_X_END]
    sub['speed']    = Uped_s[CROP_Y_START:CROP_Y_END, CROP_X_START:CROP_X_END]
    sub['TKE']      = TKEped_s[CROP_Y_START:CROP_Y_END, CROP_X_START:CROP_X_END]

    sr, sc = sub['obstacle'].shape
    pct = sub['obstacle'].sum() / (sr*sc) * 100
    print(f'    子区域 [{CROP_X_START}:{CROP_X_END},{CROP_Y_START}:{CROP_Y_END}]: {sc}×{sr}, 建筑 {pct:.1f}%')

    # --- 降采样 ---
    f = DOWNSAMPLE_FACTOR
    ds100 = {}
    # obstacle 用 nearest-neighbor (order=0), 阈值 0.3 防止插值伪影
    ds100['obstacle'] = (zoom(sub['obstacle'].astype(float), f, order=0) > 0.3).astype(np.uint8)
    # 风场用双线性插值 (order=1)
    ds100['wind_U']   = zoom(sub['wind_U'], f, order=1)
    ds100['wind_V']   = zoom(sub['wind_V'], f, order=1)
    ds100['speed']    = zoom(sub['speed'],  f, order=1)
    ds100['TKE']      = np.maximum(zoom(sub['TKE'], f, order=1), 0)

    dr, dc = ds100['obstacle'].shape
    pct100 = ds100['obstacle'].sum() / (dr*dc) * 100
    print(f'    降采样 {DOWNSAMPLE_FACTOR:.0%}: {dc}×{dr}, 建筑 {pct100:.1f}%')

    return {'full_shape': (full_rows, full_cols), 'sub_200': sub, 'sub_100': ds100}


def main():
    """主函数: 批量处理所有输入文件并导出 .mat"""

    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print('='*60)
    print('  风场数据预处理 — UAV Path Planning')
    print('='*60)

    all_data = {}
    for label, fname in INPUT_FILES.items():
        if not os.path.exists(fname):
            print(f'\n  [错误] 找不到文件: {fname}')
            print(f'         请将 .nc 文件放到 {os.getcwd()} 目录下')
            continue
        print()
        all_data[label] = process_single_file(fname, label)

    if not all_data:
        print('\n没有成功读取任何文件，退出。')
        return

    # ========================================
    # 导出 100×100 .mat (推荐用于快速测试)
    # ========================================
    print(f'\n{"="*60}')
    print('  导出 .mat 文件')
    print('='*60)

    mat100 = {'grid_resolution': 20.0,
              'description': 'Beijing Donghuamen, 100x100@20m'}

    for label, d in all_data.items():
        # 建筑数据只需存一份 (所有风向应该一致)
        if 'obstacle' not in mat100:
            mat100['obstacle'] = d['sub_100']['obstacle']

        # 每个风向的风场分别存储: wind_U_d00, wind_V_d90, ...
        mat100[f'wind_U_{label}']    = d['sub_100']['wind_U']
        mat100[f'wind_V_{label}']    = d['sub_100']['wind_V']
        mat100[f'wind_speed_{label}'] = d['sub_100']['speed']
        mat100[f'TKE_{label}']       = d['sub_100']['TKE']

    fpath100 = os.path.join(OUTPUT_DIR, 'beijing_wind_100x100.mat')
    sio.savemat(fpath100, mat100)
    size_mb = os.path.getsize(fpath100) / 1024
    print(f'  [OK] {fpath100} ({size_mb:.0f} KB)')
    print(f'       变量: {list(mat100.keys())}')

    # ========================================
    # 导出 200×200 .mat (高精度备用)
    # ========================================
    mat200 = {'grid_resolution': 10.0,
              'description': 'Beijing Donghuamen, 200x200@10m'}

    for label, d in all_data.items():
        if 'obstacle' not in mat200:
            mat200['obstacle'] = d['sub_200']['obstacle']
        mat200[f'wind_U_{label}']    = d['sub_200']['wind_U']
        mat200[f'wind_V_{label}']    = d['sub_200']['wind_V']
        mat200[f'wind_speed_{label}'] = d['sub_200']['speed']
        mat200[f'TKE_{label}']       = d['sub_200']['TKE']

    fpath200 = os.path.join(OUTPUT_DIR, 'beijing_wind_200x200.mat')
    sio.savemat(fpath200, mat200)
    size_mb = os.path.getsize(fpath200) / 1024
    print(f'  [OK] {fpath200} ({size_mb:.0f} KB)')

    n_buildings = mat100['obstacle'].sum()
    n_dir = len(all_data)
    print(f'\n  完成! 建筑 {n_buildings} 格 ({n_buildings/10000*100:.1f}%), {n_dir} 个风向')
    print('='*60)


if __name__ == '__main__':
    main()
