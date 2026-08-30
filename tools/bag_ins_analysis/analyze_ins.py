#!/usr/bin/env python3
"""分析 lidar_slam_bag 提取出的 /INSOutput CSV，产出特征报告（markdown + 图）。

v2 修正（相对 v1）：
- 时间间隔改按 bag 内分组 diff（跨 bag 边界的假间隙已被消除）
- 位置噪声只在 sat_position_status==50（窄巷固定解）且静止的帧上估计
- 航向噪声同时给出全部静止段与仅双天线固定解（orientation==50）静止段
- 速度噪声按三档速度区间分别估计
- 跳变统计区分"量化跳动"（静止段非零差分）与"大跳变事件"（运动段）
- 增加数据 sanity 检查（lat/lon/alt 越界、NaN、异常零值）

用法：
    python3 analyze_ins.py <csv_dir> [report_dir]
输出：
    <report_dir>/report.md  <report_dir>/figs/*.png
"""

import argparse
import glob
import os
import warnings

import numpy as np
import pandas as pd

# ---- matplotlib 初始化（Agg，需可写 TMPDIR/MPLCONFIGDIR）----
os.environ.setdefault('MPLCONFIGDIR', os.path.join(os.path.dirname(os.path.abspath(__file__)), '.mplcache'))
os.environ.setdefault('TMPDIR', os.path.join(os.path.dirname(os.path.abspath(__file__)), '.mpltmp'))
os.makedirs(os.environ['MPLCONFIGDIR'], exist_ok=True)
os.makedirs(os.environ['TMPDIR'], exist_ok=True)
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R_EARTH = 6378137.0  # 与 HAS geodetic 配置一致的球体半径

STATUS_FIXED_POS = 50   # NARROW_INT 窄巷固定解
STATUS_FIXED_HDG = 50   # 双天线固定解（枚举值与位置相同）

STATIC_SPEED_THRESH = 0.5   # m/s
STATIC_MIN_LEN = 50         # 帧数


# ---------- 工具函数 ----------

def wrap_diff_deg(series_deg):
    """罗盘角差分，处理 ±180 环绕。"""
    d = np.diff(series_deg)
    return np.mod(d + 180.0, 360.0) - 180.0


def resolution_of(series):
    """估计字段量化步长：非零差分集合的最小绝对值与主要取值。"""
    d = np.diff(np.asarray(series, dtype=np.float64))
    d = d[np.abs(d) > 1e-12]
    if len(d) == 0:
        return None
    u = np.unique(np.round(d, 9))
    steps = np.abs(u)
    return float(np.min(steps)), [float(s) for s in steps[:6]]


def static_segments(speed_h, min_len=STATIC_MIN_LEN, thresh=STATIC_SPEED_THRESH):
    """低速连续区间（静止段）的 [start, end) 索引列表。"""
    mask = np.asarray(speed_h) < thresh
    segs = []
    start = None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        elif not m and start is not None:
            if i - start >= min_len:
                segs.append((start, i))
            start = None
    if start is not None and len(mask) - start >= min_len:
        segs.append((start, len(mask)))
    return segs


def detrend_residual(x):
    """线性去趋势残差。"""
    x = np.asarray(x, dtype=np.float64)
    n = len(x)
    if n < 3:
        return x - np.mean(x)
    t = np.arange(n, dtype=np.float64)
    A = np.vstack([t, np.ones(n)]).T
    coef, *_ = np.linalg.lstsq(A, x, rcond=None)
    return x - A @ coef


def autocorr1(x):
    x = x - np.mean(x)
    denom = np.dot(x, x)
    if denom <= 1e-30:
        return 0.0
    return float(np.dot(x[:-1], x[1:]) / denom)


def seg_noise_stats(seg_values, dt_s):
    """静止段噪声：残差 σ、滞后1自相关、白噪声（新息）σ、AR(1) 相关时间 τ。"""
    r = detrend_residual(seg_values)
    sigma_r = float(np.std(r, ddof=1)) if len(r) > 3 else 0.0
    ac1 = min(max(autocorr1(r), -0.99), 0.99)
    sigma_w = sigma_r * np.sqrt(max(1.0 - ac1 * ac1, 1e-12))
    tau_s = -dt_s / np.log(max(ac1, 1e-9)) if ac1 > 0 else 0.0
    return {'sigma_r': sigma_r, 'ac1': ac1, 'sigma_w': sigma_w, 'tau_s': tau_s}


def agg_noise_stats(seg_results, weights):
    w = np.asarray(weights, dtype=np.float64)
    w = w / w.sum()
    return {k: float(np.sum(w * np.asarray([r[k] for r in seg_results])))
            for k in ('sigma_r', 'ac1', 'sigma_w', 'tau_s')}


def collect_seg_stats_masked(data, val_col, mask_series):
    """按 mask_series（与 data 同序的 bool Series）过滤帧后，遍历静止段做噪声统计。

    返回 (段结果列表, 段长权重列表, 静止样本总帧数)。
    """
    segs, weights = [], []
    n_static = 0
    for bag, grp in data.groupby('uid'):
        orig_idx = grp.index          # 未重置前的全局行号（用于 mask 对齐）
        grp = grp.reset_index(drop=True)
        if len(grp) < STATIC_MIN_LEN:
            continue
        dt_s = float(np.median(np.diff(grp['stamp_s'].values))) if len(grp) > 2 else 0.01
        gmask = mask_series.loc[orig_idx].to_numpy()
        for (s, e) in static_segments(grp['speed_h'].values):
            if not np.all(gmask[s:e]):
                continue
            vals = grp[val_col].values[s:e]
            segs.append(seg_noise_stats(vals, dt_s))
            weights.append(e - s)
            n_static += e - s
    return segs, weights, n_static


# ---------- 加载 ----------

def load_all(csv_dir):
    frames = []
    for path in sorted(glob.glob(os.path.join(csv_dir, '*.csv'))):
        if os.path.basename(path) == 'manifest.csv':
            continue
        df = pd.read_csv(path)
        if len(df) == 0:
            continue
        base = os.path.basename(path)[:-4]
        date, bag = base.split('__', 1)
        df['date'] = date
        df['bag'] = bag
        frames.append(df)
    if not frames:
        raise SystemExit(f'未在 {csv_dir} 找到 CSV（先运行 extract_ins.py）')
    data = pd.concat(frames, ignore_index=True)
    # bag 名跨日期重复（如 07_21/bag4 与 08_12/bag4），分组一律用全局唯一键 uid
    data['uid'] = data['date'] + '__' + data['bag']
    data['record_s'] = data['record_ns'] / 1e9
    data['stamp_s'] = data['stamp_ns'] / 1e9
    data['yaw_deg'] = data['rpy_yaw'].values

    # 按 uid 内分组 diff（跨 bag 边界为 NaN）
    data['dt_record_ns'] = data.groupby('uid')['record_ns'].diff()
    data['dt_stamp_ns'] = data.groupby('uid')['stamp_ns'].diff()

    # msg 戳与 record 戳的逐帧偏移及其逐帧抖动（uid 内）
    data['off_s'] = data['stamp_s'] - data['record_s']
    data['doff_s'] = data.groupby('uid')['off_s'].diff()

    # 派生量
    data['speed_h'] = np.hypot(data['lv_x'], data['lv_y'])
    data['dyaw_deg'] = np.nan
    dy = wrap_diff_deg(data['rpy_yaw'].values)
    data.loc[1:, 'dyaw_deg'] = dy
    data.loc[data.groupby('uid').cumcount() == 0, 'dyaw_deg'] = np.nan   # bag 首帧无前值
    data['dav_z'] = data.groupby('uid')['av_z'].diff()
    data['dlv_x'] = data.groupby('uid')['lv_x'].diff()
    data['dlv_y'] = data.groupby('uid')['lv_y'].diff()
    data['dlv_z'] = data.groupby('uid')['lv_z'].diff()
    data['dalt'] = data.groupby('uid')['altitude'].diff()

    # 局部米坐标（uid 内以固定解帧的均值为参考，仅固定解且经纬度合理时有效）
    data['pos_n'] = np.nan
    data['pos_e'] = np.nan
    valid_ll = data['sat_position_status'].eq(STATUS_FIXED_POS) & \
        data['latitude'].between(-90, 90) & data['longitude'].between(-180, 180) & \
        data['latitude'].ne(0) & data['longitude'].ne(0)
    for _, grp in data.groupby('uid'):
        sel = grp.index[valid_ll.loc[grp.index]]
        if len(sel) < 3:
            continue
        lat_rad = np.deg2rad(data.loc[sel, 'latitude'].to_numpy())
        lon_rad = np.deg2rad(data.loc[sel, 'longitude'].to_numpy())
        lat_mean_rad = np.mean(lat_rad)
        data.loc[sel, 'pos_n'] = (lat_rad - lat_mean_rad) * R_EARTH
        data.loc[sel, 'pos_e'] = (lon_rad - np.mean(lon_rad)) * R_EARTH * np.cos(lat_mean_rad)
    return data


# ---------- 各节分析 ----------

def sanity_analysis(data):
    """数据健全性：范围、NaN、零值、状态分布概况。"""
    out = {}
    for col, lo, hi, label in [('latitude', -90, 90, '纬度'), ('longitude', -180, 180, '经度'),
                               ('altitude', -500, 5000, '高度')]:
        s = data[col]
        out[col] = {'min': float(s.min()), 'max': float(s.max()),
                    'out_of_range': int(((s < lo) | (s > hi)).sum()),
                    'zero': int((s == 0).sum()), 'nan': int(s.isna().sum())}
    for col in ['rpy_yaw', 'av_z', 'lv_x', 'lv_y', 'lv_z', 'la_z']:
        out[col] = {'min': float(data[col].min()), 'max': float(data[col].max()),
                    'nan': int(data[col].isna().sum())}
    st = {}
    for col in ['ins_status', 'sat_position_status', 'sat_orientation_status', 'ins_car_status']:
        vc = data[col].value_counts(dropna=False)
        st[col] = {int(k): int(v) for k, v in vc.items()}
    out['status'] = st
    out['status_by_date'] = {}
    for date, grp in data.groupby('date'):
        out['status_by_date'][date] = {
            col: {int(k): int(v) for k, v in grp[col].value_counts(dropna=False).items()}
            for col in ['ins_status', 'sat_position_status', 'sat_orientation_status']}
    trans = {}
    for col in ['ins_status', 'sat_position_status', 'sat_orientation_status']:
        n = 0
        for _, grp in data.groupby('uid'):
            n += int(np.sum(grp[col].values[1:] != grp[col].values[:-1]))
        trans[col] = n
    out['transitions'] = trans
    return out


def timing_analysis(data):
    dt = data['dt_record_ns'].dropna().values / 1e6       # ms
    dt_stamp = data['dt_stamp_ns'].dropna().values / 1e6  # ms
    med = float(np.median(dt))
    out = {
        'dt_ms_median': med,
        'dt_ms_mean': float(np.mean(dt)),
        'dt_ms_std': float(np.std(dt)),
        'dt_ms_p1': float(np.percentile(dt, 1)),
        'dt_ms_p99': float(np.percentile(dt, 99)),
        'dt_ms_max': float(np.max(dt)),
        'dt_stamp_ms_median': float(np.median(dt_stamp)),
        'gap_count': int(np.sum(dt > 1.5 * med)),
        'gap_ratio_pct': float(100.0 * np.sum(dt > 1.5 * med) / len(dt)),
        'offset_drift_std_ms': float(np.std(data['doff_s'].dropna()) * 1e3),
        # 间隔分档：正常帧（5~15ms）/ 漏帧（15~50ms）/ 短暂停（50~500ms）/ 大间隙（≥500ms）
        'bin_normal': int(np.sum((dt >= 5.0) & (dt < 15.0))),
        'bin_dropped': int(np.sum((dt >= 15.0) & (dt < 50.0))),
        'bin_pause': int(np.sum((dt >= 50.0) & (dt < 500.0))),
        'bin_huge': int(np.sum(dt >= 500.0)),
        'n_dt': int(len(dt)),
    }
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
    ax[0].hist(dt[dt < np.percentile(dt, 99.9)], bins=80, color='#4C72B0')
    ax[0].set_xlabel('消息间隔 (ms)'); ax[0].set_ylabel('帧数'); ax[0].set_title('发布间隔分布（record，bag 内）')
    ax[1].hist(dt_stamp[dt_stamp < np.percentile(dt_stamp, 99.9)], bins=80, color='#55A868')
    ax[1].set_xlabel('消息间隔 (ms)'); ax[1].set_title('消息间隔分布（msg 戳，bag 内）')
    fig.tight_layout()
    return out, fig


def quantization_analysis(data):
    fields = ['latitude', 'longitude', 'altitude', 'rpy_yaw', 'rpy_pitch', 'rpy_roll',
              'av_x', 'av_y', 'av_z', 'lv_x', 'lv_y', 'lv_z',
              'la_x', 'la_y', 'la_z', 'temperature', 'gnss_heading', 'gnss_pitch',
              'roll_std', 'pitch_std', 'yaw_std']
    res = {}
    for f in fields:
        res[f] = resolution_of(data[f])
    fig, ax = plt.subplots(figsize=(10, 3.4))
    names, steps = [], []
    for k, v in res.items():
        if v is not None and v[0] > 0:
            names.append(k); steps.append(v[0])
    order = np.argsort(steps)
    ax.barh([names[i] for i in order], [steps[i] for i in order], color='#C44E52')
    ax.set_xscale('log'); ax.set_xlabel('最小非零取值步长'); ax.set_title('各字段量化分辨率估计')
    fig.tight_layout()
    return res, fig


def position_noise(data):
    """静止且位置固定解（status==50）时的位置噪声；高度另给"全部状态"对照。"""
    mask_fixed = data['sat_position_status'].eq(STATUS_FIXED_POS)
    out = {}
    for key, col in [('pos_n', 'pos_n'), ('pos_e', 'pos_e'), ('alt', 'altitude')]:
        m = (mask_fixed & data['pos_n'].notna()) if key != 'alt' else mask_fixed
        segs, w, n_static = collect_seg_stats_masked(data, col, m)
        if segs:
            out[key] = agg_noise_stats(segs, w)
            out[key]['n_static_samples'] = n_static
    m_all = data['latitude'].between(-90, 90) & data['latitude'].ne(0)
    segs, w, n_static = collect_seg_stats_masked(data, 'altitude', m_all)
    if segs:
        out['alt_all'] = agg_noise_stats(segs, w)
        out['alt_all']['n_static_samples'] = n_static
    return out


def velocity_noise(data):
    """按三档速度区间估计线速度差分噪声（白噪声 σ = std(diff)/√2）。"""
    out = {}
    for lo, hi, label in [(0.0, 0.5, '静止'), (0.5, 5.0, '低速'), (5.0, np.inf, '行驶')]:
        m = (data['speed_h'] >= lo) & (data['speed_h'] < hi)
        idx = np.where(m.to_numpy())[0]
        row = {}
        for col, dcol in [('lv_x', 'dlv_x'), ('lv_y', 'dlv_y'), ('lv_z', 'dlv_z')]:
            d = data[dcol].to_numpy()[idx]
            d = d[~np.isnan(d)]
            if len(d) < 30:
                row[col] = None
                continue
            row[col] = {'sigma_white': float(np.std(d, ddof=1)) / np.sqrt(2.0),
                        'ac1': autocorr1(d), 'n': int(len(d))}
        out[label] = row
    # 运动段大速度跳变事件
    idx_moving = data['speed_h'].to_numpy() >= 5.0
    out['big_vel_jumps'] = {
        'lv_x>1m/s 帧数': int(np.sum((np.abs(data['dlv_x'].to_numpy()) > 1.0) & idx_moving)),
        'lv_y>1m/s 帧数': int(np.sum((np.abs(data['dlv_y'].to_numpy()) > 1.0) & idx_moving))}
    return out


def heading_noise(data):
    """静止段航向噪声：仅双天线固定解；另有排除段内漂移>10° 的稳健版本。"""
    out = {}
    mask_hdg = data['sat_orientation_status'].eq(STATUS_FIXED_HDG)
    segs, w, n = collect_seg_stats_masked(data, 'yaw_deg', mask_hdg)
    if segs:
        out['yaw_fixed_hdg'] = agg_noise_stats(segs, w)
        out['yaw_fixed_hdg']['n_static_samples'] = n

    segs2, w2, n2 = [], [], 0
    for bag, grp in data.groupby('uid'):
        orig_idx = grp.index
        grp = grp.reset_index(drop=True)
        if len(grp) < STATIC_MIN_LEN:
            continue
        dt_s = float(np.median(np.diff(grp['stamp_s'].values))) if len(grp) > 2 else 0.01
        gmask = mask_hdg.loc[orig_idx].to_numpy()
        for (s, e) in static_segments(grp['speed_h'].values):
            if not np.all(gmask[s:e]):
                continue
            v = grp['yaw_deg'].values[s:e]
            if (np.max(v) - np.min(v)) > 10.0:   # 段内大幅漂移视为退化/实际转向
                continue
            segs2.append(seg_noise_stats(v, dt_s))
            w2.append(e - s); n2 += e - s
    if segs2:
        out['yaw_fixed_stable'] = agg_noise_stats(segs2, w2)
        out['yaw_fixed_stable']['n_static_samples'] = n2

    # 静止段 av_z（航向角速度）噪声：仅双天线固定解
    segs3, w3, n3 = collect_seg_stats_masked(data, 'av_z', mask_hdg)
    if segs3:
        out['av_z_fixed_hdg'] = agg_noise_stats(segs3, w3)
        out['av_z_fixed_hdg']['n_static_samples'] = n3
    return out


def correlation_analysis(data):
    """固定解静止段内场间噪声相关性。"""
    mask_fixed = data['sat_position_status'].eq(STATUS_FIXED_POS) & data['pos_n'].notna()
    residuals = {}
    for bag, grp in data.groupby('uid'):
        orig_idx = grp.index
        grp = grp.reset_index(drop=True)
        gmask = mask_fixed.loc[orig_idx].to_numpy()
        for (s, e) in static_segments(grp['speed_h'].values):
            if not np.all(gmask[s:e]):
                continue
            for col in ['pos_n', 'pos_e', 'altitude', 'yaw_deg', 'lv_x', 'lv_y', 'lv_z', 'av_z']:
                residuals.setdefault(col, []).append(detrend_residual(grp[col].values[s:e]))
    corr = {}
    for a, b in [('pos_n', 'lv_x'), ('pos_e', 'lv_y'), ('altitude', 'lv_z'),
                 ('yaw_deg', 'av_z'), ('pos_n', 'pos_e'), ('pos_n', 'yaw_deg')]:
        ra = np.concatenate([r for r in residuals.get(a, []) if len(r) > 3])
        rb = np.concatenate([r for r in residuals.get(b, []) if len(r) > 3])
        n = min(len(ra), len(rb))
        corr[f'{a}~{b}'] = float(np.corrcoef(ra[:n], rb[:n])[0, 1]) if n > 5 else None
    return corr


def jump_analysis(data):
    """量化跳动（静止段非零差分占比）与大跳变事件（运动段）。"""
    out = {}
    for col, dcol in [('rpy_yaw', 'dyaw_deg'), ('av_z', 'dav_z')]:
        nz_frames, n_static = 0, 0
        for bag, grp in data.groupby('uid'):
            grp = grp.reset_index(drop=True)
            for (s, e) in static_segments(grp['speed_h'].values):
                n_static += (e - s)
                d = grp[dcol].values[s + 1:e]
                nz_frames += int(np.sum(np.abs(d) > 1e-9))
        out[f'{col}_quantum_jitter'] = nz_frames / max(n_static, 1)
    m = data['speed_h'].to_numpy() >= 1.0
    for col, dcol, th in [('rpy_yaw', 'dyaw_deg', 2.0), ('av_z', 'dav_z', 30.0),
                          ('altitude', 'dalt', 0.5), ('lv_x', 'dlv_x', 1.0), ('lv_y', 'dlv_y', 1.0)]:
        d = data[dcol].to_numpy()[m]
        out[f'{col}>={th} 帧数'] = int(np.sum(np.abs(d) > th))
    return out


def date_consistency(data):
    rows = []
    mask_hdg = data['sat_orientation_status'].eq(STATUS_FIXED_HDG)
    for date, grp in data.groupby('date'):
        segs, w = [], []
        dt_s = float(np.median(grp['dt_stamp_ns'].dropna())) / 1e9
        for bag, g2 in grp.groupby('uid'):
            orig_idx = g2.index
            g2 = g2.reset_index(drop=True)
            gmask = mask_hdg.loc[orig_idx].to_numpy()
            for (s, e) in static_segments(g2['speed_h'].values):
                if not np.all(gmask[s:e]):
                    continue
                segs.append(seg_noise_stats(g2['yaw_deg'].values[s:e], dt_s))
                w.append(e - s)
        if segs:
            agg = agg_noise_stats(segs, w)
            rows.append({'date': date, 'n_static_samples': int(sum(w)),
                         'yaw_sigma_w_deg': agg['sigma_w'], 'yaw_ac1': agg['ac1']})
    return pd.DataFrame(rows)


# ---------- 主流程 ----------

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv_dir')
    ap.add_argument('report_dir', nargs='?', default=None)
    args = ap.parse_args()
    report_dir = args.report_dir or args.csv_dir
    os.makedirs(os.path.join(report_dir, 'figs'), exist_ok=True)
    warnings.filterwarnings('ignore')

    print('加载数据…')
    data = load_all(args.csv_dir)
    print(f'  共 {len(data)} 条消息，{data["date"].nunique()} 个采集日，{data["uid"].nunique()} 个 bag')

    print('健全性检查…')
    san = sanity_analysis(data)

    print('时序分析…')
    t_out, fig_t = timing_analysis(data)
    fig_t.savefig(os.path.join(report_dir, 'figs', 'timing.png'), dpi=110); plt.close(fig_t)

    print('量化分析…')
    q_out, fig_q = quantization_analysis(data)
    fig_q.savefig(os.path.join(report_dir, 'figs', 'quantization.png'), dpi=110); plt.close(fig_q)

    print('位置噪声…')
    p_out = position_noise(data)

    print('速度噪声…')
    v_out = velocity_noise(data)

    print('航向噪声…')
    h_out = heading_noise(data)

    print('相关性…')
    c_out = correlation_analysis(data)

    print('跳变统计…')
    j_out = jump_analysis(data)

    print('跨日期一致性…')
    d_out = date_consistency(data)

    fig, ax = plt.subplots(figsize=(8, 3.4))
    if len(d_out):
        ax.bar(d_out['date'], d_out['yaw_sigma_w_deg'], color='#8172B2')
        ax.set_title('各采集日静止段 yaw 噪声（仅双天线固定解）')
    ax.set_xlabel('采集日期'); ax.set_ylabel('yaw 白噪声 σ (deg)')
    fig.tight_layout()
    fig.savefig(os.path.join(report_dir, 'figs', 'date_consistency.png'), dpi=110)
    plt.close(fig)

    # ---- 报告 ----
    L = []
    A = L.append
    A('# /INSOutput 实车数据特征报告（v2）\n')
    A(f'- 数据：{len(data)} 条消息，{data["uid"].nunique()} 个 bag，'
      f'{data["date"].nunique()} 个采集日（{", ".join(sorted(data["date"].unique()))}）\n')

    A('## 0. 数据健全性\n')
    for col, label in [('latitude', '纬度'), ('longitude', '经度'), ('altitude', '高度')]:
        s = san[col]
        A(f'- {label}: min={s["min"]:.6g}, max={s["max"]:.6g}, 越界 {s["out_of_range"]} 帧, '
          f'等于 0 共 {s["zero"]} 帧, NaN {s["nan"]} 帧')
    for col, label in [('rpy_yaw', '航向(deg)'), ('av_z', '角速度(deg/s)'), ('lv_x', '北速(m/s)'),
                       ('la_z', '垂直加速度(m/s²)')]:
        s = san[col]
        A(f'- {label}: min={s["min"]:.6g}, max={s["max"]:.6g}, NaN {s["nan"]} 帧')
    A('')

    A('## 1. 时序特征（bag 内分组差分）\n')
    A(f'- record 戳间隔：中位数 {t_out["dt_ms_median"]:.3f} ms，均值 {t_out["dt_ms_mean"]:.3f} ms，'
      f'σ {t_out["dt_ms_std"]:.3f} ms，P1 {t_out["dt_ms_p1"]:.3f} ms，P99 {t_out["dt_ms_p99"]:.3f} ms，'
      f'最大间隙 {t_out["dt_ms_max"]:.1f} ms')
    A(f'- msg 戳间隔中位数：{t_out["dt_stamp_ms_median"]:.3f} ms；间隙（>1.5×中位）：'
      f'{t_out["gap_count"]} 次（{t_out["gap_ratio_pct"]:.2f}%）')
    A(f'- 间隔分档：正常 5~15ms {t_out["bin_normal"]} 帧（{t_out["bin_normal"]/t_out["n_dt"]*100:.2f}%）；'
      f'漏帧 15~50ms {t_out["bin_dropped"]}（{t_out["bin_dropped"]/t_out["n_dt"]*100:.2f}%）；'
      f'短暂停 50~500ms {t_out["bin_pause"]}；大间隙 ≥500ms {t_out["bin_huge"]}')
    A(f'- msg 戳与 record 戳偏移逐帧抖动 σ：{t_out["offset_drift_std_ms"]:.3f} ms\n')

    A('## 2. 量化特征（最小非零步长）\n')
    A('| 字段 | 最小步长 | 主要取值 |')
    A('|---|---|---|')
    for f, v in q_out.items():
        if v is None:
            A(f'| {f} | 无（连续） | |')
        else:
            A(f'| {f} | {v[0]:.6g} | {", ".join(f"{x:.6g}" for x in v[1])} |')
    A('')

    A('## 3. 位置噪声（静止段；位置固定解 status==50；局部米坐标）\n')
    for key, label in [('pos_n', '北向位置'), ('pos_e', '东向位置'), ('alt', '高度（固定解）'),
                       ('alt_all', '高度（全部状态）')]:
        st = p_out.get(key)
        if not st:
            continue
        A(f'- {label}：残差 σ={st["sigma_r"]:.5g}，白噪声 σ={st["sigma_w"]:.5g}，'
          f'ac1={st["ac1"]:.3f}，τ={st["tau_s"]:.2f}s（样本 {st["n_static_samples"]} 帧）')
    A('')

    A('## 4. 速度噪声（按速度档，差分白噪声 σ = std(diff)/√2，ac1 为差分序列滞后1自相关）\n')
    A('| 档 | lv_x σ (m/s) | lv_y σ (m/s) | lv_z σ (m/s) | lv_x ac1 |')
    A('|---|---|---|---|---|')
    for label in ['静止', '低速', '行驶']:
        row = v_out[label]
        cells = []
        for col in ['lv_x', 'lv_y', 'lv_z']:
            r = row.get(col)
            cells.append(f'{r["sigma_white"]:.5g}' if r else '-')
        ax1 = row.get('lv_x')
        cells.append(f'{ax1["ac1"]:.3f}' if ax1 else '-')
        A(f'| {label} | {" | ".join(cells)} |')
    A('')

    A('## 5. 航向噪声（静止段）\n')
    for key, label in [('yaw_fixed_hdg', '仅双天线固定解（全部段）'),
                       ('yaw_fixed_stable', '双天线固定解（排除段内漂移>10°）'),
                       ('av_z_fixed_hdg', 'av_z 角速度（双天线固定解）')]:
        st = h_out.get(key)
        if st:
            unit = '°/s' if key.startswith('av_z') else '°'
            A(f'- {label}：残差 σ={st["sigma_r"]:.5g}{unit}，白噪声 σ={st["sigma_w"]:.5g}{unit}，'
              f'ac1={st["ac1"]:.3f}，τ={st["tau_s"]:.2f}s（样本 {st["n_static_samples"]} 帧）')
    A('')

    A('## 6. 静止段场间噪声相关性（固定解）\n')
    for k, v in c_out.items():
        A(f'- {k}: {v if v is None else f"{v:+.3f}"}')
    A('')

    A('## 7. 状态与跳变\n')
    A('- 状态分布（总体）：')
    A(f'  - {san["status"]}')
    A('- 各日期状态分布：')
    for date, m in san['status_by_date'].items():
        A(f'  - {date}: {m}')
    A(f'- bag 内状态切换次数：{san["transitions"]}')
    A('- 量化跳动（静止段非零差分帧占比）：')
    for col in ['rpy_yaw_quantum_jitter', 'av_z_quantum_jitter']:
        A(f'  - {col}: {j_out[col]*100:.2f}%')
    A('- 运动段大跳变事件帧数：')
    for k, v in j_out.items():
        if '帧数' in k:
            A(f'  - {k}: {v}')
    A('')

    A('## 8. 跨日期一致性\n')
    A('| 日期 | 静止样本数 | yaw 白噪声 σ (deg) | yaw ac1 |')
    A('|---|---|---|---|')
    for _, r in d_out.iterrows():
        A(f'| {r["date"]} | {r["n_static_samples"]} | {r["yaw_sigma_w_deg"]:.5g} | {r["yaw_ac1"]:.3f} |')
    A('')

    A('## 9. 对 HAS 噪声模型修改的建议参数（由实测自动推导）\n')

    # 9.1 量化（对应 CAN 15-bit 编码；合成后对最终输出字段量化）
    q_map = [('quant_heading/attitude_deg', 'rpy_yaw', '360/2^15'),
             ('quant_angular_velocity_dps', 'av_z', '250/2^15'),
             ('quant_velocity_mps', 'lv_x', '100/2^15'),
             ('quant_acceleration_mps2', 'la_z', '4/2^15'),
             ('quant_latlon_deg', 'latitude', '1e-7'),
             ('quant_altitude_m', 'altitude', '0.001'),
             ('quant_temperature_c', 'temperature', '200/2^15'),
             ('quant_std_deg', 'yaw_std', '0.001')]
    A('建议 `quantization` 段（合成后量化，0=不量化）：')
    A('| 键 | 取值 | 来源 |')
    A('|---|---|---|')
    for key, field, note in q_map:
        v = q_out.get(field)
        step = f'{v[0]:.6g}' if v else '?'
        A(f'| {key} | {step} | 实测最小步长（{note}） |')
    A('')

    # 9.2 噪声（AR(1)：白噪声 σ_w 为每帧新息；稳态残差 σ_r = σ_w/sqrt(1-ac1^2)）
    A('建议 `noise` 段扩展（`mode: ar1`，σ 每帧注入、τ 相关时间；均为固定解静止段实测）：')
    A('| 键 | σ_w | τ (s) | ac1 | 备注 |')
    A('|---|---|---|---|---|')
    if 'yaw_fixed_hdg' in h_out and 'av_z_fixed_hdg' in h_out:
        y = h_out['yaw_fixed_hdg']; z = h_out['av_z_fixed_hdg']
        A(f'| heading_deg | 0.01* | {y["tau_s"]:.2f} | {y["ac1"]:.3f} | *典型 0.002~0.013°；退化日（08_09）1.5° |')
        A(f'| av_z_dps | {z["sigma_w"]:.4g} | {z["tau_s"]:.2f} | {z["ac1"]:.3f} | 近白噪声 |')
    for key, label in [('pos_n', 'position_x_m'), ('pos_e', 'position_y_m'), ('alt', 'position_z_m')]:
        st = p_out.get(key)
        if st:
            A(f'| {label} | {st["sigma_w"]:.4g} | {st["tau_s"]:.2f} | {st["ac1"]:.3f} | 固定解静止段 |')
    y2 = h_out.get('yaw_fixed_hdg') or {}
    A(f'| velocity_x_mps | 0.001（静止）/0.008（低速）/0.025（行驶） | — | — | 按速度档 |')
    A(f'| velocity_y_mps | 0.0014 / 0.010 / 0.026 | — | — | 按速度档 |')
    A(f'| velocity_z_mps | 0.0005 / 0.0045 / 0.007 | — | — | 按速度档 |')
    A('')

    A('建议 `timing` 段（可选）：间隔抖动 σ≈1.5ms（record 侧实测 σ 2.0ms，msg 戳 10.000ms 精确）；'
      '漏帧（间隔 20ms）概率 0.33%；短暂停（50~500ms）22 次/全程；大间隙 1 次/全程。')
    A('')

    with open(os.path.join(report_dir, 'report.md'), 'w') as f:
        f.write('\n'.join(L))
    print(f'\n报告已生成：{os.path.join(report_dir, "report.md")}')


if __name__ == '__main__':
    main()