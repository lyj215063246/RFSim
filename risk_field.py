"""
risk_field.py
=============
风险场（Risk Field）完整实现
支持从 CSV / Excel 导入个性化参数，并提供验证可视化。

导入方法：
python risk_field.py --attr Attr.csv --perc perception.csv --out result.png

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
风险场理论体系
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━═════════════════════════════════════════════════════════════════════════════
参考文献：
  [1] Wang J. et al., "Risk Field Model of Driving and Its Application in
      Modeling Car-Following Behavior", IEEE Trans. ITS, 2021.
  [2] Wang J. et al., "A Risk Field Based Motion Planning Method for
      Multi-Vehicle Interaction", IEEE Trans. ITS, 2024.
  [3] Tan H. et al., "A Unified Risk Field-Based Driving Behavior Model",
      Transportation Research Part C, 2024.

──────────────────────────────────────────────────────────────
一、车辆风险场（Vehicle Risk Field）
──────────────────────────────────────────────────────────────

空间中某查询点 q = (x, y) 受到车辆 i 产生的风险场为：

    R_veh(q) = exp[ −(d_eξ / σ_ξ)² − (d_eη / σ_η)² ]       …… (1)

▶ 局部坐标变换
  将查询点从世界坐标系转入车辆局部坐标系（车头方向为 ξ 轴，右手系）：

      [ξ ]   [ cos ψ   sin ψ ] [ x − x_i ]
      [η ] = [−sin ψ   cos ψ ] [ y − y_i ]                   …… (2)

  其中 ψ 为车辆航向角（与全局 x 轴夹角，逆时针为正）。

▶ 超距（Excess Distance）—— 进入车辆包络后风险才为最大
  d_eξ = max(|ξ| − L/2 , 0)       纵向超出车辆边界的距离      …… (3a)
  d_eη = max(|η| − W/2 , 0)       横向超出车辆边界的距离      …… (3b)

▶ 速度相关衰减长度（Decay Length）
  σ_ξ(v) = α_ξ · v + β_ξ          纵向：随速度增大而延伸      …… (4a)
  σ_η    = β_η                     横向：不随速度变化（固定）  …… (4b)

  参数物理含义：
    α_ξ  [s]   : 纵向速度影响系数，反映"速度越快前方危险区越长"
    β_ξ  [m]   : 纵向基础衰减长度（最小安全跟车距离参考）
    β_η  [m]   : 横向基础衰减长度（车道宽度的约1/2）

▶ 前向/后向不对称性
  行驶中的车辆对前方的威胁大于后方，通过在前方（ξ > 0）额外
  叠加速度分量实现非对称：

    若 ξ > 0：σ_ξ = α_ξ · v + β_ξ        （前方，完整速度影响）
    若 ξ ≤ 0：σ_ξ = α_ξ · v · κ + β_ξ   （后方，缩减系数 κ < 1）  …… (5)

  默认 κ = 0.3，即后方衰减长度约为前方的1/3。

──────────────────────────────────────────────────────────────
二、道路标线风险场（Road Marking Risk Field）
──────────────────────────────────────────────────────────────

道路标线（中心分隔线、车道线、停止线）对越线产生约束风险：

    R_mark(q) = R_max · exp[−(d_mark / β_mark)²]             …… (6)

  d_mark : 查询点 q 到标线的最短距离（点到线段距离）
  β_mark : 标线影响半宽参数（固定 = 0.3 m）
  R_max  : 标线最大风险值（实线 = 0.9，虚线 = 0.3）

──────────────────────────────────────────────────────────────
三、总风险场叠加（T-conorm）
──────────────────────────────────────────────────────────────

将所有风险源的风险场叠加为总风险场，采用 T-conorm（模糊逻辑中的 S-范数）：

    R_total(q) = S_M { R_1(q), R_2(q), ..., R_k(q) }
               = max{ R_1(q), R_2(q), ..., R_k(q) }          …… (7)

  选用最大值法（S_M T-conorm）的理由（参见 [1] Fig.9 分析）：
    • S_M(x, y) = max(x, y)
    • 在两段标线衔接处误差最小，优于 S_P 和 S_L
    • 物理意义：驾驶员所感受到的风险由最危险的单个风险源决定

──────────────────────────────────────────────────────────────
四、基于风险场的驾驶行为控制律
──────────────────────────────────────────────────────────────

驾驶员在行驶中持续感知前方风险 R_curr，并据此调整纵向加速度：

  ① 低风险区（R_curr < R_low）—— 自由加速趋近期望速度：
       a = k_low · (1 − R_curr / R_low) · (v_des − v)        …… (8a)

  ② 过渡区（R_low ≤ R_curr ≤ R_high）—— 维持当前速度：
       a = 0                                                  …… (8b)

  ③ 高风险区（R_curr > R_high）—— 主动减速：
       a = −k_high · (R_curr − R_high)/(1 − R_high) · |a_max|  …… (8c)

  参数来自 CSV AttrParam_List 工作表：
    R_low  = param1  风险低阈值
    R_high = param2  风险高阈值
    k_low  = param3  低风险敏感系数（加速增益）
    k_high = param4  高风险敏感系数（制动增益）

──────────────────────────────────────────────────────────────
五、感知区域（Perception Area）
──────────────────────────────────────────────────────────────

每辆车在不同方向拥有独立感知扇区，每个扇区由三个参数描述：
  [direction, angle, distance]
    direction : 扇区中心方向（与车身 x 轴夹角，右手系，rad）
    angle     : 扇区半角范围（rad）
    distance  : 感知距离（m）

驾驶员仅感知其感知区域内的风险场，区域外的风险对其不可见。
感知区域参数来自 CSV perception 工作表（每3列为一组）。

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""
import sys
import io
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')
sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8')

import os
import math
import csv
import warnings
from typing import List, Dict, Optional, Tuple, Union

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
import matplotlib.patches as mpatches
import matplotlib.transforms as mtransforms
import matplotlib.colors as mcolors
from matplotlib.gridspec import GridSpec
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

try:
    import pandas as pd
    _HAS_PANDAS = True
except ImportError:
    _HAS_PANDAS = False
    warnings.warn("pandas 未安装，仅支持 CSV 文件加载。")

# 将 BHTSDataStruct 所在目录加入搜索路径
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from BHTSDataStruct import (
    XY, XYVVAAYt,
    MovingObject, PerceptionArea,
    RoadMarking, RiskMap,
)


# ════════════════════════════════════════════════════════════
# 0. 全局默认参数
# ════════════════════════════════════════════════════════════

# 车辆风险场衰减参数
DEFAULT_ALPHA_XI   = 0.50   # 纵向速度影响系数 (s)
DEFAULT_BETA_XI    = 3.00   # 纵向基础衰减长度 (m)
DEFAULT_BETA_ETA   = 1.50   # 横向基础衰减长度 (m)
DEFAULT_REAR_KAPPA = 0.30   # 后向衰减缩减系数

# 标线风险参数
MARKING_BETA       = 0.30   # 标线影响半宽 (m)
MARKING_RISK_SOLID = 0.90   # 实线最大风险
MARKING_RISK_DASH  = 0.30   # 虚线最大风险

# 驾驶行为默认参数
DEFAULT_R_LOW   = 0.15
DEFAULT_R_HIGH  = 0.55
DEFAULT_K_LOW   = 1.20
DEFAULT_K_HIGH  = 2.50

# 风险图默认分辨率
DEFAULT_GRID_RES = 0.25     # m/格

# 默认感知区域（前、后、左、右）
DEFAULT_PERCEPTION = [
    PerceptionArea(direction=0.0,       angle=math.radians(60), distance=80.0),
    PerceptionArea(direction=math.pi,   angle=math.radians(45), distance=20.0),
    PerceptionArea(direction= math.pi/2, angle=math.radians(30), distance=8.0),
    PerceptionArea(direction=-math.pi/2, angle=math.radians(30), distance=8.0),
]

# 道路几何（国标，用于路网标线生成和验证图绘制）
MOTOR_LANE_W    = 3.75   # 机动车道宽 (m)
NONMOTOR_LANE_W = 2.50   # 非机动车道宽 (m)
NUM_MOTOR_LANES = 3      # 每方向机动车道数
# 每方向路半宽 = 3×3.75 + 2.5 = 13.75 m
ROAD_HALF = NUM_MOTOR_LANES * MOTOR_LANE_W + NONMOTOR_LANE_W   # 13.75 m


# ════════════════════════════════════════════════════════════
# 1. CSV / Excel 参数加载
# ════════════════════════════════════════════════════════════

class RiskParamLoader:
    """
    从 CSV 或 Excel 文件加载风险场参数。

    支持两类工作表（或两个独立 CSV 文件）：
      • AttrParam_List : 风险阈值与敏感系数
      • perception     : 各方向感知区域

    用法示例
    --------
    loader = RiskParamLoader()
    loader.load_xlsx("vehicles.xlsx")          # 同时加载两张表
    # 或分别加载
    loader.load_attr_csv("attr_params.csv")
    loader.load_perception_csv("perception.csv")

    attr   = loader.get_attr(vehicle_id)       # → List[float]
    percs  = loader.get_perception(vehicle_id) # → List[PerceptionArea]
    """

    def __init__(self):
        # {vehicle_id: [param1, param2, ..., param15]}
        self._attr:  Dict[int, List[float]] = {}
        # {vehicle_id: [PerceptionArea, ...]}
        self._perc:  Dict[int, List[PerceptionArea]] = {}

    # ── 加载 Excel（含两个工作表） ──────────────────────────

    def load_xlsx(self, filepath: str):
        """加载 xlsx 文件，自动读取 AttrParam_List 和 perception 工作表。"""
        if not _HAS_PANDAS:
            raise ImportError("需要 pandas 才能读取 xlsx 文件。")
        if not os.path.isfile(filepath):
            raise FileNotFoundError(f"文件不存在: {filepath}")

        xl = pd.ExcelFile(filepath)
        sheets = xl.sheet_names

        if "AttrParam_List" in sheets:
            df_attr = xl.parse("AttrParam_List")
            self._parse_attr_df(df_attr)
            print(f"[ParamLoader] AttrParam_List 已加载：{len(self._attr)} 条记录")

        if "perception" in sheets:
            df_perc = xl.parse("perception")
            self._parse_perc_df(df_perc)
            print(f"[ParamLoader] perception 已加载：{len(self._perc)} 条记录")

    # ── 加载独立 CSV ────────────────────────────────────────

    def load_attr_csv(self, filepath: str):
        """
        加载 AttrParam_List CSV。
        格式：VehicleID, param1, param2, ..., param15
        """
        if not os.path.isfile(filepath):
            raise FileNotFoundError(f"文件不存在: {filepath}")
        if _HAS_PANDAS:
            df = pd.read_csv(filepath)
            self._parse_attr_df(df)
        else:
            with open(filepath, newline="", encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    self._parse_attr_row(row)
        print(f"[ParamLoader] AttrParam CSV 已加载：{len(self._attr)} 条记录")

    def load_perception_csv(self, filepath: str):
        """
        加载 perception CSV。
        格式：VehicleID, param1(dir), param2(angle), param3(dist), param4...
        每 3 列构成一个感知区域，最多支持任意组数。
        """
        if not os.path.isfile(filepath):
            raise FileNotFoundError(f"文件不存在: {filepath}")
        if _HAS_PANDAS:
            df = pd.read_csv(filepath)
            self._parse_perc_df(df)
        else:
            with open(filepath, newline="", encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    self._parse_perc_row(row)
        print(f"[ParamLoader] Perception CSV 已加载：{len(self._perc)} 条记录")

    # ── 内部解析 ────────────────────────────────────────────

    def _parse_attr_df(self, df):
        """pandas DataFrame → self._attr"""
        for _, row in df.iterrows():
            self._parse_attr_row(dict(row))

    def _parse_attr_row(self, row: dict):
        """单行 AttrParam 解析"""
        try:
            vid = int(float(row.get("VehicleID", row.get("vehicleid",
                          row.get("vehicle_id", list(row.values())[0])))))
        except (ValueError, IndexError):
            return

        params = []
        for i in range(1, 16):
            key = f"param{i}"
            val = row.get(key, row.get(f"Param{i}", None))
            if val is None or (isinstance(val, float) and math.isnan(val)):
                params.append(self._default_attr(i))
            else:
                try:
                    params.append(float(val))
                except (ValueError, TypeError):
                    params.append(self._default_attr(i))
        self._attr[vid] = params

    def _parse_perc_df(self, df):
        """pandas DataFrame → self._perc"""
        for _, row in df.iterrows():
            self._parse_perc_row(dict(row))

    def _parse_perc_row(self, row: dict):
        """单行 perception 解析"""
        try:
            vid = int(float(row.get("VehicleID", row.get("vehicleid",
                          row.get("vehicle_id", list(row.values())[0])))))
        except (ValueError, IndexError):
            return

        areas: List[PerceptionArea] = []
        col_vals = list(row.values())[1:]   # 跳过 VehicleID

        # 每 3 个值构成一组 [direction, angle, distance]
        for g in range(len(col_vals) // 3):
            base = g * 3
            try:
                direction = float(col_vals[base])
                angle     = float(col_vals[base + 1])
                distance  = float(col_vals[base + 2])
                if math.isnan(direction) or math.isnan(distance):
                    continue
                areas.append(PerceptionArea(
                    direction=direction,
                    angle=angle,
                    distance=distance,
                ))
            except (ValueError, TypeError, IndexError):
                continue

        if areas:
            self._perc[vid] = areas

    @staticmethod
    def _default_attr(index: int) -> float:
        """AttrParam 第 index 个参数（1-based）的默认值"""
        defaults = {1: DEFAULT_R_LOW, 2: DEFAULT_R_HIGH,
                    3: DEFAULT_K_LOW,  4: DEFAULT_K_HIGH}
        return defaults.get(index, 0.0)

    # ── 对外查询接口 ────────────────────────────────────────

    def get_attr(self, vid: int,
                 driver_type: int = 0) -> List[float]:
        """
        获取车辆风险属性参数。
        若无对应记录，依据 driver_type 返回预设：
          0 = 普通，1 = 激进，2 = 保守
        """
        if vid in self._attr:
            p = self._attr[vid][:]
            while len(p) < 4:
                p.append(self._default_attr(len(p) + 1))
            return p
        presets = {
            0: [DEFAULT_R_LOW,  DEFAULT_R_HIGH, DEFAULT_K_LOW,  DEFAULT_K_HIGH],
            1: [0.25, 0.75, 0.80, 1.80],   # 激进
            2: [0.10, 0.40, 1.50, 3.50],   # 保守
        }
        return presets.get(driver_type, presets[0])[:]

    def get_perception(self, vid: int,
                       driver_type: int = 0) -> List[PerceptionArea]:
        """
        获取车辆感知区域列表。
        若无对应记录，依据 driver_type 返回预设：
          0 = 标准，1 = 扩展前向，2 = 受限
        """
        if vid in self._perc:
            return self._perc[vid]
        presets = {
            0: DEFAULT_PERCEPTION,
            1: [PerceptionArea(0.0, math.radians(60), 120.0),
                PerceptionArea(math.pi, math.radians(45), 20.0)],
            2: [PerceptionArea(0.0, math.radians(45), 40.0)],
        }
        return presets.get(driver_type, presets[0])

    def summary(self):
        """打印已加载参数摘要"""
        print(f"\n{'═'*55}")
        print(f"  RiskParamLoader 参数摘要")
        print(f"{'─'*55}")
        print(f"  AttrParam 记录数 : {len(self._attr)}")
        print(f"  Perception 记录数: {len(self._perc)}")
        if self._attr:
            print(f"\n  AttrParam 样本（前5条）：")
            print(f"  {'VID':>5} {'R_low':>8} {'R_high':>8} "
                  f"{'k_low':>8} {'k_high':>8}")
            for vid, p in list(self._attr.items())[:5]:
                print(f"  {vid:>5} {p[0]:>8.3f} {p[1]:>8.3f} "
                      f"{p[2]:>8.3f} {p[3]:>8.3f}")
        if self._perc:
            print(f"\n  Perception 样本（前3条）：")
            for vid, areas in list(self._perc.items())[:3]:
                print(f"  VID={vid} : {len(areas)} 个感知区域")
                for i, a in enumerate(areas):
                    print(f"    [{i}] dir={math.degrees(a.direction):.1f}° "
                          f"angle=±{math.degrees(a.angle/2):.1f}° "
                          f"dist={a.distance:.1f}m")
        print(f"{'═'*55}\n")


# ════════════════════════════════════════════════════════════
# 2. 单辆车风险场（向量化）
# ════════════════════════════════════════════════════════════

def vehicle_risk_field(
    query_x: Union[float, np.ndarray],
    query_y: Union[float, np.ndarray],
    veh: MovingObject,
    alpha_xi:   float = DEFAULT_ALPHA_XI,
    beta_xi:    float = DEFAULT_BETA_XI,
    beta_eta:   float = DEFAULT_BETA_ETA,
    rear_kappa: float = DEFAULT_REAR_KAPPA,
) -> Union[float, np.ndarray]:
    """
    计算车辆 veh 在空间点 (query_x, query_y) 产生的风险场值。

    支持标量输入（单点）和 NumPy 数组输入（网格化批量计算）。

    Parameters
    ----------
    query_x, query_y : 查询点世界坐标（标量或 ndarray）
    veh              : 产生风险场的车辆（MovingObject）
    alpha_xi         : 纵向速度影响系数 (s)  —— 公式 (4a) 参数
    beta_xi          : 纵向基础衰减长度 (m)  —— 公式 (4a) 参数
    beta_eta         : 横向基础衰减长度 (m)  —— 公式 (4b) 参数
    rear_kappa       : 后向衰减缩减系数       —— 公式 (5) 参数

    Returns
    -------
    风险值 R ∈ [0, 1]，与输入形状相同
    """
    pos   = veh.position
    yaw   = pos.yaw
    cx, cy = pos.x, pos.y
    vx, vy = pos.Vx, pos.Vy
    speed  = math.hypot(vx, vy)

    # ── 步骤1：坐标变换 —— 公式 (2) ─────────────────────────
    dx = query_x - cx
    dy = query_y - cy
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    xi  =  dx * cos_y + dy * sin_y    # 纵向（沿车头方向）
    eta = -dx * sin_y + dy * cos_y    # 横向（右手系）

    # ── 步骤2：超距计算 —— 公式 (3) ─────────────────────────
    d_exi = np.maximum(np.abs(xi)  - veh.Length / 2, 0.0)
    d_eta = np.maximum(np.abs(eta) - veh.Width  / 2, 0.0)

    # ── 步骤3：速度相关衰减长度 —— 公式 (4)(5) ──────────────
    # 前向完整速度延伸，后向缩减
    if isinstance(xi, np.ndarray):
        front_mask   = xi > 0
        speed_factor = np.where(front_mask, speed, speed * rear_kappa)
    else:
        speed_factor = speed if xi > 0 else speed * rear_kappa

    sigma_xi  = alpha_xi * speed_factor + beta_xi
    sigma_eta = beta_eta    # 横向不随速度变化

    # ── 步骤4：高斯衰减 —— 公式 (1) ─────────────────────────
    term_xi  = d_exi  / (sigma_xi  + 1e-12)
    term_eta = d_eta  / (sigma_eta + 1e-12)
    risk = np.exp(-(term_xi ** 2 + term_eta ** 2))

    return np.clip(risk, 0.0, 1.0)


# ════════════════════════════════════════════════════════════
# 3. 道路标线风险场
# ════════════════════════════════════════════════════════════

def _point_to_segment_dist_grid(
    px: np.ndarray, py: np.ndarray,
    ax: float, ay: float,
    bx: float, by: float,
) -> np.ndarray:
    """（向量化）查询点网格到线段 AB 的最短距离"""
    abx, aby = bx - ax, by - ay
    ab2 = abx * abx + aby * aby + 1e-12
    t = np.clip(((px - ax) * abx + (py - ay) * aby) / ab2, 0.0, 1.0)
    cx_ = ax + t * abx
    cy_ = ay + t * aby
    return np.hypot(px - cx_, py - cy_)


def marking_risk_field(
    query_x: np.ndarray,
    query_y: np.ndarray,
    markings: List[RoadMarking],
    beta_mark: float = MARKING_BETA,
) -> np.ndarray:
    """
    计算所有道路标线在网格点上产生的风险场，取 T-conorm（最大值）叠加。

    公式 (6): R_mark(q) = R_max · exp[−(d_mark / β_mark)²]
    """
    grid = np.zeros_like(query_x, dtype=np.float32)
    for mark in markings:
        pts = mark.MarkingPoints
        if len(pts) < 2:
            continue
        for i in range(len(pts) - 1):
            d = _point_to_segment_dist_grid(
                query_x, query_y,
                pts[i].x, pts[i].y,
                pts[i + 1].x, pts[i + 1].y,
            )
            r = mark.MaxRisk * np.exp(-((d / beta_mark) ** 2))
            grid = np.maximum(grid, r)
    return grid


# ════════════════════════════════════════════════════════════
# 4. 全局风险图构建（T-conorm 叠加）
# ════════════════════════════════════════════════════════════

class RiskFieldEngine:
    """
    风险场引擎：统一管理参数加载、风险图构建、感知风险查询与控制律计算。

    用法示例
    --------
    engine = RiskFieldEngine(resolution=0.5)
    engine.param_loader.load_xlsx("vehicles.xlsx")
    engine.set_markings(build_intersection_markings())

    # 每个仿真步：
    risk_map = engine.build_risk_map(vehicles, min_x, max_x, min_y, max_y)
    a = engine.compute_acceleration(vid=1, current_risk=0.6, v=10.0, v_des=11.0)
    """

    def __init__(self, resolution: float = DEFAULT_GRID_RES):
        self.resolution   = resolution
        self.param_loader = RiskParamLoader()
        self.markings:    List[RoadMarking] = []

    def set_markings(self, markings: List[RoadMarking]):
        self.markings = markings

    def build_risk_map(
        self,
        vehicles: List[MovingObject],
        min_x: float, max_x: float,
        min_y: float, max_y: float,
    ) -> RiskMap:
        """
        构建全局风险地图。

        算法流程：
          1. 建立采样网格（x, y 均匀采样）
          2. 对每辆车调用 vehicle_risk_field()（NumPy 向量化）
          3. 对每段标线调用 marking_risk_field()
          4. 全局 T-conorm：grid = max(grid_veh, grid_mark)
          5. 计算期望/可接受风险区域掩码

        Parameters
        ----------
        vehicles    : 当前帧所有车辆
        min_x/max_x/min_y/max_y : 地图范围（m）

        Returns
        -------
        RiskMap（含 query_risk 方法）
        """
        res = self.resolution
        cols = max(2, int((max_x - min_x) / res) + 1)
        rows = max(2, int((max_y - min_y) / res) + 1)

        xs = np.linspace(min_x, max_x, cols)
        ys = np.linspace(min_y, max_y, rows)
        XX, YY = np.meshgrid(xs, ys)

        grid = np.zeros((rows, cols), dtype=np.float32)

        # ── 车辆风险场 ──────────────────────────────────────
        for veh in vehicles:
            # 从 param_loader 获取个性化衰减参数
            # （若未通过 CSV 覆盖，使用默认值）
            r_veh = vehicle_risk_field(XX, YY, veh).astype(np.float32)
            grid = np.maximum(grid, r_veh)   # T-conorm：最大值叠加

        # ── 标线风险场 ──────────────────────────────────────
        if self.markings:
            r_mark = marking_risk_field(XX, YY, self.markings).astype(np.float32)
            grid = np.maximum(grid, r_mark)  # T-conorm

        # ── 期望/可接受区域掩码（来自各车辆自身阈值的均值） ─
        r_low  = DEFAULT_R_LOW
        r_high = DEFAULT_R_HIGH
        if vehicles:
            attrs = [self.param_loader.get_attr(v.ID) for v in vehicles]
            r_low  = float(np.mean([a[0] for a in attrs]))
            r_high = float(np.mean([a[1] for a in attrs]))

        expected_area   = grid <= r_low
        acceptable_area = grid <= r_high

        return RiskMap(
            risk_grid=np.clip(grid, 0.0, 1.0),
            min_x=min_x, max_x=max_x,
            min_y=min_y, max_y=max_y,
            grid_resolution=res,
            expected_risk_area=expected_area,
            acceptable_risk_area=acceptable_area,
            risk_paths={},
        )

    # ── 感知风险查询 ─────────────────────────────────────────

    def sense_perceived_risk(
        self,
        veh_id:       int,
        position:     XYVVAAYt,
        risk_map:     RiskMap,
        sample_n:     int = 6,
    ) -> float:
        """
        在感知区域内采样，返回感知到的最大风险值。

        仅对覆盖"前方"（direction ∈ (−π/2, π/2)）的感知扇区采样，
        以模拟驾驶员主要关注前方的行为。

        Parameters
        ----------
        veh_id   : 车辆 ID（用于从 param_loader 获取感知参数）
        position : 车辆当前运动状态
        risk_map : 当前风险图
        sample_n : 每个扇区的径向采样点数
        """
        areas = self.param_loader.get_perception(veh_id)
        yaw   = position.yaw
        max_r = 0.0

        for area in areas:
            world_center = yaw + area.direction
            # 角度均匀采样：中心方向左右各 angle/2
            for ai in range(3):                            # 3 个角度方向
                ang_off = (ai - 1) * (area.angle / 2)
                world_ang = world_center + ang_off
                for si in range(1, sample_n + 1):          # 径向采样
                    dist = area.distance * si / sample_n
                    qx = position.x + dist * math.cos(world_ang)
                    qy = position.y + dist * math.sin(world_ang)
                    r  = risk_map.query_risk(qx, qy)
                    max_r = max(max_r, r)
                    if max_r >= 0.999:
                        return max_r
        return max_r

    # ── 控制律计算 —— 公式 (8) ──────────────────────────────

    def compute_acceleration(
        self,
        vid:           int,
        current_risk:  float,
        v:             float,   # 当前速度 (m/s)
        v_des:         float,   # 期望速度 (m/s)
        a_max:         float = 3.0,
        a_min:         float = -6.0,
    ) -> float:
        """
        基于风险场的纵向加速度控制律（公式 8a/8b/8c）。

        Returns
        -------
        纵向加速度 a (m/s²)，已限幅至 [a_min, a_max]
        """
        attr   = self.param_loader.get_attr(vid)
        r_low  = attr[0]
        r_high = attr[1]
        k_low  = attr[2]
        k_high = attr[3]

        R = float(np.clip(current_risk, 0.0, 1.0))

        if R < r_low:
            # 公式 (8a)：低风险区 —— 缓加速
            a = k_low * (1.0 - R / (r_low + 1e-12)) * (v_des - v)
        elif R <= r_high:
            # 公式 (8b)：过渡区 —— 维持
            a = 0.0
        else:
            # 公式 (8c)：高风险区 —— 主动减速
            normalized = (R - r_high) / (1.0 - r_high + 1e-12)
            a = -k_high * normalized * abs(a_min)

        return float(np.clip(a, a_min, a_max))


# ════════════════════════════════════════════════════════════
# 5. 路网标线生成（双向八车道十字路口）
# ════════════════════════════════════════════════════════════

def build_intersection_markings(
    approach_len: float = 60.0,
) -> List[RoadMarking]:
    """
    生成双向八车道十字路口路网的道路标线点集。

    道路结构（以路口中心为原点）：
      每方向 4 车道 = 3 机动车道（左转/直行/右转）+ 1 非机动车道
      车道宽：机动 3.75m，非机动 2.5m
      每方向路半宽：3×3.75 + 2.5 = 13.75m

    标线类型：
      实线（type=1）：中心线、外边界、停止线  MaxRisk=0.9
      虚线（type=0）：车道分割线              MaxRisk=0.3

    Parameters
    ----------
    approach_len : 止停线到外端的路段长度 (m)

    Returns
    -------
    List[RoadMarking]
    """
    markings: List[RoadMarking] = []
    S  = ROAD_HALF            # 止停线到路口中心距离 = 13.75 m
    L  = S + approach_len     # 外端到路口中心距离

    mid = []   # 收集标线，统一编号

    def seg(pts, max_risk, line_type):
        mid.append(RoadMarking(
            ID=len(mid) + 1,
            type=line_type,
            MaxRisk=max_risk,
            MarkingPoints=[XY(p[0], p[1]) for p in pts],
        ))

    # ── 道路中心双黄实线 ───────────────────────────────────
    # NS 方向中心线（沿 x=0 贯穿全路）
    seg([(0, -L), (0, L)], MARKING_RISK_SOLID, 1)
    # EW 方向中心线（沿 y=0）
    seg([(-L, 0), (L, 0)], MARKING_RISK_SOLID, 1)

    # ── 机动车道分割虚线 ────────────────────────────────────
    # NS 方向：NB 侧（x>0）两条内部分割线
    for lane_idx in [1, 2]:
        x = lane_idx * MOTOR_LANE_W    # 3.75, 7.5 m
        seg([(x, -L), (x, -S)], MARKING_RISK_DASH, 0)
        seg([(x,  S), (x,  L)], MARKING_RISK_DASH, 0)
    # NS 方向：SB 侧（x<0）
    for lane_idx in [1, 2]:
        x = -lane_idx * MOTOR_LANE_W
        seg([(x, -L), (x, -S)], MARKING_RISK_DASH, 0)
        seg([(x,  S), (x,  L)], MARKING_RISK_DASH, 0)

    # EW 方向：EB 侧（y<0）两条内部分割线
    for lane_idx in [1, 2]:
        y = -lane_idx * MOTOR_LANE_W
        seg([(-L, y), (-S, y)], MARKING_RISK_DASH, 0)
        seg([( S, y), ( L, y)], MARKING_RISK_DASH, 0)
    # EW 方向：WB 侧（y>0）
    for lane_idx in [1, 2]:
        y = lane_idx * MOTOR_LANE_W
        seg([(-L, y), (-S, y)], MARKING_RISK_DASH, 0)
        seg([( S, y), ( L, y)], MARKING_RISK_DASH, 0)

    # ── 机动车/非机动车分割实线 ─────────────────────────────
    xm_nb =  3 * MOTOR_LANE_W    # +11.25 m
    xm_sb = -3 * MOTOR_LANE_W    # -11.25 m
    for x in [xm_nb, xm_sb]:
        seg([(x, -L), (x, -S)], MARKING_RISK_SOLID, 1)
        seg([(x,  S), (x,  L)], MARKING_RISK_SOLID, 1)
    ym_eb = -3 * MOTOR_LANE_W
    ym_wb =  3 * MOTOR_LANE_W
    for y in [ym_eb, ym_wb]:
        seg([(-L, y), (-S, y)], MARKING_RISK_SOLID, 1)
        seg([( S, y), ( L, y)], MARKING_RISK_SOLID, 1)

    # ── 道路外边界实线 ──────────────────────────────────────
    ro = ROAD_HALF               # 13.75 m
    for x in [ro, -ro]:
        seg([(x, -L), (x, -S)], MARKING_RISK_SOLID, 1)
        seg([(x,  S), (x,  L)], MARKING_RISK_SOLID, 1)
    for y in [ro, -ro]:
        seg([(-L, y), (-S, y)], MARKING_RISK_SOLID, 1)
        seg([( S, y), ( L, y)], MARKING_RISK_SOLID, 1)

    # ── 停止线（路口四侧，横向实线）────────────────────────
    # NB 进口停止线：y = −S，x ∈ [0, +ro]
    seg([(0, -S), (ro, -S)], MARKING_RISK_SOLID * 0.7, 1)
    # SB 进口停止线：y = +S，x ∈ [−ro, 0]
    seg([(-ro,  S), (0,  S)], MARKING_RISK_SOLID * 0.7, 1)
    # EB 进口停止线：x = −S，y ∈ [−ro, 0]
    seg([(-S, -ro), (-S, 0)], MARKING_RISK_SOLID * 0.7, 1)
    # WB 进口停止线：x = +S，y ∈ [0, +ro]
    seg([( S, 0),  ( S, ro)], MARKING_RISK_SOLID * 0.7, 1)

    return mid


# ════════════════════════════════════════════════════════════
# 6. 样本参数 CSV 生成（供测试使用）
# ════════════════════════════════════════════════════════════

def generate_sample_csvs(output_dir: str = "sample_params"):
    """
    生成示例参数 CSV 文件，可直接用于 RiskParamLoader。

    生成文件：
      sample_params/attr_params.csv      → AttrParam_List 格式
      sample_params/perception.csv       → perception 格式
    """
    os.makedirs(output_dir, exist_ok=True)

    # AttrParam_List
    attr_path = os.path.join(output_dir, "attr_params.csv")
    with open(attr_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        header = ["VehicleID"] + [f"param{i}" for i in range(1, 16)]
        w.writerow(header)
        # 普通驾驶员 1-10
        for vid in range(1, 11):
            row = [vid, 0.15, 0.55, 1.20, 2.50] + [0.0] * 11
            w.writerow(row)
        # 激进驾驶员 11-15
        for vid in range(11, 16):
            row = [vid, 0.25, 0.75, 0.80, 1.80] + [0.0] * 11
            w.writerow(row)
        # 保守驾驶员 16-20
        for vid in range(16, 21):
            row = [vid, 0.10, 0.40, 1.50, 3.50] + [0.0] * 11
            w.writerow(row)
    print(f"[SampleGen] 已生成: {attr_path}")

    # perception（每3列一组：dir, angle, dist）
    perc_path = os.path.join(output_dir, "perception.csv")
    with open(perc_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        header = ["VehicleID"] + [f"param{i}" for i in range(1, 10)]
        w.writerow(header)
        for vid in range(1, 21):
            row = [
                vid,
                round(0.0, 4),                  # 前方方向 (0 rad)
                round(math.radians(60), 4),      # 前方角度范围
                80.0,                            # 前方感知距离
                round(math.pi, 4),               # 后方方向
                round(math.radians(45), 4),      # 后方角度范围
                20.0,                            # 后方感知距离
                round(math.pi / 2, 4),           # 左方方向
                round(math.radians(30), 4),      # 左方角度范围
                8.0,                             # 左方感知距离
            ]
            w.writerow(row)
    print(f"[SampleGen] 已生成: {perc_path}")
    return attr_path, perc_path


# ════════════════════════════════════════════════════════════
# 7. 验证可视化（完整测试图）
# ════════════════════════════════════════════════════════════

def _make_test_vehicle(
    vid: int, x: float, y: float, yaw: float,
    speed: float, length: float = 4.5, width: float = 1.8,
) -> MovingObject:
    """快速构建测试车辆"""
    vx = speed * math.cos(yaw)
    vy = speed * math.sin(yaw)
    return MovingObject(
        ID=vid, Length=length, Width=width,
        type=0, maxSpeed=20.0, desireSpeed=min(speed + 2, 20.0),
        minAccelerate=-6.0, maxAccelerate=3.0,
        attr_param=[DEFAULT_R_LOW, DEFAULT_R_HIGH, DEFAULT_K_LOW, DEFAULT_K_HIGH],
        position=XYVVAAYt(x=x, y=y, Vx=vx, Vy=vy, ax=0, ay=0, yaw=yaw, t=0),
        PredictedPos=[],
    )


def _draw_intersection_roads(ax: plt.Axes, approach: float = 60.0):
    """在 Axes 上绘制双向八车道十字路口路网底图"""
    S  = ROAD_HALF
    L  = S + approach
    rh = ROAD_HALF

    # 路面灰色填充
    road_kw = dict(color="#303030", zorder=1)
    ax.fill_between([-rh, rh], [-L, -L], [L, L], **road_kw)
    ax.fill_betweenx([-rh, rh], [-L, L], **road_kw)

    # ── 车道线 ─────────────────────────────────────────────
    # 中心双黄线
    for off in [-0.12, 0.12]:
        ax.axhline(off, color="#FFD700", lw=1.8, zorder=5)
        ax.axvline(off, color="#FFD700", lw=1.8, zorder=5)

    dash_kw   = dict(color="white", lw=0.9, ls="--", dashes=(6, 6), zorder=4, alpha=0.75)
    solid_kw  = dict(color="white", lw=1.2, zorder=5, alpha=0.85)
    nonmot_kw = dict(color="#66ccff", lw=1.2, zorder=5, alpha=0.75)

    # NS 方向车道线（NB侧 x>0，SB侧 x<0）
    for sign in [1, -1]:
        for li in [1, 2]:
            x = sign * li * MOTOR_LANE_W
            for ylo, yhi in [(-L, -S), (S, L)]:
                ax.plot([x, x], [ylo, yhi], **dash_kw)
        # 机动/非机动分割（实线，蓝色）
        x = sign * 3 * MOTOR_LANE_W
        for ylo, yhi in [(-L, -S), (S, L)]:
            ax.plot([x, x], [ylo, yhi], **nonmot_kw)
        # 道路外边界
        x = sign * rh
        for ylo, yhi in [(-L, -S), (S, L)]:
            ax.plot([x, x], [ylo, yhi], **solid_kw)

    # EW 方向车道线（EB侧 y<0，WB侧 y>0）
    for sign in [-1, 1]:
        for li in [1, 2]:
            y = sign * li * MOTOR_LANE_W
            for xlo, xhi in [(-L, -S), (S, L)]:
                ax.plot([xlo, xhi], [y, y], **dash_kw)
        y = sign * 3 * MOTOR_LANE_W
        for xlo, xhi in [(-L, -S), (S, L)]:
            ax.plot([xlo, xhi], [y, y], **nonmot_kw)
        y = sign * rh
        for xlo, xhi in [(-L, -S), (S, L)]:
            ax.plot([xlo, xhi], [y, y], **solid_kw)

    # 停止线（白色粗线）
    stop_kw = dict(color="white", lw=2.5, zorder=6)
    ax.plot([0, rh], [-S, -S], **stop_kw)    # NB
    ax.plot([-rh, 0], [S, S], **stop_kw)     # SB
    ax.plot([-S, -S], [-rh, 0], **stop_kw)   # EB
    ax.plot([S, S], [0, rh], **stop_kw)      # WB

    # 路口框（虚线提示）
    rect = mpatches.Rectangle((-S, -S), 2*S, 2*S,
                               lw=1, ec="#888", fc="none", ls=":", zorder=6)
    ax.add_patch(rect)


def _draw_vehicle_box(ax: plt.Axes, veh: MovingObject,
                       color: str = "#4a90d9", alpha: float = 0.9,
                       label: bool = True):
    """在 Axes 上绘制车辆 OBB 矩形"""
    p = veh.position
    L, W = veh.Length / 2, veh.Width / 2
    box = FancyBboxPatch((-L, -W), veh.Length, veh.Width,
                          boxstyle="round,pad=0.08",
                          fc=color, ec="white", lw=1.0,
                          alpha=alpha, zorder=12)
    t = mtransforms.Affine2D().rotate(p.yaw).translate(p.x, p.y) + ax.transData
    box.set_transform(t)
    ax.add_patch(box)
    # 车头方向指示线
    hx = p.x + L * 0.9 * math.cos(p.yaw)
    hy = p.y + L * 0.9 * math.sin(p.yaw)
    ax.plot([p.x, hx], [p.y, hy], color="white", lw=1.2, zorder=13)
    if label:
        ax.text(p.x, p.y, str(veh.ID), ha="center", va="center",
                color="white", fontsize=6, fontweight="bold", zorder=14)


def _draw_perception_sectors(ax: plt.Axes, veh: MovingObject,
                               areas: List[PerceptionArea],
                               color: str = "#00ff88"):
    """绘制感知扇区"""
    p = veh.position
    for area in areas:
        world_dir = p.yaw + area.direction
        start_deg = math.degrees(world_dir - area.angle / 2)
        width_deg = math.degrees(area.angle)
        wedge = mpatches.Wedge(
            center=(p.x, p.y),
            r=area.distance,
            theta1=start_deg, theta2=start_deg + width_deg,
            fc=color, alpha=0.08, ec=color, lw=0.6, zorder=8,
        )
        ax.add_patch(wedge)


def generate_verification_figure(
    save_path: str = "risk_field_verification.png",
    approach_len: float = 50.0,
    grid_res: float = 0.4,
    attr_csv: str = "",
    perc_csv: str = "",
):
    """
    生成完整的风险场验证图（2×3 布局，共 6 个子图）。

    子图说明
    --------
    (a) 单车风险场热力图（v=10m/s 向东）
        展示 T-conorm 前的基础风险场形态，验证公式(1)~(5)

    (b) 速度影响：不同速度下纵向风险剖面（η=0）
        验证 σ_ξ 随速度线性增大（公式 4a/5）

    (c) 横向风险剖面（ξ=车辆前沿+1m）
        验证 β_η 决定车道宽度内的风险分布

    (d) 多车 T-conorm 叠加（路口场景）
        展示 S_M T-conorm 的最大值叠加，验证公式(7)

    (e) 道路标线风险场 + 叠加后全局风险场
        验证标线风险（公式6）与 T-conorm 叠加

    (f) 控制律：不同驾驶员类型的加速度–风险曲线
        验证三段式控制律（公式 8a/8b/8c）

    Parameters
    ----------
    save_path   : 输出图片路径
    approach_len: 进口道长度（m）
    grid_res    : 风险图网格分辨率（m）
    attr_csv    : AttrParam CSV 路径（可选，''表示使用默认）
    perc_csv    : Perception CSV 路径（可选，''表示使用默认）
    """

    # ── 初始化引擎与参数 ────────────────────────────────────
    engine = RiskFieldEngine(resolution=grid_res)
    if attr_csv and os.path.isfile(attr_csv):
        engine.param_loader.load_attr_csv(attr_csv)
    if perc_csv and os.path.isfile(perc_csv):
        engine.param_loader.load_perception_csv(perc_csv)
    engine.param_loader.summary()

    markings = build_intersection_markings(approach_len)
    engine.set_markings(markings)

    APPROACH = approach_len
    S  = ROAD_HALF
    MAP_LIM = S + APPROACH
    ROAD_C  = "#303030"

    # ── 构建验证场景（若干测试车辆） ───────────────────────
    PI = math.pi
    # NB 直行车辆（向北，x = ST_OFFSET = 5.625m，在止停线前）
    v1 = _make_test_vehicle(1,  x= 5.625, y=-20.0, yaw=PI/2,  speed=10.0)
    # SB 直行车辆（向南）
    v2 = _make_test_vehicle(2,  x=-5.625, y= 25.0, yaw=-PI/2, speed= 8.0)
    # EB 直行车辆（向东）
    v3 = _make_test_vehicle(3,  x=-30.0,  y=-5.625, yaw=0.0,  speed=12.0)
    # WB 左转车辆（向西，已进入路口）
    v4 = _make_test_vehicle(4,  x=  8.0,  y= 5.625, yaw= PI,  speed= 5.0)
    # NB 右转车辆（在止停线前等待）
    v5 = _make_test_vehicle(5,  x= 9.375, y=-16.0,  yaw=PI/2, speed= 4.0)

    test_vehicles = [v1, v2, v3, v4, v5]

    # ── 构建全局风险图 ──────────────────────────────────────
    risk_map = engine.build_risk_map(
        test_vehicles, -MAP_LIM, MAP_LIM, -MAP_LIM, MAP_LIM)

    # ── 网格用于单车剖面分析 ────────────────────────────────
    xi_range  = np.linspace(-25.0, 45.0, 400)
    eta_range = np.linspace(-8.0,   8.0, 300)
    speeds_test = [0, 5, 10, 15, 20]
    speed_colors = ["#00ff88", "#88ff44", "#ffcc00", "#ff6600", "#ff2222"]

    # ── 绘图 ────────────────────────────────────────────────
    fig = plt.figure(figsize=(20, 16), facecolor="#0e0e0e")
    gs  = GridSpec(2, 3, figure=fig, hspace=0.38, wspace=0.32,
                   left=0.06, right=0.97, top=0.93, bottom=0.06)

    TITLE_KW = dict(color="white", fontsize=11, pad=8, fontweight="bold")
    LABEL_KW = dict(color="#cccccc", fontsize=9)
    TICK_KW  = dict(colors="#aaaaaa")
    CMAP_RF  = plt.cm.RdYlGn_r

    fig.suptitle(
        "风险场理论验证图 — 双向八车道十字路口仿真\n"
        "Risk Field Theory Verification — 8-Lane Signalized Intersection",
        color="white", fontsize=14, fontweight="bold", y=0.97,
    )

    # ═══════════════════════════════════════════════
    # 子图 (a): 单车风险场热力图
    # ═══════════════════════════════════════════════
    ax_a = fig.add_subplot(gs[0, 0])
    ax_a.set_facecolor("#141414")
    ax_a.set_title("(a) 单车风险场分布（v=10m/s，向东）", **TITLE_KW)

    xr_a = np.linspace(-30, 50, 320)
    yr_a = np.linspace(-18, 18, 180)
    XX_a, YY_a = np.meshgrid(xr_a, yr_a)
    v_single = _make_test_vehicle(99, 0, 0, 0.0, 10.0)
    ZZ_a = vehicle_risk_field(XX_a, YY_a, v_single).astype(float)

    im_a = ax_a.imshow(ZZ_a, extent=[-30, 50, -18, 18],
                        origin="lower", cmap=CMAP_RF,
                        vmin=0, vmax=1, aspect="auto",
                        interpolation="bilinear", zorder=2)
    CS_a = ax_a.contour(xr_a, yr_a, ZZ_a,
                         levels=[0.1, 0.3, 0.5, 0.7, 0.9],
                         colors=["white"], linewidths=0.6, alpha=0.5, zorder=5)
    ax_a.clabel(CS_a, fmt="%.1f", fontsize=7, colors="white")
    # 车辆矩形
    rect_a = mpatches.Rectangle(
        (-v_single.Length/2, -v_single.Width/2),
        v_single.Length, v_single.Width,
        fc="#4a90d9", ec="white", lw=1.5, zorder=10)
    ax_a.add_patch(rect_a)
    # 前向/后向箭头
    ax_a.annotate("", xy=(20, 0), xytext=(3, 0),
                   arrowprops=dict(arrowstyle="->", color="cyan", lw=1.2))
    ax_a.text(22, 0.8, "前向（速度延伸）", color="cyan", fontsize=7, zorder=11)
    ax_a.text(-28, 0.8, "后向（缩减）", color="#ff9900", fontsize=7, zorder=11)

    cb_a = fig.colorbar(im_a, ax=ax_a, fraction=0.04, pad=0.02)
    cb_a.set_label("风险值 R", color="white", fontsize=8)
    cb_a.ax.tick_params(colors="white", labelsize=7)
    ax_a.set_xlabel("纵向 ξ (m)", **LABEL_KW)
    ax_a.set_ylabel("横向 η (m)", **LABEL_KW)
    ax_a.tick_params(**TICK_KW, labelsize=7)
    ax_a.axhline(0, color="gray", lw=0.5, ls="--", alpha=0.4)
    ax_a.axvline(0, color="gray", lw=0.5, ls="--", alpha=0.4)
    # 超距示意
    ax_a.annotate("", xy=(v_single.Length/2+4, 0),
                   xytext=(v_single.Length/2, 0),
                   arrowprops=dict(arrowstyle="<->", color="#ffff88", lw=1.0))
    ax_a.text(v_single.Length/2+1, 0.6, "d_eξ", color="#ffff88", fontsize=7)

    # ═══════════════════════════════════════════════
    # 子图 (b): 纵向风险剖面（不同速度）
    # ═══════════════════════════════════════════════
    ax_b = fig.add_subplot(gs[0, 1])
    ax_b.set_facecolor("#141414")
    ax_b.set_title("(b) 纵向风险剖面（η=0，不同速度）", **TITLE_KW)

    for spd, clr in zip(speeds_test, speed_colors):
        v_t = _make_test_vehicle(99, 0, 0, 0.0, spd)
        risks_xi = [float(vehicle_risk_field(xi, 0.0, v_t)) for xi in xi_range]
        ax_b.plot(xi_range, risks_xi, color=clr, lw=2.0,
                   label=f"v = {spd} m/s  ({spd*3.6:.0f} km/h)")

    ax_b.axvline(-v1.Length/2, color="#888", ls=":", lw=0.8, alpha=0.7)
    ax_b.axvline( v1.Length/2, color="#888", ls=":", lw=0.8, alpha=0.7)
    ax_b.axhspan(0, DEFAULT_R_LOW,  alpha=0.07, color="#00ff88", label=f"低风险区 (R < {DEFAULT_R_LOW})")
    ax_b.axhspan(DEFAULT_R_LOW, DEFAULT_R_HIGH, alpha=0.07, color="#ffcc00", label=f"过渡区")
    ax_b.axhspan(DEFAULT_R_HIGH, 1.0, alpha=0.07, color="#ff2222", label=f"高风险区 (R > {DEFAULT_R_HIGH})")
    ax_b.axhline(DEFAULT_R_LOW,  color="#00ff88", ls="--", lw=0.9, alpha=0.8)
    ax_b.axhline(DEFAULT_R_HIGH, color="#ff4444", ls="--", lw=0.9, alpha=0.8)
    ax_b.text(30, DEFAULT_R_LOW + 0.01, f"R_low={DEFAULT_R_LOW}", color="#00ff88", fontsize=7)
    ax_b.text(30, DEFAULT_R_HIGH+ 0.01, f"R_high={DEFAULT_R_HIGH}", color="#ff4444", fontsize=7)

    ax_b.legend(fontsize=7, facecolor="#222", labelcolor="white",
                 framealpha=0.8, loc="upper left")
    ax_b.set_xlabel("纵向距离 ξ (m)", **LABEL_KW)
    ax_b.set_ylabel("风险值 R", **LABEL_KW)
    ax_b.set_ylim(-0.03, 1.05)
    ax_b.tick_params(**TICK_KW, labelsize=7)
    ax_b.grid(color="#333", lw=0.4, alpha=0.6)
    ax_b.text(0.5, -0.16,
               r"$\sigma_\xi(v) = \alpha_\xi \cdot v + \beta_\xi$"
               "   （前向）  /  "
               r"$\sigma_\xi(v) = \kappa \cdot \alpha_\xi \cdot v + \beta_\xi$"
               "   （后向）",
               transform=ax_b.transAxes, ha="center", color="#999",
               fontsize=7.5, style="italic")

    # ═══════════════════════════════════════════════
    # 子图 (c): 横向风险剖面
    # ═══════════════════════════════════════════════
    ax_c = fig.add_subplot(gs[0, 2])
    ax_c.set_facecolor("#141414")
    ax_c.set_title(f"(c) 横向风险剖面（ξ = L/2 + 1m，不同速度）", **TITLE_KW)

    xi_sample = v1.Length / 2 + 1.0
    for spd, clr in zip(speeds_test, speed_colors):
        v_t = _make_test_vehicle(99, 0, 0, 0.0, spd)
        risks_eta = [float(vehicle_risk_field(xi_sample, eta, v_t)) for eta in eta_range]
        ax_c.plot(eta_range, risks_eta, color=clr, lw=2.0, label=f"v={spd}m/s")

    ax_c.axvline(-v1.Width/2, color="#fff", ls=":", lw=0.8, alpha=0.6)
    ax_c.axvline( v1.Width/2, color="#fff", ls=":", lw=0.8, alpha=0.6)
    ax_c.axvline(-MOTOR_LANE_W/2, color="#4a90d9", ls="--", lw=1.0, alpha=0.7, label="车道边线")
    ax_c.axvline( MOTOR_LANE_W/2, color="#4a90d9", ls="--", lw=1.0, alpha=0.7)
    ax_c.axhline(DEFAULT_R_LOW,  color="#00ff88", ls="--", lw=0.8, alpha=0.7)
    ax_c.axhline(DEFAULT_R_HIGH, color="#ff4444", ls="--", lw=0.8, alpha=0.7)
    ax_c.legend(fontsize=7, facecolor="#222", labelcolor="white",
                 framealpha=0.8, loc="upper right")
    ax_c.set_xlabel("横向距离 η (m)", **LABEL_KW)
    ax_c.set_ylabel("风险值 R", **LABEL_KW)
    ax_c.set_ylim(-0.03, 1.05)
    ax_c.tick_params(**TICK_KW, labelsize=7)
    ax_c.grid(color="#333", lw=0.4, alpha=0.6)
    # 标注 β_η
    ax_c.annotate(
        f"β_η={DEFAULT_BETA_ETA}m\n（横向基础衰减长度）",
        xy=(DEFAULT_BETA_ETA, float(vehicle_risk_field(xi_sample, DEFAULT_BETA_ETA,
                                                       _make_test_vehicle(99, 0, 0, 0, 10)))),
        xytext=(4.0, 0.5),
        arrowprops=dict(arrowstyle="->", color="#ffff00", lw=0.8),
        color="#ffff00", fontsize=7,
    )

    # ═══════════════════════════════════════════════
    # 子图 (d): 多车 T-conorm 叠加（路口场景全局热力图）
    # ═══════════════════════════════════════════════
    ax_d = fig.add_subplot(gs[1, 0])
    ax_d.set_facecolor("#141414")
    ax_d.set_title("(d) 多车叠加风险场（T-conorm，路口场景）", **TITLE_KW)

    ext = [-MAP_LIM, MAP_LIM, -MAP_LIM, MAP_LIM]
    im_d = ax_d.imshow(
        risk_map.risk_grid, extent=ext,
        origin="lower", cmap=CMAP_RF,
        vmin=0, vmax=1, aspect="equal",
        interpolation="bilinear", alpha=0.80, zorder=2,
    )
    _draw_intersection_roads(ax_d, APPROACH)
    CS_d = ax_d.contour(
        np.linspace(-MAP_LIM, MAP_LIM, risk_map.risk_grid.shape[1]),
        np.linspace(-MAP_LIM, MAP_LIM, risk_map.risk_grid.shape[0]),
        risk_map.risk_grid,
        levels=[DEFAULT_R_LOW, 0.30, DEFAULT_R_HIGH, 0.80],
        colors=["#00ff88", "#88ff00", "#ff8800", "#ff2222"],
        linewidths=0.8, alpha=0.7, zorder=9,
    )
    ax_d.clabel(CS_d, fmt="%.2f", fontsize=7, colors="white")

    veh_clrs = ["#4a90d9", "#27ae60", "#e74c3c", "#f39c12", "#9b59b6"]
    for veh, clr in zip(test_vehicles, veh_clrs):
        _draw_vehicle_box(ax_d, veh, color=clr)
        percs = engine.param_loader.get_perception(veh.ID)
        _draw_perception_sectors(ax_d, veh, percs)

    cb_d = fig.colorbar(im_d, ax=ax_d, fraction=0.04, pad=0.02)
    cb_d.set_label("风险值 R", color="white", fontsize=8)
    cb_d.ax.tick_params(colors="white", labelsize=7)
    ax_d.set_xlim(-MAP_LIM, MAP_LIM)
    ax_d.set_ylim(-MAP_LIM, MAP_LIM)
    ax_d.set_xlabel("X (m)", **LABEL_KW)
    ax_d.set_ylabel("Y (m)", **LABEL_KW)
    ax_d.tick_params(**TICK_KW, labelsize=7)
    ax_d.text(0.01, 0.99, "T-conorm: R = max{R₁,...,Rₙ}",
               transform=ax_d.transAxes, color="white", fontsize=7.5,
               va="top", style="italic")

    # ═══════════════════════════════════════════════
    # 子图 (e): 标线风险场 + 全局叠加（路口局部放大）
    # ═══════════════════════════════════════════════
    ax_e = fig.add_subplot(gs[1, 1])
    ax_e.set_facecolor("#141414")
    ax_e.set_title("(e) 道路标线风险场（路口区域放大）", **TITLE_KW)

    # 只显示路口中心区域（±25m）
    ZOOM = 25.0
    xr_e = np.linspace(-ZOOM, ZOOM, 300)
    yr_e = np.linspace(-ZOOM, ZOOM, 300)
    XX_e, YY_e = np.meshgrid(xr_e, yr_e)
    ZZ_e = marking_risk_field(XX_e, YY_e, markings).astype(float)

    im_e = ax_e.imshow(ZZ_e, extent=[-ZOOM, ZOOM, -ZOOM, ZOOM],
                        origin="lower", cmap=CMAP_RF,
                        vmin=0, vmax=1, aspect="equal",
                        interpolation="bilinear", alpha=0.85, zorder=2)
    _draw_intersection_roads(ax_e, APPROACH)
    CS_e = ax_e.contour(xr_e, yr_e, ZZ_e,
                         levels=[0.1, 0.3, 0.6, 0.85],
                         colors=["#00ff88", "#88ff00", "#ff8800", "#ff2222"],
                         linewidths=0.7, alpha=0.65, zorder=9)
    ax_e.clabel(CS_e, fmt="%.1f", fontsize=7, colors="white")
    cb_e = fig.colorbar(im_e, ax=ax_e, fraction=0.04, pad=0.02)
    cb_e.set_label("标线风险 R_mark", color="white", fontsize=8)
    cb_e.ax.tick_params(colors="white", labelsize=7)
    ax_e.set_xlim(-ZOOM, ZOOM)
    ax_e.set_ylim(-ZOOM, ZOOM)
    ax_e.set_xlabel("X (m)", **LABEL_KW)
    ax_e.set_ylabel("Y (m)", **LABEL_KW)
    ax_e.tick_params(**TICK_KW, labelsize=7)
    # 标注非机动车道（蓝色）
    ax_e.text(12.5, -ZOOM+1.5, "非机动\n车道", color="#66ccff",
               fontsize=6, ha="center", zorder=15)
    ax_e.text(0.01, 0.99,
               f"R_mark = R_max·exp[−(d/β_mark)²]  β_mark={MARKING_BETA}m",
               transform=ax_e.transAxes, color="white", fontsize=7.5,
               va="top", style="italic")

    # ═══════════════════════════════════════════════
    # 子图 (f): 控制律 —— 加速度–风险曲线
    # ═══════════════════════════════════════════════
    ax_f = fig.add_subplot(gs[1, 2])
    ax_f.set_facecolor("#141414")
    ax_f.set_title("(f) 控制律：驾驶员加速度–风险曲线（公式 8）", **TITLE_KW)

    R_vals = np.linspace(0.0, 1.0, 400)
    v_curr = 10.0
    v_des  = 13.89   # 50 km/h

    driver_configs = [
        (0, "普通驾驶员",  "#4a90d9", [DEFAULT_R_LOW, DEFAULT_R_HIGH, DEFAULT_K_LOW, DEFAULT_K_HIGH]),
        (1, "激进驾驶员",  "#e74c3c", [0.25, 0.75, 0.80, 1.80]),
        (2, "保守驾驶员",  "#27ae60", [0.10, 0.40, 1.50, 3.50]),
    ]

    for dtype, dlabel, dclr, dattr in driver_configs:
        r_low, r_high, k_low, k_high = dattr
        accels = []
        for R in R_vals:
            if R < r_low:
                a = k_low * (1.0 - R / r_low) * (v_des - v_curr)
            elif R <= r_high:
                a = 0.0
            else:
                a = -k_high * (R - r_high) / (1.0 - r_high) * 6.0
            accels.append(float(np.clip(a, -6.0, 3.0)))
        ax_f.plot(R_vals, accels, color=dclr, lw=2.2,
                   label=f"{dlabel}  (R_l={r_low}, R_h={r_high})")
        # 标注分界线
        ax_f.axvline(r_low,  color=dclr, ls=":", lw=0.7, alpha=0.5)
        ax_f.axvline(r_high, color=dclr, ls=":", lw=0.7, alpha=0.5)

    ax_f.axhline(0, color="white", lw=0.8, ls="--", alpha=0.5)
    ax_f.fill_between(R_vals, -6, 0, where=(R_vals > 0), alpha=0.04, color="#ff4444")
    ax_f.fill_between(R_vals,  0, 3, where=(R_vals > 0), alpha=0.04, color="#44ff88")

    # 分区标注
    ax_f.text(0.05, 2.6, "① 自由加速区", color="#88ff88", fontsize=8,
               style="italic")
    ax_f.text(0.38, 0.15, "② 维持区", color="#ffff88", fontsize=8,
               style="italic")
    ax_f.text(0.75, -4.5, "③ 减速制动区", color="#ff8888", fontsize=8,
               style="italic")

    ax_f.legend(fontsize=7.5, facecolor="#222", labelcolor="white",
                 framealpha=0.85, loc="lower left")
    ax_f.set_xlabel("当前风险值 R", **LABEL_KW)
    ax_f.set_ylabel("纵向加速度 a (m/s²)", **LABEL_KW)
    ax_f.set_xlim(-0.02, 1.02)
    ax_f.set_ylim(-6.5, 3.5)
    ax_f.tick_params(**TICK_KW, labelsize=7)
    ax_f.grid(color="#333", lw=0.4, alpha=0.6)
    ax_f.text(0.5, -0.17,
               "v_curr=" + str(v_curr) + "m/s，v_des=" + f"{v_des:.2f}" + "m/s，a_max=3.0m/s²，a_min=−6.0m/s²",
               transform=ax_f.transAxes, ha="center", color="#999", fontsize=7.5,
               style="italic")

    # ── 公共样式 ──────────────────────────────────────────
    for ax_ in [ax_a, ax_b, ax_c, ax_d, ax_e, ax_f]:
        for spine in ax_.spines.values():
            spine.set_edgecolor("#444")
        ax_.set_facecolor("#141414")

    plt.savefig(save_path, dpi=150, bbox_inches="tight",
                facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"\n[Visualizer] 验证图已保存 → {save_path}")
    return save_path


# ════════════════════════════════════════════════════════════
# 8. 主入口（直接运行此文件即可生成验证图）
# ════════════════════════════════════════════════════════════

if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="风险场验证图生成器")
    parser.add_argument("--attr",   default="", help="AttrParam CSV 路径")
    parser.add_argument("--perc",   default="", help="Perception CSV 路径")
    parser.add_argument("--out",    default="risk_field_verification.png",
                        help="输出图片路径")
    parser.add_argument("--res",    default=0.4,  type=float, help="网格分辨率 (m)")
    parser.add_argument("--gen-csv",action="store_true",
                        help="生成示例 CSV 参数文件后退出")
    args = parser.parse_args()

    if args.gen_csv:
        a, p = generate_sample_csvs("sample_params")
        print(f"\n示例 CSV 已生成：\n  AttrParam : {a}\n  Perception: {p}")
        print("\n可用如下命令加载并生成验证图：")
        print(f"  python risk_field.py --attr {a} --perc {p} --out {args.out}")
    else:
        generate_verification_figure(
            save_path=args.out,
            grid_res=args.res,
            attr_csv=args.attr,
            perc_csv=args.perc,
        )
