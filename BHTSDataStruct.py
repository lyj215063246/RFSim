"""BHTSDataStruct.py — 交通仿真系统核心数据结构"""
from dataclasses import dataclass, field
from typing import List, Dict, Optional
import math, numpy as np


@dataclass
class XY:
    x: float
    y: float


@dataclass
class XYVVAAYt:
    x: float; y: float
    Vx: float; Vy: float
    ax: float; ay: float
    yaw: float; t: float

    @property
    def speed(self) -> float:
        return math.hypot(self.Vx, self.Vy)


@dataclass
class PerceptionArea:
    direction: float
    angle: float
    distance: float


@dataclass
class RoadMarking:
    ID: int
    type: int
    MaxRisk: float
    MarkingPoints: List[XY]


@dataclass
class RiskMap:
    risk_grid: np.ndarray
    min_x: float; max_x: float
    min_y: float; max_y: float
    grid_resolution: float
    expected_risk_area: np.ndarray
    acceptable_risk_area: np.ndarray
    risk_paths: Dict

    def query_risk(self, x: float, y: float) -> float:
        if self.risk_grid is None or self.risk_grid.size == 0:
            return 0.0
        rows, cols = self.risk_grid.shape
        c = int((x - self.min_x) / self.grid_resolution)
        r = int((y - self.min_y) / self.grid_resolution)
        return float(self.risk_grid[
            max(0, min(r, rows-1)),
            max(0, min(c, cols-1))
        ])


@dataclass
class MovingObject:
    ID: int
    Length: float; Width: float
    type: int
    maxSpeed: float; desireSpeed: float
    minAccelerate: float; maxAccelerate: float
    attr_param: List[float]
    position: XYVVAAYt
    PredictedPos: List[XYVVAAYt]
    route_edge_ids: List[str] = field(default_factory=list)
    origin_node_id: int = 0
    dest_node_id: int = 0
    preview_time: float = 2.5
    init_time_ms: int = 0
    current_edge_idx: int = 0
    current_lane_id: str = ""
    progress: float = 0.0
    active: bool = False
    arrived: bool = False
    # 变道状态
    lc_target_lane: str = ""     # 目标变道车道
    lc_timer: float = 0.0        # 变道剩余时间
    lc_cooldown: float = 0.0     # 变道冷却时间
    # 通行权状态（用于路口死锁破解）
    right_of_way_frames: float = 0.0  # >0: 通行权剩余帧数, <0: 冻结剩余帧数, 0: 普通状态

    # 风险场参数访问器（兼容旧代码）
    @property
    def risk_r_low(self) -> float:
        """期望风险阈值（低风险区上限）"""
        return float(self.attr_param[0]) if len(self.attr_param) > 0 else 0.345

    @property
    def risk_r_high(self) -> float:
        """最大可接受风险阈值（高风险区下限）"""
        return float(self.attr_param[1]) if len(self.attr_param) > 1 else 0.6

    @property
    def risk_k_low(self) -> float:
        """低风险区加速增益系数"""
        return float(self.attr_param[2]) if len(self.attr_param) > 2 else 19.92

    @property
    def risk_k_high(self) -> float:
        """高风险区制动增益系数"""
        return float(self.attr_param[3]) if len(self.attr_param) > 3 else 14.21


@dataclass
class TrafficLight:
    ID: int
    edge_id: str; lane_id: str
    current_phase_index: int
    to_next_phase_time: float
    phase_colors: List[str]
    phase_durations: List[float]

    @property
    def current_color_str(self) -> str:
        if self.phase_colors:
            return self.phase_colors[self.current_phase_index % len(self.phase_colors)]
        return "gggg"

    def get_color_for_index(self, idx: int) -> str:
        s = self.current_color_str
        return s[idx] if len(s) > idx else 'g'

    def step(self, dt: float):
        self.to_next_phase_time -= dt
        while self.to_next_phase_time <= 0 and self.phase_durations:
            self.current_phase_index = (self.current_phase_index + 1) % len(self.phase_durations)
            self.to_next_phase_time += self.phase_durations[self.current_phase_index]


@dataclass
class FixedObstacle:
    x: float; y: float; radius: float = 1.0
