"""
simulation_engine.py — 交通仿真核心引擎（v7）

修复历史：
  v3: 航向角归一化 + Pure Pursuit横向控制，修复转圈圈
  v4: 方案B（航向过滤）+ 方案D（路口专用风险场）+ 死锁破解
  v5: 优化路口感知参数、死锁破解积极性、路口容量控制
  v6: 通行权仲裁胜出者豁免近邻制动，只保留OBB安全保护
      等待方主动停车让路，解决三车三角死锁
  v7: 移除IDM，只使用风险场控制系统
"""
import math, time
from typing import Dict, List, Optional, Tuple
import numpy as np
from BHTSDataStruct import MovingObject, TrafficLight, FixedObstacle
from data_loader import RoadNetworkLoader
from risk_field import vehicle_risk_field

# ── 常量 ─────────────────────────────────────────────────────
DT_MS = 100
DT    = 0.1

# 停车距离参数
MIN_STOP_DISTANCE = 3.0   # 最小停车距离 m

# 风险场感知（论文参数 Tan等2022）
RF_ALPHA  = 0.631
RF_BETA   = 1.0
RF_R0     = 0.345  # 期望风险（稳态跟车）
RF_RMAX   = 0.6    # 最大可接受风险
RF_SKIP   = 5.5    # 前向跳过自身风险场距离
RF_MAXD   = 55.0   # 干道最大感知距离

# Pure Pursuit 横向控制
PP_LOOKAHEAD_NORMAL = 0.8
PP_LOOKAHEAD_JUNC   = 0.4
PP_MIN_LA           = 3.0
PP_MAX_LA           = 20.0

# 变道 MOBIL
LC_GAIN  = 0.3
LC_SAFE  = 4.0
LC_GAP   = 5.0
LC_DUR   = 2.5
LC_COOL  = 8.0
LC_INTV  = 3.0

JUNC_SLOW    = 30.0
SPAWN_GAP    = 10.0   # 同车道发车间距

# 路口流量控制
JUNC_MAX_VEH  = 8     # 路口内最大车辆数，超过则干道末端等待
JUNC_WAIT_D   = 20.0  # 干道末尾多少米内开始检查路口容量

# 死锁破解参数（对应Wang等2024 Algorithm 1）
DL_FRAMES     = 5     # 连续停止多少帧触发破解（0.5s）
DL_MAX_BREAK  = 3     # 每次最多同时破解几辆
DL_PROB       = 0.85  # 每辆临界车被破解的概率
DL_R_BOOST    = 0.42  # 风险阈值上调量
DL_R_UPPER    = 0.90  # 风险阈值上限（Rupper）

# 通行权豁免参数
ROW_FRAMES    = 80    # 通行权持续帧数（8.0s，足够穿越58m路口）
ROW_FREEZE    = 20    # 冻结等待帧数（2s），到期后重新评估
ROW_OBB_MIN   = 0.3
# ──────────────────────────────────────────────────────────────


def _norm_angle(a: float) -> float:
    """将角度归一化到 (-π, π]"""
    return (a + math.pi) % (2 * math.pi) - math.pi


class TrafficSimEngine:

    def __init__(self, rn: RoadNetworkLoader,
                 attr_csv: str = '', perc_csv: str = ''):
        self.rn = rn
        self.vehicles:        List[MovingObject]  = []
        self.traffic_lights:  List[TrafficLight]  = rn.traffic_lights[:]
        self.fixed_obstacles: List[FixedObstacle] = rn.fixed_obstacles[:]
        self.time_ms    = 0
        self.step_count = 0
        self._tl_by_lane: Dict[str, TrafficLight] = {tl.lane_id: tl for tl in self.traffic_lights}
        self._lc_eval_t:  Dict[int, float] = {}

        # 加载风险场参数CSV（若提供）
        from risk_field import RiskParamLoader
        self._param_loader = RiskParamLoader()
        import os
        if attr_csv and os.path.isfile(attr_csv):
            self._param_loader.load_attr_csv(attr_csv)
        if perc_csv and os.path.isfile(perc_csv):
            self._param_loader.load_perception_csv(perc_csv)
        # 自动搜索同目录下的默认CSV文件
        base_dir = os.path.dirname(os.path.abspath(__file__))
        if not attr_csv:
            for name in ['Attr.csv', 'attr.csv', 'AttrParam.csv']:
                p = os.path.join(base_dir, name)
                if os.path.isfile(p):
                    self._param_loader.load_attr_csv(p)
                    print(f'[SimEngine] 自动加载 AttrParam: {p}')
                    break
        if not perc_csv:
            for name in ['perception.csv', 'Perception.csv']:
                p = os.path.join(base_dir, name)
                if os.path.isfile(p):
                    self._param_loader.load_perception_csv(p)
                    print(f'[SimEngine] 自动加载 Perception: {p}')
                    break

    def add_vehicles(self, vehicles):
        self.vehicles = vehicles
        # 用CSV参数覆盖发车表中的attr_param（若CSV有对应记录）
        for v in self.vehicles:
            csv_attr = self._param_loader.get_attr(v.ID)
            if csv_attr:
                # 只覆盖前4个风险场参数（R_low, R_high, k_low, k_high）
                v.attr_param = list(v.attr_param) if v.attr_param else [0.0]*15
                for i in range(min(4, len(csv_attr))):
                    if i < len(v.attr_param):
                        v.attr_param[i] = csv_attr[i]
                    else:
                        v.attr_param.append(csv_attr[i])

    def reset(self):
        self.time_ms = 0; self.step_count = 0; self._lc_eval_t = {}
        for v in self.vehicles:
            v.active=False; v.arrived=False
            v.current_edge_idx=0; v.progress=0.0
            v.current_lane_id=''; v.lc_target_lane=''
            v.lc_timer=0.0; v.lc_cooldown=0.0
            v.position.Vx=v.position.Vy=v.position.ax=v.position.ay=0.0
            if v.route_edge_ids:
                lid = self.rn.get_best_lane_for_edge(v.route_edge_ids[0], v.type)
                if lid:
                    r = self.rn.get_lane_center_at_progress(lid, 0.0)
                    if r:
                        v.position.x, v.position.y, v.position.yaw = r
                        # 归一化初始yaw
                        v.position.yaw = _norm_angle(v.position.yaw)

    # ── 主循环 ───────────────────────────────────────────────
    def step(self) -> Dict:
        t0 = time.perf_counter()

        for v in self.vehicles:
            if not v.active and not v.arrived and self.time_ms >= v.init_time_ms:
                v.active = True
                self._spawn(v)

        for tl in self.traffic_lights:
            tl.step(DT)

        active = [v for v in self.vehicles if v.active and not v.arrived]

        for v in active:
            others = [o for o in active if o is not v]
            self._update(v, others)

        # ── 通行权帧数递减（每帧无条件执行，与仲裁无关）──────
        # attr_param[4] > 0：通行权倒计时（胜出方）
        # attr_param[4] < 0：等待方（冻结中）
        for v in active:
            if len(v.attr_param) < 5: continue
            row = float(v.attr_param[4])
            if row == 0.0: continue

            if row > 0:
                # winner：每帧递减，离开路口时立即清除
                row -= 1
                v.attr_param[4] = row
                if not self._in_junc(v.current_lane_id) or row <= 0:
                    v.attr_param[4] = 0.0
                    if float(v.attr_param[1]) > RF_RMAX + 0.05:
                        v.attr_param[1] = RF_RMAX

            else:
                # 冻结方：检查附近是否还有 winner
                # 若已无 winner 在路口内20m范围 → 立即解冻
                # 若仍有 winner 附近 → 重置冻结计时（继续等）
                has_nearby_winner = any(
                    o is not v
                    and self._in_junc(o.current_lane_id)
                    and len(o.attr_param) > 4
                    and float(o.attr_param[4]) > 0
                    and math.hypot(o.position.x - v.position.x,
                                   o.position.y - v.position.y) < 20.0
                    for o in active
                )
                if has_nearby_winner:
                    # winner 还在穿越，重置冻结计时（保持冻结）
                    v.attr_param[4] = -float(ROW_FRAMES * 2)
                else:
                    # 附近已无 winner，立即解冻
                    v.attr_param[4] = 0.0
                    if not self._in_junc(v.current_lane_id):
                        pass  # 已离开路口，正常恢复

        # ── 死锁检测与通行权仲裁 ──────────────────────────────
        self._deadlock_check(active)

        self.time_ms    += DT_MS
        self.step_count += 1
        return self._snap((time.perf_counter()-t0)*1000)

    # ── OBB前向净空检查（用于路口内安全启动判断）──────────
    def _obb_fwd_clearance(self, v: MovingObject,
                            others: List[MovingObject]) -> float:
        """
        计算车辆沿行驶方向与前方障碍物的OBB净空距离。
        使用精确的分离轴定理（SAT），避免轴对齐近似在曲线路口中的误差。
        返回：前方最小净距（m），无障碍返回999。正=安全，负/零=有碰撞风险。
        """
        cy = math.cos(v.position.yaw)
        sy = math.sin(v.position.yaw)
        min_clr = 999.0

        def obb_overlap(ax, ay, ayaw, al, aw,
                        bx, by, byaw, bl, bw) -> float:
            """返回OBB穿透深度（负=安全间隙，正=穿透量）"""
            def corners(cx, cy, yaw, l, w):
                return [(cx + sx*math.cos(yaw) - sy2*math.sin(yaw),
                         cy + sx*math.sin(yaw) + sy2*math.cos(yaw))
                        for sx in (l/2, -l/2) for sy2 in (w/2, -w/2)]
            def project(pts, tx, ty):
                ds = [p[0]*tx + p[1]*ty for p in pts]
                return min(ds), max(ds)

            ca = corners(ax, ay, ayaw, al, aw)
            cb = corners(bx, by, byaw, bl, bw)
            test_axes = [(math.cos(ayaw), math.sin(ayaw)),
                         (-math.sin(ayaw), math.cos(ayaw)),
                         (math.cos(byaw), math.sin(byaw)),
                         (-math.sin(byaw), math.cos(byaw))]
            max_sep = -999.0
            for tx, ty in test_axes:
                a0, a1 = project(ca, tx, ty)
                b0, b1 = project(cb, tx, ty)
                sep = max(a0, b0) - min(a1, b1)   # 正=分离
                if sep > max_sep:
                    max_sep = sep
            return -max_sep   # 正=分离间距，负=穿透

        for o in others:
            dx = o.position.x - v.position.x
            dy = o.position.y - v.position.y
            fwd = dx*cy + dy*sy
            if fwd < -v.Length:   # 完全在后方，跳过
                continue
            # 用OBB计算实际间距
            clr = obb_overlap(
                v.position.x, v.position.y, v.position.yaw, v.Length, v.Width,
                o.position.x, o.position.y, o.position.yaw, o.Length, o.Width)
            if clr < min_clr:
                min_clr = clr

        return min_clr

    # ── 死锁破解（单车轮转制）─────────────────────────────
    def _deadlock_check(self, active: List[MovingObject]):
        """
        单车轮转制：每次只放一辆 winner 通行，其余全部冻结。
        winner 通过后自动选下一辆，彻底避免多车路径协调的复杂性。

        attr_param[4]:  0=普通  >0=winner剩余帧  <0=冻结剩余帧
        """
        # 路口内已有 winner 在穿越 → 不重复仲裁，让其跑完
        has_winner = any(
            self._in_junc(v.current_lane_id)
            and len(v.attr_param) > 4 and float(v.attr_param[4]) > 0
            for v in active
        )
        if has_winner:
            # winner穿越期间动态冻结附近所有ROW=0的路口车
            # 已有免疫期（lc_cooldown>0）的车跳过，防止刚解冻就被重新冻结
            for v in active:
                if not self._in_junc(v.current_lane_id): continue
                row_v = float(v.attr_param[4]) if len(v.attr_param) > 4 else 0.0
                if row_v != 0.0: continue  # 已有仲裁状态（含免疫期1-5和冻结<0）跳过
                for w in active:
                    if w is v: continue
                    if not (len(w.attr_param) > 4 and float(w.attr_param[4]) >= float(ROW_FRAMES)): continue
                    if not self._in_junc(w.current_lane_id): continue
                    if math.hypot(w.position.x-v.position.x, w.position.y-v.position.y) < 20.0:
                        v.attr_param = list(v.attr_param)
                        while len(v.attr_param) < 5: v.attr_param.append(0.0)
                        v.attr_param[4] = -float(ROW_FRAMES)
                        break
            self._deadlock_frames = 0
            return

        # 收集路口内停止且无仲裁状态的车（普通停车）
        # 有 lc_cooldown 的车（刚解冻免疫期内）不参与仲裁，防止反复冻结
        junc = [v for v in active
                if self._in_junc(v.current_lane_id)
                and v.position.speed < 0.1
                and v.lc_cooldown <= 0
                and (len(v.attr_param) < 5 or float(v.attr_param[4]) == 0.0)]
        if len(junc) < 2:
            self._deadlock_frames = 0
            return

        self._deadlock_frames = getattr(self, '_deadlock_frames', 0) + 1
        if self._deadlock_frames < DL_FRAMES:
            return

        # ── 侧面规则打分，选唯一 winner ───────────────────
        score = {v.ID: 0 for v in junc}
        for i, va in enumerate(junc):
            for vb in junc[i+1:]:
                dx = vb.position.x - va.position.x
                dy = vb.position.y - va.position.y
                dist = math.hypot(dx, dy)
                if dist < 0.1 or dist > 20.0:
                    continue
                ca = math.cos(va.position.yaw); sa = math.sin(va.position.yaw)
                cb = math.cos(vb.position.yaw); sb = math.sin(vb.position.yaw)
                a_to_b = (dx*ca + dy*sa) / dist
                b_side = abs(dx*cb + dy*sb) / dist
                b_to_a = (-dx*cb - dy*sb) / dist
                a_side = abs(-dx*ca - dy*sa) / dist
                H, S = 0.5, 0.707
                a_vs_b = a_to_b > H and b_side < S
                b_vs_a = b_to_a > H and a_side < S
                if a_vs_b and not b_vs_a:
                    score[vb.ID] += 1
                elif b_vs_a and not a_vs_b:
                    score[va.ID] += 1
                elif a_vs_b and b_vs_a:
                    score[min(va.ID, vb.ID)] += 1

        sorted_v = sorted(junc, key=lambda v: (score[v.ID], -v.ID), reverse=True)
        if score[sorted_v[0].ID] == 0 and self._deadlock_frames < DL_FRAMES * 3:
            return
        winner = sorted_v[0]

        # ── winner：发放通行权 ─────────────────────────────
        winner.attr_param = list(winner.attr_param)
        while len(winner.attr_param) < 5: winner.attr_param.append(0.0)
        winner.attr_param[4] = float(ROW_FRAMES)
        winner.attr_param[1] = min(DL_R_UPPER, float(winner.attr_param[1]) + DL_R_BOOST)

        # ── 其余：冻结（负值 = 冻结帧倒计时） ─────────────
        for v in junc:
            if v is winner: continue
            if v.lc_cooldown > 0: continue   # 免疫期内不重新冻结
            v.attr_param = list(v.attr_param)
            while len(v.attr_param) < 5: v.attr_param.append(0.0)
            if float(v.attr_param[4]) == 0.0:
                v.attr_param[4] = -float(ROW_FRAMES)   # 冻结 3s（与winner通行权等长）

        self._deadlock_frames = 0

    # ── 发车（多车错开） ──────────────────────────────────────
    def _spawn(self, v: MovingObject):
        if not v.route_edge_ids: return
        first_edge = v.route_edge_ids[0]
        motor_lanes = self.rn._edge_motor_lanes.get(first_edge, [])
        if not motor_lanes:
            lid = self.rn.get_best_lane_for_edge(first_edge, v.type)
            motor_lanes = [lid] if lid else []
        if not motor_lanes: return

        # 选最空的车道（尾车 progress 最小）
        lane_tail = {l: -999.0 for l in motor_lanes}
        for o in self.vehicles:
            if o is v or not o.active: continue
            if o.current_lane_id in lane_tail and o.current_edge_idx == 0:
                lane_tail[o.current_lane_id] = max(lane_tail[o.current_lane_id], o.progress)

        best = min(motor_lanes, key=lambda l: lane_tail[l])
        ll   = max(1.0, self.rn.get_lane_length(best))
        gap  = (v.Length + SPAWN_GAP) / ll
        # 尾车最新激活的在 progress≈0，我们也放在0，靠风险场自然排队
        spawn_prog = max(0.0, min(lane_tail[best] - gap, 0.0))

        r = self.rn.get_lane_center_at_progress(best, max(0.0, spawn_prog))
        if not r: return
        v.position.x, v.position.y, v.position.yaw = r
        v.position.yaw = _norm_angle(v.position.yaw)
        v.current_lane_id  = best
        v.current_edge_idx = 0
        v.progress         = max(0.0, spawn_prog)
        v.position.Vx = math.cos(v.position.yaw) * 1.0
        v.position.Vy = math.sin(v.position.yaw) * 1.0

    # ── 单车更新 ─────────────────────────────────────────────
    def _update(self, v: MovingObject, others: List[MovingObject]):
        self._ensure_lane(v)
        if v.arrived: return

        lid     = v.current_lane_id
        ll      = max(0.5, self.rn.get_lane_length(lid))
        spd     = v.position.speed
        in_junc = self._in_junc(lid)
        sl      = self.rn.lanes.get(lid, {}).get('SpeedLimit', 20.0)
        vdes    = min(float(v.desireSpeed), float(sl))
        if in_junc:
            vdes = min(vdes, 8.0)   # 路口内限速8m/s，防止穿模

        # 变道（路口内禁止）- 基于路径的提前变道规划
        if not in_junc and v.progress < 0.7:  # 在路段前70%完成变道
            self._path_based_lane_change(v, others)

        # ── Pure Pursuit 预瞄点 ──────────────────────────────
        # 路口内缩短预瞄，外部加长
        la_coeff = PP_LOOKAHEAD_JUNC if in_junc else PP_LOOKAHEAD_NORMAL
        la_dist  = float(np.clip(spd * la_coeff, PP_MIN_LA, PP_MAX_LA))
        pp_prog  = v.progress + la_dist / ll
        tgt      = self._preview(v, lid, ll, pp_prog)
        if tgt is None: return
        tx, ty, _ = tgt

        # ── 纵向：根据是否在路口内选择控制策略 ─────────────
        if in_junc:
            row_val = float(v.attr_param[4]) if len(v.attr_param) > 4 else 0.0
            v_is_winner = row_val > 0
            # 真正冻结阶段：row在[-ROW_FRAMES, 0)
            # 让位阶段：row在[-ROW_FRAMES*2, -ROW_FRAMES)，允许前行
            v_is_frozen = row_val < 0

            if v_is_frozen:
                ns = 0.0
                new_yaw = _norm_angle(v.position.yaw)
                v.position.Vx = 0.0; v.position.Vy = 0.0
                v.position.ax = -spd / DT
                v.position.yaw = new_yaw
                v.position.t = self.time_ms / 1000.0
                v.lc_cooldown = max(0.0, v.lc_cooldown - DT)
                return

            # 方案D：路口内专用风险场冲突检测（限速5m/s减少穿模）
            vdes = min(vdes, 5.0)
            a_rf  = self._rf_acc_junc(v, others, vdes)
            a_obs = self._obs_acc(v)
        else:
            # 干道：风险场控制
            a_rf  = self._rf_acc(v, others, vdes)
            a_obs = self._obs_acc(v)

            # ── 路口拥堵检查：干道末尾等待路口有空位再进入 ─
            if v.progress > 0.80 and (1.0-v.progress)*ll < JUNC_WAIT_D:
                junc_count = sum(
                    1 for o in others if self._in_junc(o.current_lane_id)
                )
                if junc_count >= JUNC_MAX_VEH:
                    remain = (1.0 - v.progress) * ll
                    stop_a = -(spd**2) / (2.0 * max(remain - MIN_STOP_DISTANCE, 0.5))
                    a_rf  = min(a_rf, float(np.clip(stop_a, float(v.minAccelerate), 0.0)))

        tcol   = self._tl_col(lid)
        a_tl   = self._tl_acc(v, tcol, ll)

        lon = float(np.clip(
            min(a_rf, a_obs, a_tl),
            float(v.minAccelerate), float(v.maxAccelerate)))

        # ── Pure Pursuit 转向角 ───────────────────────────────
        # 计算预瞄点在车身坐标系下的位置
        dx = tx - v.position.x
        dy = ty - v.position.y
        dist_la = max(math.hypot(dx, dy), 0.1)

        # 预瞄点的角度
        angle_to_target = math.atan2(dy, dx)
        # 相对车头方向的横向偏差 (alpha)
        alpha = _norm_angle(angle_to_target - v.position.yaw)
        # Pure Pursuit 转向角公式: delta = atan(2L sin(alpha) / la_dist)
        wb     = max(v.Length * 0.6, 0.5)
        steer  = math.atan2(2.0 * wb * math.sin(alpha), dist_la)
        steer  = float(np.clip(steer, -math.radians(40), math.radians(40)))

        # ── 运动学积分（自行车模型）─────────────────────────
        ns  = float(np.clip(spd + lon * DT, 0.0, float(v.maxSpeed)))
        # 航向角变化率
        d_yaw = (ns / wb) * math.tan(steer) * DT
        # 归一化新航向角！这是修复转圈的关键
        new_yaw = _norm_angle(v.position.yaw + d_yaw)
        new_x   = v.position.x + ns * math.cos(new_yaw) * DT
        new_y   = v.position.y + ns * math.sin(new_yaw) * DT

        v.position.Vx  = ns * math.cos(new_yaw)
        v.position.Vy  = ns * math.sin(new_yaw)
        v.position.ax  = (ns - spd) / DT
        v.position.yaw = new_yaw   # 已归一化
        v.position.x   = new_x
        v.position.y   = new_y
        v.position.t   = self.time_ms / 1000.0

        v.progress    += ns * DT / ll
        v.lc_cooldown  = max(0.0, v.lc_cooldown - DT)
        if v.lc_timer > 0:
            v.lc_timer = max(0.0, v.lc_timer - DT)

        if v.progress >= 1.0:
            self._advance(v)

    # ── 风险场加速度（论文参数）────────────────────────────
    def _rf_acc(self, v: MovingObject, others: List[MovingObject], vdes: float) -> float:
        """
        干道专用：前向扇形采样，只感知正前方车辆风险。
        三段式控制律：低风险区加速、中风险区保持、高风险区制动。
        """
        if not others: return float(v.maxAccelerate)

        skip = v.Length / 2.0 + RF_SKIP
        yaw  = v.position.yaw
        px, py = v.position.x, v.position.y
        max_r  = 0.0

        for ai in range(7):
            aoff = math.radians(-45 + 15 * ai)
            wa = yaw + aoff; ca, sa = math.cos(wa), math.sin(wa)
            for ri in range(6):
                d = skip + (ri / 5.0) * (RF_MAXD - skip)
                for o in others:
                    r = float(vehicle_risk_field(px+d*ca, py+d*sa, o))
                    if r > max_r: max_r = r
                if max_r > 0.99: break
            if max_r > 0.99: break

        spd = v.position.speed
        R   = float(np.clip(max_r, 0.0, 1.0))
        attr   = v.attr_param if len(v.attr_param) >= 4 else [RF_R0, RF_RMAX, 19.92, 14.21]
        r_low  = float(attr[0])
        r_high = float(attr[1])
        k_low  = float(attr[2])
        k_high = float(attr[3])

        # 计算前车间距（用于显式最小间距维持）
        cy = math.cos(yaw); sy = math.sin(yaw)
        min_gap = 999.0
        for o in others:
            dx = o.position.x - px; dy = o.position.y - py
            fwd = dx*cy + dy*sy
            if fwd < 0.5: continue  # 只看前方
            if abs(-dx*sy + dy*cy) > 2.0: continue  # 只看同车道
            gap = fwd - v.Length/2 - o.Length/2
            if gap < min_gap: min_gap = gap

        if R < r_low:
            # 低风险区：加速
            a = k_low * (1.0 - R / max(r_low, 1e-6)) * (vdes - spd)
            a = float(np.clip(a, 0.0, float(v.maxAccelerate)))
        elif R <= r_high:
            # 中风险区：保持
            a = 0.0
        else:
            # 高风险区：制动
            normalized = (R - r_high) / max(1.0 - r_high, 1e-6)
            a = -k_high * normalized * abs(float(v.minAccelerate))
            a = float(np.clip(a, max(float(v.minAccelerate), -5.0), 0.0))

        # 显式最小间距维持：如果距离过近，强制制动
        if min_gap < 999.0:
            safe_gap = MIN_STOP_DISTANCE + 0.5 * spd  # 最小间距 + 0.5秒反应时间
            if min_gap < safe_gap:
                # 计算停车加速度
                stop_a = -(spd**2) / (2.0 * max(min_gap - MIN_STOP_DISTANCE, 0.5))
                a = min(a, float(np.clip(stop_a, float(v.minAccelerate), 0.0)))

        # OBB 碰撞检测：额外的安全保护层
        obb_clearance = self._obb_fwd_clearance(v, others)
        if obb_clearance < 2.0:  # 前方净空 < 2m，紧急制动
            if spd > 0.1:
                emergency_brake = -abs(float(v.minAccelerate))
                a = min(a, emergency_brake)

        return float(np.clip(a, float(v.minAccelerate), float(v.maxAccelerate)))

    def _rf_acc_junc(self, v: MovingObject, others: List[MovingObject], vdes: float) -> float:
        """
        方案D：路口内专用风险场冲突检测（修正版）。

        修正点：
          1. 感知扇角 ±45°（去掉对向车感知，对向车在路口内不形成冲突）
          2. 仅感知与自车不构成"已错开"关系的车辆（yaw差 < 150°）
          3. 路口内感知距离缩短到25m（路口实际尺寸约58m边长）
          4. 高风险区制动，由死锁破解机制处理循环等待
        """
        if not others: return float(v.maxAccelerate)

        # 检查通行权状态
        # attr_param[4] > 0：通行权（胜出方，豁免近邻制动）
        # attr_param[4] < 0：等待方（低速前行离开交叉点）
        # attr_param[4] == 0：普通车辆（正常感知制动）
        row_val = float(v.attr_param[4]) if len(v.attr_param) > 4 else 0.0
        has_row  = row_val > 0   # 胜出方
        is_loser = row_val < 0   # 等待方（冻结）

        if is_loser:
            # 完全停止等待 winner 通过
            return float(v.minAccelerate) if v.position.speed > 0.05 else 0.0

        if has_row:
            spd = v.position.speed
            JUNC_MAX_SPD = 5.0   # 路口内限速5m/s，减少路径交叉时的OBB穿透深度
            vdes_junc = min(vdes, JUNC_MAX_SPD)
            attr = v.attr_param if len(v.attr_param) >= 4 else [RF_R0, RF_RMAX, 19.92, 14.21]
            k_low = float(attr[2])
            vx, vy = v.position.x, v.position.y
            yaw_w = v.position.yaw
            # 检查±45°范围内是否有任何车辆阻挡（不论是否冻结方）
            path_clear = True
            for o in others:
                # 冻结方（ROW<0）已被仲裁指定让路，winner直接忽略它们
                # 只对普通车（ROW=0）做OBB保护，防止与无关车辆碰撞
                other_row = float(o.attr_param[4]) if len(o.attr_param) > 4 else 0.0
                if other_row < 0: continue   # 冻结方：跳过
                dx_o = o.position.x - vx; dy_o = o.position.y - vy
                dist_o = math.hypot(dx_o, dy_o)
                if dist_o > 15.0: continue
                lon_o = dx_o*math.cos(yaw_w) + dy_o*math.sin(yaw_w)
                lat_o = -dx_o*math.sin(yaw_w) + dy_o*math.cos(yaw_w)
                if lon_o < 0: continue
                angle_o = abs(math.atan2(lat_o, max(lon_o, 0.1)))
                if angle_o > math.radians(45): continue
                clr = self._obb_fwd_clearance(v, [o])
                if clr < 0.5:
                    path_clear = False
                    break
            if not path_clear:
                # 路径被占，减速等待
                return 0.0 if spd < 0.5 else -float(v.maxAccelerate) * 0.3
            # 路径清空，温和加速穿越
            a = float(v.maxAccelerate) * max(1.0 - spd/max(vdes_junc,0.1), 0.0)
            return float(np.clip(a, 0.0, float(v.maxAccelerate)))

        skip   = v.Length / 2.0
        yaw    = v.position.yaw
        px, py = v.position.x, v.position.y
        max_r  = 0.0

        # 预过滤：25m内且yaw差<150°，跳过冻结方（ROW<0）和winner（ROW>0）
        relevant = []
        for o in others:
            dist = math.hypot(o.position.x - px, o.position.y - py)
            if dist > 35.0: continue  # 扩大感知范围，避免遗漏对角线车辆
            ydiff = abs(_norm_angle(o.position.yaw - yaw))
            if ydiff >= math.radians(150): continue
            other_row = float(o.attr_param[4]) if len(o.attr_param) > 4 else 0.0
            if other_row != 0.0: continue   # 跳过仲裁中的车（winner和冻结方）
            # 全向近邻制动
            if dist < 5.0:
                return float(v.minAccelerate)
            relevant.append(o)

        if not relevant:
            return float(v.maxAccelerate)

        # ±60° 扇形，7方向×20° × 4距离
        for ai in range(7):
            aoff = math.radians(-60 + 20 * ai)
            wa   = yaw + aoff; ca, sa = math.cos(wa), math.sin(wa)
            for ri in range(4):
                d = skip + (ri / 3.0) * (20.0 - skip)
                for o in relevant:
                    r = float(vehicle_risk_field(px + d*ca, py + d*sa, o))
                    if r > max_r: max_r = r
                if max_r > 0.99: break
            if max_r > 0.99: break

        spd  = v.position.speed
        R    = float(np.clip(max_r, 0.0, 1.0))
        attr   = v.attr_param if len(v.attr_param) >= 4 else [RF_R0, RF_RMAX, 19.92, 14.21]
        r_low  = float(attr[0]); r_high = float(attr[1])
        k_low  = float(attr[2]); k_high = float(attr[3])

        if R < r_low:
            a = k_low * (1.0 - R / max(r_low, 1e-6)) * (vdes - spd)
            a = float(np.clip(a, 0.0, float(v.maxAccelerate)))
        elif R <= r_high:
            if spd < 0.5:
                min_fwd = self._obb_fwd_clearance(v, others)
                a = 0.3 * float(v.maxAccelerate) if min_fwd > 1.5 else 0.0
            else:
                a = 0.0
        else:
            if spd < 0.5:
                min_fwd = self._obb_fwd_clearance(v, others)
                a = 0.5 * float(v.maxAccelerate) if min_fwd > 1.0 else 0.0
            else:
                normalized = (R - r_high) / max(1.0 - r_high, 1e-6)
                a = -k_high * normalized * abs(float(v.minAccelerate))
                a = float(np.clip(a, max(float(v.minAccelerate), -5.0), 0.0))

        return float(np.clip(a, float(v.minAccelerate), float(v.maxAccelerate)))

    # ── 基于路径的提前变道规划 ────────────────────────────────
    def _path_based_lane_change(self, v: MovingObject, others: List[MovingObject]):
        """
        基于路径的提前变道规划：
        - 计算下一个转向方向（左转/直行/右转）
        - 根据转向选择目标车道
        - 在路段前70%完成变道
        """
        # 检查变道冷却时间
        if v.lc_cooldown > 0 or v.lc_timer > 0:
            return

        # 获取当前车道和相邻车道
        left, right = self.rn.get_adjacent_lanes(v.current_lane_id)
        if left is None and right is None:
            return  # 单车道，无法变道

        # 计算目标车道（基于下一个转向）
        target_lane = self._get_target_lane_for_path(v)
        if target_lane is None or target_lane == v.current_lane_id:
            return  # 已在目标车道

        # 判断目标车道在左侧还是右侧
        current_edge = self.rn.lanes.get(v.current_lane_id, {}).get('inEdgeID', '')
        lanes_in_edge = self.rn._edge_motor_lanes.get(current_edge, [])

        if v.current_lane_id not in lanes_in_edge or target_lane not in lanes_in_edge:
            return

        current_idx = lanes_in_edge.index(v.current_lane_id)
        target_idx = lanes_in_edge.index(target_lane)

        # 一次只变一个车道
        if target_idx < current_idx:
            # 目标在左侧
            next_lane = left
        elif target_idx > current_idx:
            # 目标在右侧
            next_lane = right
        else:
            return

        if next_lane is None:
            return

        # 检查变道安全性（基于风险场）
        if self._is_lane_change_safe(v, next_lane, others):
            self._do_lc(v, next_lane)

    def _get_target_lane_for_path(self, v: MovingObject) -> Optional[str]:
        """
        根据车辆的路径规划，计算应该在哪个车道。
        返回目标车道ID。
        """
        # 获取当前路段和下一个路段
        if not v.route_edge_ids or v.current_edge_idx >= len(v.route_edge_ids):
            return v.current_lane_id

        current_edge = v.route_edge_ids[v.current_edge_idx]
        next_edge_idx = v.current_edge_idx + 1

        if next_edge_idx >= len(v.route_edge_ids):
            # 已是最后一个路段，保持中间车道
            lanes = self.rn._edge_motor_lanes.get(current_edge, [])
            return lanes[len(lanes)//2] if lanes else v.current_lane_id

        next_edge = v.route_edge_ids[next_edge_idx]

        # 计算转向方向
        turn_direction = self._calculate_turn_direction(current_edge, next_edge)

        # 根据转向选择目标车道
        lanes = self.rn._edge_motor_lanes.get(current_edge, [])
        if not lanes:
            return v.current_lane_id

        if turn_direction == 'left':
            # 左转 → 最左车道
            return lanes[0]
        elif turn_direction == 'right':
            # 右转 → 最右车道
            return lanes[-1]
        else:
            # 直行 → 中间车道
            return lanes[len(lanes)//2]

    def _calculate_turn_direction(self, current_edge: str, next_edge: str) -> str:
        """
        计算从当前路段到下一个路段的转向方向。
        返回 'left', 'right', 或 'straight'。
        """
        # 获取当前路段和下一个路段的方向向量
        curr_edge_data = self.rn.edges.get(current_edge, {})
        next_edge_data = self.rn.edges.get(next_edge, {})

        curr_from = curr_edge_data.get('FromNodeID', 0)
        curr_to = curr_edge_data.get('ToNodeID', 0)
        next_from = next_edge_data.get('FromNodeID', 0)
        next_to = next_edge_data.get('ToNodeID', 0)

        # 获取节点坐标
        curr_from_node = self.rn.nodes.get(curr_from, {'x': 0, 'y': 0})
        curr_to_node = self.rn.nodes.get(curr_to, {'x': 0, 'y': 0})
        next_to_node = self.rn.nodes.get(next_to, {'x': 0, 'y': 0})

        # 计算方向向量
        curr_dx = curr_to_node['x'] - curr_from_node['x']
        curr_dy = curr_to_node['y'] - curr_from_node['y']
        next_dx = next_to_node['x'] - curr_to_node['x']
        next_dy = next_to_node['y'] - curr_to_node['y']

        # 计算当前方向和下一个方向的角度
        curr_angle = math.atan2(curr_dy, curr_dx)
        next_angle = math.atan2(next_dy, next_dx)

        # 计算转向角度（归一化到 -π 到 π）
        turn_angle = _norm_angle(next_angle - curr_angle)

        # 根据转向角度判断方向
        # 左转：正角度，右转：负角度
        if turn_angle > math.radians(30):
            return 'left'
        elif turn_angle < math.radians(-30):
            return 'right'
        else:
            return 'straight'

    def _is_lane_change_safe(self, v: MovingObject, target_lane: str, others: List[MovingObject]) -> bool:
        """
        检查变道是否安全（基于风险场）。
        """
        # 检查目标车道的前后车辆
        target_edge = self.rn.lanes.get(target_lane, {}).get('inEdgeID', '')
        cy = math.cos(v.position.yaw)
        sy = math.sin(v.position.yaw)

        min_front_gap = 999.0
        min_back_gap = 999.0

        for o in others:
            # 只检查目标车道上的车辆
            o_edge = self.rn.lanes.get(o.current_lane_id, {}).get('inEdgeID', '')
            if o_edge != target_edge:
                continue

            dx = o.position.x - v.position.x
            dy = o.position.y - v.position.y
            fwd = dx*cy + dy*sy

            # 检查横向距离（确保是同一车道）
            lateral = abs(-dx*sy + dy*cy)
            if lateral > 4.5:
                continue

            if fwd > 0:
                # 前方车辆
                gap = fwd - v.Length/2 - o.Length/2
                if gap < min_front_gap:
                    min_front_gap = gap
            else:
                # 后方车辆
                gap = -fwd - v.Length/2 - o.Length/2
                if gap < min_back_gap:
                    min_back_gap = gap

        # 安全间距：前方至少5m，后方至少5m
        safe_gap = 5.0
        return min_front_gap > safe_gap and min_back_gap > safe_gap

    # ── MOBIL 变道（暂时禁用，依赖已删除的 IDM）────────────
    # def _lc_eval(self, v, others, vdes, ll):
    #     if v.lc_cooldown > 0 or v.lc_timer > 0: return
    #     if v.progress > 0.82 or (1.0-v.progress)*ll < 20.0: return
    #     t_sim = self.time_ms / 1000.0
    #     if t_sim - self._lc_eval_t.get(v.ID, -999) < LC_INTV: return
    #     self._lc_eval_t[v.ID] = t_sim
    #
    #     left, right = self.rn.get_adjacent_lanes(v.current_lane_id)
    #     best_gain, best_lid = LC_GAIN, None
    #     for tgt in (left, right):
    #         if tgt is None: continue
    #         gain, safe = self._mobil(v, tgt, others, vdes)
    #         if gain > best_gain and safe:
    #             best_gain = gain; best_lid = tgt
    #     if best_lid: self._do_lc(v, best_lid)
    #
    # def _mobil(self, v, tgt_lid, others, vdes):
    #     a_cur = self._idm_lane(v, v.current_lane_id, others, vdes)
    #     a_new = self._idm_lane(v, tgt_lid, others, vdes)
    #     gain  = a_new - a_cur
    #     fv = self._front_veh(v, tgt_lid, others)
    #     if fv and self._fwd_gap(v, fv) < LC_GAP: return gain, False
    #     bv = self._back_veh(v, tgt_lid, others)
    #     if bv:
    #         if self._fwd_gap(bv, v) < LC_GAP: return gain, False
    #         if self._idm_to(bv, v, vdes) < -LC_SAFE: return gain, False
    #     return gain, True

    def _do_lc(self, v, tgt_lid):
        cl = max(0.5, self.rn.get_lane_length(v.current_lane_id))
        tl = max(0.5, self.rn.get_lane_length(tgt_lid))
        v.progress = max(0.0, min(v.progress * cl / tl, 0.95))
        v.current_lane_id = tgt_lid
        v.lc_timer = LC_DUR  # 2.5秒变道动画
        v.lc_cooldown = 3.0  # 变道后冷却3秒，允许连续变道

    # def _idm_lane(self, v, lane_id, others, vdes):
    #     fv = self._front_veh(v, lane_id, others)
    #     if fv is None:
    #         spd=v.position.speed; a=float(v.maxAccelerate)
    #         return a*(1-(spd/max(vdes,0.5))**IDM_DELTA)
    #     return self._idm_to(v, fv, vdes)
    #
    # def _idm_to(self, v, leader, vdes):
    #     spd=v.position.speed; a=float(v.maxAccelerate)
    #     b=max(abs(float(v.minAccelerate)),0.1)
    #     gap=self._fwd_gap(v, leader); dv=spd-leader.position.speed
    #     free=a*(1-(spd/max(vdes,0.5))**IDM_DELTA)
    #     ss=IDM_S0+max(0,spd*IDM_T+spd*dv/(2*math.sqrt(max(a*b,0.01))))
    #     return float(np.clip(free-a*(ss/max(gap,0.1))**2, float(v.minAccelerate), a))

    def _fwd_gap(self, v, leader):
        cy=math.cos(v.position.yaw); sy=math.sin(v.position.yaw)
        dx=leader.position.x-v.position.x; dy=leader.position.y-v.position.y
        return max(0.1, dx*cy+dy*sy - v.Length/2 - leader.Length/2)

    def _front_veh(self, v, lane_id, others):
        teid=self.rn.lanes.get(lane_id,{}).get('inEdgeID','')
        cy=math.cos(v.position.yaw); sy=math.sin(v.position.yaw)
        best=None; bf=9999.0
        for o in others:
            if self.rn.lanes.get(o.current_lane_id,{}).get('inEdgeID','')!=teid: continue
            dx=o.position.x-v.position.x; dy=o.position.y-v.position.y
            fwd=dx*cy+dy*sy
            if fwd<0.5: continue
            if abs(-dx*sy+dy*cy)>4.5: continue
            if fwd<bf: bf=fwd; best=o
        return best

    def _back_veh(self, v, lane_id, others):
        teid=self.rn.lanes.get(lane_id,{}).get('inEdgeID','')
        cy=math.cos(v.position.yaw); sy=math.sin(v.position.yaw)
        best=None; bb=9999.0
        for o in others:
            if self.rn.lanes.get(o.current_lane_id,{}).get('inEdgeID','')!=teid: continue
            dx=v.position.x-o.position.x; dy=v.position.y-o.position.y
            fwd=dx*cy+dy*sy
            if fwd<0.5: continue
            if abs(-dx*sy+dy*cy)>4.5: continue
            if fwd<bb: bb=fwd; best=o
        return best

    # ── 障碍物 ───────────────────────────────────────────────
    def _obs_acc(self, v) -> float:
        cy=math.cos(v.position.yaw); sy=math.sin(v.position.yaw)
        mg=200.0
        for obs in self.fixed_obstacles:
            dx=obs.x-v.position.x; dy=obs.y-v.position.y
            fwd=dx*cy+dy*sy
            if fwd<=0: continue
            if abs(-dx*sy+dy*cy)>obs.radius+v.Width/2+0.5: continue
            mg=min(mg, fwd-v.Length/2-obs.radius)
        if mg<50:
            acc=-(v.position.speed**2)/(2*max(mg-MIN_STOP_DISTANCE,0.3))
            return float(np.clip(acc, float(v.minAccelerate), 0))
        return float(v.maxAccelerate)

    # ── 信号灯 ───────────────────────────────────────────────
    def _tl_col(self, lane_id):
        tl=self._tl_by_lane.get(lane_id)
        if not tl: return 'none'
        lane=self.rn.lanes.get(lane_id,{})
        idx={1:1,2:2,3:3,4:1,5:2}.get(abs(lane.get('index',2)),2)
        c=tl.get_color_for_index(idx).lower()
        return {'r':'red','g':'green','y':'yellow'}.get(c,'none')

    def _tl_acc(self, v, color, ll):
        if color not in ('red','yellow'): return float(v.maxAccelerate)
        rem=(1.0-v.progress)*ll
        if rem>JUNC_SLOW: return float(v.maxAccelerate)
        if rem<MIN_STOP_DISTANCE: return float(v.minAccelerate)
        acc=-(v.position.speed**2)/(2*max(rem-MIN_STOP_DISTANCE,0.3))
        return float(np.clip(acc, float(v.minAccelerate), 0))

    # ── 车道管理 ─────────────────────────────────────────────
    def _ensure_lane(self, v):
        if v.current_lane_id: return
        if not v.route_edge_ids: return
        idx=min(v.current_edge_idx, len(v.route_edge_ids)-1)
        lid=self.rn.get_best_lane_for_edge(v.route_edge_ids[idx], v.type)
        if lid: v.current_lane_id=lid

    def _next_lane(self, v) -> Optional[str]:
        lane = self.rn.lanes.get(v.current_lane_id, {})
        succs = lane.get('SuccessorLanes', [])
        ni = v.current_edge_idx + 1
        if ni < len(v.route_edge_ids):
            ne = v.route_edge_ids[ni]
            # 优先从 SuccessorLanes 中找匹配下一条路由边的车道
            for s in succs:
                if self.rn.lanes.get(s, {}).get('inEdgeID') == ne:
                    return s
            # SuccessorLanes 为空或无匹配时（井字形等路网未填该字段）：
            # 直接用路由中的下一条边查找最佳车道
            fallback = self.rn.get_best_lane_for_edge(ne, v.type)
            if fallback:
                return fallback
        # 路由已走完，看 SuccessorLanes 是否还有后继
        return succs[0] if succs else None

    def _advance(self, v):
        ov=v.progress-1.0; nxt=self._next_lane(v)
        if nxt:
            ce=self.rn.lanes.get(v.current_lane_id,{}).get('inEdgeID','')
            ne=self.rn.lanes.get(nxt,{}).get('inEdgeID','')
            if ne!=ce: v.current_edge_idx+=1
            cl=max(0.5,self.rn.get_lane_length(v.current_lane_id))
            nl=max(0.5,self.rn.get_lane_length(nxt))
            v.current_lane_id=nxt
            v.progress=max(0.0,min(ov*cl/nl,0.5))
            v.lc_timer=0.0
            # 换车道后重置yaw为车道方向
            r=self.rn.get_lane_center_at_progress(nxt, v.progress)
            if r:
                _, _, lane_yaw = r
                # 平滑过渡：取车道方向与当前方向的插值
                diff = _norm_angle(lane_yaw - v.position.yaw)
                v.position.yaw = _norm_angle(v.position.yaw + diff * 0.5)
        else:
            v.arrived=True; v.active=False

    def _preview(self, v, lid, ll, pp) -> Optional[Tuple[float,float,float]]:
        pp=min(max(pp, 0.0), 0.999)
        r=self.rn.get_lane_center_at_progress(lid, pp)
        if r: return r
        nxt=self._next_lane(v)
        if nxt:
            nl=max(0.5,self.rn.get_lane_length(nxt))
            op=min((pp-1)*ll/nl, 0.999)
            r=self.rn.get_lane_center_at_progress(nxt, max(0.0,op))
            if r: return r
        return self.rn.get_lane_center_at_progress(lid, 0.999)

    def _in_junc(self, lid) -> bool:
        eid=self.rn.lanes.get(lid,{}).get('inEdgeID','')
        return self.rn.edges.get(eid,{}).get('type',0)==1

    # ── 快照 ─────────────────────────────────────────────────
    def _snap(self, elapsed) -> Dict:
        vehs=[]
        for v in self.vehicles:
            vehs.append({
                'id':v.ID,'x':round(v.position.x,3),'y':round(v.position.y,3),
                'yaw':round(v.position.yaw,4),'speed':round(v.position.speed,3),
                'length':v.Length,'width':v.Width,'type':v.type,
                'active':v.active,'arrived':v.arrived,
                'laneId':v.current_lane_id,'progress':round(v.progress,4),
                'laneChanging':v.lc_timer>0,
            })
        def tl_phase_progress(t):
            """当前相位已消耗时间占比 (0~1)，用于进度环"""
            if not t.phase_durations: return 0.0
            total = t.phase_durations[t.current_phase_index % len(t.phase_durations)]
            if total <= 0: return 0.0
            elapsed_in_phase = total - t.to_next_phase_time
            return round(max(0.0, min(1.0, elapsed_in_phase / total)), 4)

        tls=[{
            'id': t.ID,
            'laneId': t.lane_id,
            'edgeId': self.rn.lanes.get(t.lane_id, {}).get('inEdgeID', ''),
            'color': t.current_color_str,
            'toNextPhaseTime': round(t.to_next_phase_time, 1),
            'currentPhaseIdx': t.current_phase_index,
            'phaseColors': ','.join(t.phase_colors),
            'phaseDurations': ','.join(str(round(d,1)) for d in t.phase_durations),
            'phaseProgress': tl_phase_progress(t),
        } for t in self.traffic_lights]
        return {'timeMs':self.time_ms,'vehicles':vehs,
                'trafficLights':tls,'stepElapsedMs':round(elapsed,2)}
