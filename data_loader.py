"""
data_loader.py — 路网 xlsx + 发车表 xlsx 加载器
完全自适应：路网/发车表更换后自动解析，无需改代码。
兼容后续加入 SignalLights / FixedObjects 工作表。
"""
import math
from typing import Dict, List, Optional, Tuple
import pandas as pd
from BHTSDataStruct import XY, XYVVAAYt, MovingObject, PerceptionArea, TrafficLight, FixedObstacle


# ─── 工具 ──────────────────────────────────────────────────
def _f(v, d=0.0):
    if v is None: return d
    try:
        f = float(v)
        return d if math.isnan(f) else f
    except: return d

def _i(v, d=0):
    try: return int(float(v))
    except: return d

def _s(v):
    if v is None: return ''
    s = str(v).strip()
    return '' if s.lower() == 'nan' else s

def _ids(v):
    s = _s(v)
    return [x.strip() for x in s.split('|') if x.strip()] if s else []

def _coords(v):
    pts = []
    for seg in _s(v).split('|'):
        seg = seg.strip().strip('()')
        parts = seg.split(',')
        if len(parts) >= 2:
            try: pts.append(XY(float(parts[0]), float(parts[1])))
            except: pass
    return pts

def _ints(v):
    return [int(x) for x in _s(v).split('|') if x.strip().lstrip('-').isdigit()]


# ─── 路网加载器 ────────────────────────────────────────────
class RoadNetworkLoader:
    def __init__(self):
        self.nodes:    Dict[int, Dict]   = {}
        self.edges:    Dict[str, Dict]   = {}
        self.lanes:    Dict[str, Dict]   = {}
        self.junctions:Dict[int, Dict]   = {}
        self.traffic_lights:  List[TrafficLight]  = []
        self.fixed_obstacles: List[FixedObstacle] = []
        self.road_markings = []
        self._centers: Dict[str, List[XY]] = {}   # 车道中心线缓存

        # 同一 edge 内的相邻车道索引（用于变道）
        # edge_id → [(lane_id, lateral_offset), ...]  按横向偏移从小到大排序
        self._edge_motor_lanes: Dict[str, List[str]] = {}

    def load(self, path: str):
        xl = pd.ExcelFile(path)
        sheets = xl.sheet_names
        print(f"[路网] 工作表: {sheets}")
        if 'Nodes'     in sheets: self._load_nodes(xl.parse('Nodes'))
        if 'Edges'     in sheets: self._load_edges(xl.parse('Edges'))
        if 'Lanes'     in sheets: self._load_lanes(xl.parse('Lanes'))
        if 'Junctions' in sheets: self._load_junctions(xl.parse('Junctions'))
        # 兼容扩展
        for sn in ('SignalLights','TrafficLights'):
            if sn in sheets: self._load_signals(xl.parse(sn)); break
        for sn in ('FixedObjects','Obstacles','FixedObstacles'):
            if sn in sheets: self._load_obstacles(xl.parse(sn)); break
        self._build_centers()
        self._build_edge_lane_index()
        print(f"[路网] 节点:{len(self.nodes)} 路段:{len(self.edges)} "
              f"车道:{len(self.lanes)} 交叉口:{len(self.junctions)} "
              f"信号灯:{len(self.traffic_lights)} 障碍物:{len(self.fixed_obstacles)}")

    def _load_nodes(self, df):
        for _, r in df.iterrows():
            nid = _i(r.get('ID'))
            self.nodes[nid] = {'ID':nid,'x':_f(r.get('x')),'y':_f(r.get('y'))}

    def _load_edges(self, df):
        for _, r in df.iterrows():
            eid = _s(r.get('ID'))
            self.edges[eid] = {
                'ID':eid,'type':_i(r.get('type')),
                'FromNodeID':_i(r.get('FromNodeID')),
                'ToNodeID':_i(r.get('ToNodeID')),
                'LaneNum':_i(r.get('LaneNum',1)),
            }

    def _load_lanes(self, df):
        for _, r in df.iterrows():
            lid = _s(r.get('ID'))
            lc  = _coords(_s(r.get('LeftLine_coords','')))
            rc  = _coords(_s(r.get('RightLine_coords','')))
            lt  = _ints(_s(r.get('LeftLine_types','')))
            rt  = _ints(_s(r.get('RightLine_types','')))
            self.lanes[lid] = {
                'ID':lid,
                'inEdgeID':_s(r.get('inEdgeID')),
                'index':_i(r.get('index')),
                'UserType':_i(r.get('UserType')),
                'Width':_f(r.get('Width',3.5)),
                'SpeedLimit':_f(r.get('SpeedLimit',20.0)),
                'StartPoint_x':_f(r.get('StartPoint_x')),
                'StartPoint_y':_f(r.get('StartPoint_y')),
                'EndPoint_x':_f(r.get('EndPoint_x')),
                'EndPoint_y':_f(r.get('EndPoint_y')),
                'LeftLine_coords':lc,'LeftLine_types':lt,
                'RightLine_coords':rc,'RightLine_types':rt,
                'PredecessorLanes':_ids(r.get('PredecessorLanes')),
                'SuccessorLanes':_ids(r.get('SuccessorLanes')),
            }

    def _load_junctions(self, df):
        for _, r in df.iterrows():
            jid = _i(r.get('ID'))
            self.junctions[jid] = {
                'ID':jid,
                'EdgeList':_ids(r.get('EdgeList')),
                'LaneList':_ids(r.get('LaneList')),
            }

    def _load_signals(self, df):
        for _, r in df.iterrows():
            pc_raw = _s(r.get('PhaseColors','gggg'))
            pd_raw = _s(r.get('PhaseDurations','30'))
            pc = [c.strip() for c in pc_raw.split(',') if c.strip()] or ['gggg']
            try: pd_list = [float(x) for x in pd_raw.split(',') if x.strip()]
            except: pd_list = [30.0]
            if not pd_list: pd_list = [30.0]
            n = max(len(pc), len(pd_list))
            while len(pc) < n: pc.append(pc[-1])
            while len(pd_list) < n: pd_list.append(pd_list[-1])
            self.traffic_lights.append(TrafficLight(
                ID=_i(r.get('ID')),
                edge_id=_s(r.get('EdgeID')), lane_id=_s(r.get('LaneID')),
                current_phase_index=_i(r.get('CurrentSigColorIndex')),
                to_next_phase_time=_f(r.get('toNextPhaseTime',30)),
                phase_colors=pc, phase_durations=pd_list,
            ))

    def _load_obstacles(self, df):
        for _, r in df.iterrows():
            x = _f(r.get('X', r.get('x',0)))
            y = _f(r.get('Y', r.get('y',0)))
            rad = _f(r.get('Radius', r.get('radius',1.0)), 1.0)
            self.fixed_obstacles.append(FixedObstacle(x=x,y=y,radius=rad))

    def load_traffic_lights(self, path: str):
        """从独立的信号灯文件加载信号灯数据并合并到路网"""
        xl = pd.ExcelFile(path)
        sheets = xl.sheet_names
        print(f"[信号灯] 工作表: {sheets}")
        # 尝试多种可能的工作表名
        for sn in ('SignalLights', 'TrafficLights', 'Sheet1', sheets[0] if sheets else None):
            if sn and sn in sheets:
                self._load_signals(xl.parse(sn))
                print(f"[信号灯] 从独立文件加载了 {len(self.traffic_lights)} 个信号灯")
                break

    # ── 车道中心线 ────────────────────────────────────────
    def _build_centers(self):
        for lid, lane in self.lanes.items():
            lp = lane['LeftLine_coords']
            rp = lane['RightLine_coords']
            if lp and rp:
                n = min(len(lp), len(rp))
                self._centers[lid] = [XY((lp[i].x+rp[i].x)/2,(lp[i].y+rp[i].y)/2) for i in range(n)]
            else:
                sx,sy = lane['StartPoint_x'],lane['StartPoint_y']
                ex,ey = lane['EndPoint_x'],lane['EndPoint_y']
                d = math.hypot(ex-sx,ey-sy)
                n = max(2, int(d/0.5))
                self._centers[lid] = [XY(sx+(ex-sx)*i/(n-1), sy+(ey-sy)*i/(n-1)) for i in range(n)]

    # ── 每条 edge 的机动车车道排序索引（用于变道）────────
    def _build_edge_lane_index(self):
        """
        对每条 edge 内的机动车道，按横向中心坐标从小到大排序，
        建立 edge_id → [lid1, lid2, lid3] 的有序列表。
        变道只允许在同一 edge 内、相邻 index 之间切换。
        """
        edge_map: Dict[str, List[Tuple]] = {}
        for lid, lane in self.lanes.items():
            if lane['UserType'] != 0:           # 只索引机动车道
                continue
            eid = lane['inEdgeID']
            if eid not in edge_map:
                edge_map[eid] = []
            # 用起点的平均坐标作为横向排序依据
            sx, sy = lane['StartPoint_x'], lane['StartPoint_y']
            edge_map[eid].append((sx, sy, lid))

        for eid, lst in edge_map.items():
            # 根据路段方向选排序轴
            e = self.edges.get(eid, {})
            fn = self.nodes.get(e.get('FromNodeID',0), {'x':0,'y':0})
            tn = self.nodes.get(e.get('ToNodeID',0), {'x':0,'y':0})
            dx = abs(tn['x']-fn['x']); dy = abs(tn['y']-fn['y'])
            if dx > dy:  # 东西方向路段 → 按 y 排序
                lst.sort(key=lambda t: t[1])
            else:         # 南北方向路段 → 按 x 排序
                lst.sort(key=lambda t: t[0])
            self._edge_motor_lanes[eid] = [t[2] for t in lst]

    def get_adjacent_lanes(self, lane_id: str) -> Tuple[Optional[str], Optional[str]]:
        """
        返回当前车道的左邻车道和右邻车道（同 edge 内相邻）。
        返回 (left_lane_id, right_lane_id)，无则为 None。
        """
        eid = self.lanes.get(lane_id, {}).get('inEdgeID', '')
        lanes = self._edge_motor_lanes.get(eid, [])
        if lane_id not in lanes:
            return None, None
        idx = lanes.index(lane_id)
        left  = lanes[idx-1] if idx > 0 else None
        right = lanes[idx+1] if idx < len(lanes)-1 else None
        return left, right

    # ── 查询接口 ─────────────────────────────────────────
    def get_lane_center_at_progress(self, lane_id: str, progress: float) -> Optional[Tuple[float,float,float]]:
        pts = self._centers.get(lane_id)
        if not pts or len(pts) < 2: return None
        progress = max(0.0, min(progress, 1.0))
        idx = progress * (len(pts)-1)
        i = min(int(idx), len(pts)-2)
        t = idx - i
        x = pts[i].x + t*(pts[i+1].x-pts[i].x)
        y = pts[i].y + t*(pts[i+1].y-pts[i].y)
        dx = pts[i+1].x-pts[i].x; dy = pts[i+1].y-pts[i].y
        return x, y, math.atan2(dy, dx)

    def get_lane_length(self, lane_id: str) -> float:
        pts = self._centers.get(lane_id)
        if not pts or len(pts) < 2:
            l = self.lanes.get(lane_id, {})
            return math.hypot(l.get('EndPoint_x',0)-l.get('StartPoint_x',0),
                              l.get('EndPoint_y',0)-l.get('StartPoint_y',0))
        return sum(math.hypot(pts[i+1].x-pts[i].x, pts[i+1].y-pts[i].y) for i in range(len(pts)-1))

    def get_lanes_for_edge(self, edge_id: str) -> List[str]:
        return [lid for lid,l in self.lanes.items() if l['inEdgeID']==edge_id]

    def get_best_lane_for_edge(self, edge_id: str, veh_type: int = 0) -> Optional[str]:
        lanes = self.get_lanes_for_edge(edge_id)
        motor = [l for l in lanes if self.lanes[l].get('UserType',0)==0]
        pool  = motor if motor else lanes
        # 优先选中间车道（最接近直行）
        if not pool: return None
        return pool[len(pool)//2]

    def get_map_bounds(self) -> Tuple[float,float,float,float]:
        if not self.nodes: return -120,120,-120,120
        xs = [n['x'] for n in self.nodes.values()]
        ys = [n['y'] for n in self.nodes.values()]
        m = 20
        return min(xs)-m, max(xs)+m, min(ys)-m, max(ys)+m

    def to_frontend_dict(self) -> Dict:
        lanes_out = []
        for lid, lane in self.lanes.items():
            lp = lane['LeftLine_coords']
            rp = lane['RightLine_coords']
            cp = self._centers.get(lid, [])
            # 降采样（每3点取1），减少传输量
            lanes_out.append({
                'id': lid,
                'edgeId': lane['inEdgeID'],
                'edgeType': self.edges.get(lane['inEdgeID'],{}).get('type',0),
                'userType': lane['UserType'],
                'width': lane['Width'],
                'speedLimit': lane['SpeedLimit'],
                'leftLine':   [{'x':p.x,'y':p.y} for p in lp[::3]],
                'rightLine':  [{'x':p.x,'y':p.y} for p in rp[::3]],
                'centerLine': [{'x':p.x,'y':p.y} for p in cp[::3]],
                'leftLineTypes':  lane['LeftLine_types'][::3],
                'rightLineTypes': lane['RightLine_types'][::3],
                'start': {'x':lane['StartPoint_x'],'y':lane['StartPoint_y']},
                'end':   {'x':lane['EndPoint_x'],  'y':lane['EndPoint_y']},
            })
        bounds = self.get_map_bounds()
        return {
            'nodes':  [{'id':n['ID'],'x':n['x'],'y':n['y']} for n in self.nodes.values()],
            'lanes':  lanes_out,
            'bounds': {'minX':bounds[0],'maxX':bounds[1],'minY':bounds[2],'maxY':bounds[3]},
            'obstacles': [{'x':o.x,'y':o.y,'radius':o.radius} for o in self.fixed_obstacles],
        }


# ─── 发车表加载器 ──────────────────────────────────────────
class VehicleListLoader:
    def load(self, path: str, rn: RoadNetworkLoader) -> List[MovingObject]:
        xl   = pd.ExcelFile(path)
        sheets = xl.sheet_names
        print(f"[发车表] 工作表: {sheets}")

        # 主表（兼容两种列名）
        vsheet = next((s for s in ('moving_agent_List','Vehicle_List','Vehicles') if s in sheets),
                      sheets[0] if sheets else None)
        df_v = xl.parse(vsheet) if vsheet else pd.DataFrame()

        # 属性参数
        df_a = xl.parse('AttrParam_List') if 'AttrParam_List' in sheets else pd.DataFrame()
        attr_map: Dict[int,List[float]] = {}
        for _, r in df_a.iterrows():
            vid = _i(r.get('VehicleID',0))
            attr_map[vid] = [_f(r.get(f'param{i}')) for i in range(1,16)]

        # 感知参数
        df_p = xl.parse('perception') if 'perception' in sheets else pd.DataFrame()
        perc_map: Dict[int,List[PerceptionArea]] = {}
        for _, r in df_p.iterrows():
            vid  = _i(r.get('VehicleID',0))
            vals = list(r.values)[1:]
            areas = []
            for g in range(len(vals)//3):
                b = g*3
                try:
                    d,a,dist = float(vals[b]),float(vals[b+1]),float(vals[b+2])
                    if not math.isnan(dist) and dist>0:
                        areas.append(PerceptionArea(d,a,dist))
                except: pass
            if areas: perc_map[vid] = areas

        vehicles = []
        for _, r in df_v.iterrows():
            vid = _i(r.get('moving_agentID', r.get('VehicleID',0)))
            if vid == -1: continue

            route_raw  = _s(r.get('RouteEdgeIDs',''))
            route_edges = [x.strip() for x in route_raw.split('|') if x.strip()]
            origin = _i(r.get('OriginNodeID',0))
            vtype  = _i(r.get('Type',0))
            ivx = _f(r.get('InitVx',0)); ivy = _f(r.get('InitVy',0))
            init_yaw = math.atan2(ivy,ivx) if (ivx or ivy) else 0.0

            # 起点位置
            sx,sy,syaw = self._spawn(origin, route_edges, rn, init_yaw)

            attr = attr_map.get(vid, [0.345,0.388,19.92,14.21]+[0.0]*11)
            while len(attr)<4: attr.append(0.0)

            lid = rn.get_best_lane_for_edge(route_edges[0], vtype) if route_edges else ''

            veh = MovingObject(
                ID=vid,
                Length=_f(r.get('Length',4.0)), Width=_f(r.get('Width',2.0)),
                type=vtype,
                maxSpeed=_f(r.get('maxSpeed',40.0)),
                desireSpeed=_f(r.get('desireSpeed',20.0)),
                minAccelerate=_f(r.get('minAccelerate',-8.0)),
                maxAccelerate=_f(r.get('maxAccelerate',2.0)),
                attr_param=attr,
                position=XYVVAAYt(x=sx,y=sy,Vx=0,Vy=0,ax=0,ay=0,yaw=syaw,t=0),
                PredictedPos=[],
                route_edge_ids=route_edges,
                origin_node_id=origin,
                dest_node_id=_i(r.get('DestNodeID',0)),
                preview_time=_f(r.get('PreviewTime',2.5)),
                init_time_ms=_i(r.get('InitTimeMs',0)),
                current_lane_id=lid,
            )
            vehicles.append(veh)

        print(f"[发车表] 已加载 {len(vehicles)} 辆车")
        return vehicles

    def _spawn(self, origin, route_edges, rn, fallback_yaw):
        if route_edges:
            lid = rn.get_best_lane_for_edge(route_edges[0])
            if lid:
                r = rn.get_lane_center_at_progress(lid, 0.0)
                if r: return r
        n = rn.nodes.get(origin)
        if n: return n['x'], n['y'], fallback_yaw
        return 0.0, 0.0, fallback_yaw
