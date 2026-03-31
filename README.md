# RFSim — 风险场交通仿真系统

基于风险场理论（Risk Field）的交通仿真系统，Flask 驱动，浏览器可视化。

## 快速启动

```bash
# 安装依赖
pip install -r requirements.txt

# 启动服务（默认 5000 端口）
python app.py
```

浏览器打开 **http://localhost:5000**

## 使用流程

1. 左侧「路网」选择路网 xlsx 文件
2. 左侧「发车表」选择发车表 xlsx 文件
3. 点击「🚀 加载并初始化」
4. 点击「▶ 运行」开始仿真
5. 滚轮缩放，拖拽平移，悬停查看车辆信息

## 文件结构

```
traffic_sim/
├── app.py               # Flask 后端（入口）
├── BHTSDataStruct.py    # 数据结构
├── data_loader.py       # 路网/发车表加载器（自适应）
├── simulation_engine.py # 仿真引擎（风险场+MOBIL变道）
├── risk_field.py        # 风险场实现（勿修改）
├── requirements.txt
├── templates/
│   └── index.html       # 网页前端
└── README.md
```

## 仿真模型说明

### 纵向控制
- **风险场控制律**：基于前方车辆风险场感知，三段式加减速
  - 低风险区（R < r_low）：加速接近期望速度
  - 中风险区（r_low ≤ R ≤ r_high）：保持当前速度
  - 高风险区（R > r_high）：制动避免碰撞
- **信号灯制动**：红/黄灯时按距离线性减速至停止线
- **障碍物制动**：检测前方固定障碍物并制动

### 横向控制
- **路径跟随（PD 控制）**：预瞄点误差 + 航向误差双闭环
- **自行车运动学模型**：仿真真实转向动力学

### 变道（MOBIL 模型 - 暂时禁用）
- 评估换道收益（目标车道加速度提升）
- 检查安全性（后车制动量 < 舒适极限）
- 检查间隙（前后车净间距 > 最小安全间距）
- 冷却时间防止频繁换道
- 交叉口内禁止换道
- **注意**：当前版本已移除 IDM，变道功能暂时禁用

## 路网文件格式

xlsx，含工作表：**Nodes / Edges / Lanes / Junctions**

后续扩展（自动识别）：
- `SignalLights` 或 `TrafficLights`：信号灯数据
- `FixedObjects` 或 `Obstacles`：固定障碍物 (X, Y, Radius)

## 发车表文件格式

xlsx，含工作表：**moving_agent_List（或 Vehicle_List）/ AttrParam_List / perception**

## 关键参数（simulation_engine.py 顶部）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `DT_MS` | 100 | 仿真步长（ms） |
| `MIN_STOP_DISTANCE` | 3.0 | 最小停车距离（m） |
| `RF_R0` | 0.345 | 期望风险（稳态跟车） |
| `RF_RMAX` | 0.6 | 最大可接受风险 |
| `LC_GAIN_THR` | 0.3 | 换道收益阈值（m/s²） |
| `LC_SAFE_DEC` | 4.0 | 换道安全减速极限（m/s²） |
| `LC_COOLDOWN` | 8.0 | 换道冷却时间（s） |
| `RF_SKIP` | 5.5 | 风险感知跳过自身距离（m） |
