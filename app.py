"""app.py — RFSim Flask 后端，运行后访问 http://localhost:5000"""
import os, sys, tempfile, traceback
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from flask import Flask, request, jsonify, send_from_directory
from data_loader import RoadNetworkLoader, VehicleListLoader
from simulation_engine import TrafficSimEngine

app = Flask(__name__, static_folder='static', template_folder='templates')
app.config['MAX_CONTENT_LENGTH'] = 64 * 1024 * 1024

_sim: TrafficSimEngine = None
_net_dict: dict = None
_ready = False
_err   = ""


@app.route('/')
def index():
    return send_from_directory('templates', 'index.html')


@app.route('/api/upload', methods=['POST'])
def upload():
    global _sim, _net_dict, _ready, _err
    _ready = False; _err = ""

    if 'roadnet' not in request.files or 'vehicles' not in request.files:
        return jsonify({'ok': False, 'error': '需要上传路网(roadnet)和发车表(vehicles)'}), 400

    rn_path = vl_path = attr_path = perc_path = tl_path = None
    try:
        # ── 路网和发车表（必填）──────────────────────────────
        rn_fd, rn_path = tempfile.mkstemp(suffix='.xlsx')
        try:
            with os.fdopen(rn_fd, 'wb') as f:
                request.files['roadnet'].save(f)
        except Exception:
            os.close(rn_fd)
            raise

        vl_fd, vl_path = tempfile.mkstemp(suffix='.xlsx')
        try:
            with os.fdopen(vl_fd, 'wb') as f:
                request.files['vehicles'].save(f)
        except Exception:
            os.close(vl_fd)
            raise

        # ── 风险场参数CSV（可选）────────────────────────────
        if 'attr_csv' in request.files and request.files['attr_csv'].filename:
            attr_fd, attr_path = tempfile.mkstemp(suffix='.csv')
            try:
                with os.fdopen(attr_fd, 'wb') as f:
                    request.files['attr_csv'].save(f)
            except Exception:
                os.close(attr_fd)
                attr_path = None

        if 'perc_csv' in request.files and request.files['perc_csv'].filename:
            perc_fd, perc_path = tempfile.mkstemp(suffix='.csv')
            try:
                with os.fdopen(perc_fd, 'wb') as f:
                    request.files['perc_csv'].save(f)
            except Exception:
                os.close(perc_fd)
                perc_path = None

        # ── 信号灯文件（可选）────────────────────────────────
        if 'trafficlights' in request.files and request.files['trafficlights'].filename:
            tl_fd, tl_path = tempfile.mkstemp(suffix='.xlsx')
            try:
                with os.fdopen(tl_fd, 'wb') as f:
                    request.files['trafficlights'].save(f)
            except Exception:
                os.close(tl_fd)
                tl_path = None

        # ── 加载并初始化 ─────────────────────────────────────
        rn = RoadNetworkLoader()
        rn.load(rn_path)

        # 如果提供了独立的信号灯文件，加载并合并
        if tl_path:
            rn.load_traffic_lights(tl_path)

        vl = VehicleListLoader()
        vehs = vl.load(vl_path, rn)

        _net_dict = rn.to_frontend_dict()
        _sim = TrafficSimEngine(rn,
                                attr_csv=attr_path or '',
                                perc_csv=perc_path or '')
        _sim.add_vehicles(vehs)
        _sim.reset()
        _ready = True

        stats = {
            'nodes':        len(rn.nodes),
            'edges':        len(rn.edges),
            'lanes':        len(rn.lanes),
            'junctions':    len(rn.junctions),
            'trafficLights':len(rn.traffic_lights),
            'obstacles':    len(rn.fixed_obstacles),
            'vehicles':     len(vehs),
        }
        return jsonify({'ok': True, 'stats': stats, 'network': _net_dict})

    except Exception as e:
        _err = str(e)
        return jsonify({'ok': False, 'error': str(e), 'detail': traceback.format_exc()}), 500

    finally:
        # 无论成败，删除临时文件
        for p in (rn_path, vl_path, attr_path, perc_path, tl_path):
            if p and os.path.exists(p):
                try:
                    os.unlink(p)
                except OSError:
                    pass


@app.route('/api/step', methods=['POST'])
def step():
    if not _ready:
        return jsonify({'ok': False, 'error': '未初始化，请先上传文件'}), 400
    try:
        data = request.get_json(silent=True) or {}
        n    = max(1, min(int(data.get('steps', 1)), 50))
        state = None
        for _ in range(n):
            state = _sim.step()
        state['ok'] = True
        return jsonify(state)
    except Exception as e:
        return jsonify({'ok': False, 'error': str(e), 'detail': traceback.format_exc()}), 500


@app.route('/api/reset', methods=['POST'])
def reset():
    if not _ready:
        return jsonify({'ok': False, 'error': '未初始化'}), 400
    _sim.reset()
    return jsonify({'ok': True, 'timeMs': 0})


@app.route('/api/network')
def network():
    if not _net_dict:
        return jsonify({'ok': False, 'error': '路网未加载'}), 400
    return jsonify({'ok': True, 'network': _net_dict})


@app.route('/api/status')
def status():
    return jsonify({
        'ok':      True,
        'ready':   _ready,
        'timeMs':  _sim.time_ms if _sim else 0,
        'vehicles':len(_sim.vehicles) if _sim else 0,
        'error':   _err,
    })


if __name__ == '__main__':
    print("=" * 55)
    print("  RFSim 风险场交通仿真系统")
    print("  浏览器访问: http://localhost:5000")
    print("=" * 55)
    app.run(host='0.0.0.0', port=5000, debug=False, threaded=True)
