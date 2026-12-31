"""Local R5 Studio for two in-memory arms. The physical station is only sampled via GET."""
from pathlib import Path
import json
import secrets
import sys
import time
import threading
from http.server import ThreadingHTTPServer
from urllib.parse import urlsplit

import numpy as np

HERE = Path(__file__).resolve().parent
STATION = Path.home() / "llm4robot-v2/third-party/GPT6-ARX5"
sys.path[:0] = [str(STATION), str(HERE.parents[1])]
from control import Controller
from app import Handler
from workbench_arms import ARM_CHANNELS
from harnesses.biforge.ready_pose import stable, measured, reference
from harnesses.biforge.v5_bridge import geometry, clearance
from harnesses.biforge.v5_station import StationWorld, quaternion

WEB = STATION / 'web'
HOST, PORT = '127.0.0.1', 18768


class Pair:
    def __init__(self):
        self.models = {a: Controller() for a in ARM_CHANNELS}
        self.world = StationWorld(STATION)
        self.geom = geometry()
        self.lock = threading.RLock()
        self.origin = '模拟初始姿态'

    def seed(self, kind):
        with self.lock:
            if any(c.enabled for c in self.models.values()):
                raise ValueError("先暂停模拟，再载入姿态")
            if kind == 'snapshot':
                s = measured(stable(STATION, self.world, 'disabled'))
                joints, opening = s['joints_rad'], s['opening']
                label = '未使能真机快照 · ' + time.strftime('%H:%M:%S')
            elif kind == 'reference':
                joints, opening = reference(STATION), dict.fromkeys(ARM_CHANNELS, 0.)
                label = '历史准备位 · 仅供对照'
            else:
                raise ValueError("未知姿态来源")
            for a, c in self.models.items():
                c.stop("已载入模拟姿态，仅改变虚拟机械臂")
                c.q = np.array(joints[a], dtype=float)
                c.target = c.q.copy()
                c.grip = c.grip_target = float(opening[a]) * 80
            self.origin = label

    def simulate(self, arm, data):
        with self.lock:
            if any(c.enabled for a,c in self.models.items() if a != arm) and data.get('action') != 'stop':
                raise ValueError('请先暂停另一只模拟臂')
            c = self.models[arm]
            c.command(data)
            if data.get('action') == 'reset':
                self.origin = '模拟姿态已重置'
            return c.snapshot()

    def report(self):
        with self.lock:
            s = dict(tcp={}, joints_rad={}, opening={})
            for arm,c in self.models.items():
                end = self.world.transforms[arm] @ c.kin.fk(c.q)
                s['tcp'][arm] = dict(xyz=(end[:3,3]+.14*end[:3,0]).tolist(),
                                     quat_wxyz=quaternion(end[:3,:3]).tolist())
                s['joints_rad'][arm] = c.q.tolist()
                s['opening'][arm] = c.grip/80
            return dict(source=self.origin, simulation=True, check=clearance(s,self.geom))

    def run(self, shutdown):
        while not shutdown.wait(.02):
            with self.lock:
                for c in self.models.values():
                    try:
                        c.tick()
                    except Exception:
                        c.stop('模拟计算出错，已暂停')


def files(token):
    page = (WEB/'index.html').read_text().replace('__TOKEN__',token)
    page = page.replace('R5 Studio · 机械臂工作台','R5 Studio · 双臂姿态模拟')
    page = page.replace('实机模式','离线模拟').replace('机械臂实时控制。','虚拟机械臂')
    page = page.replace('模型跟随实际关节反馈','模型跟随模拟关节角')
    page = page.replace('实机后端','模拟后端').replace('连接机械臂</button>', '模拟</button>')
    page = page.replace('</header>', '</header>'+(HERE/'panel.html').read_text())
    page = page.replace('</body>', '<script src="/preview.js" defer></script></body>')
    script = (WEB/'app.js').read_text().split('// Recording runs independently')[0]
    script = script.replace('function createCameraFeed(key) {','function createCameraFeed(key) { return;')
    script = script.replace('启用${workbenchArms[selectedArm].name}', '启用模拟${workbenchArms[selectedArm].name}')
    dual = (WEB/'dual.js').read_text().replace('暂无新鲜电机反馈','离线模拟')
    dual = dual.replace('已连接 · 未使能','模拟已暂停').replace('已使能','模拟已启用')
    dual = dual.replace('s.gripper_raw','s.gripper_mm').replace('s.gripper_command_raw','s.gripper_target_mm')
    dual = dual.replace('SDK 原始值','模拟 mm')
    return {'/':(page,'text/html'), '/app.js':(script,'text/javascript'), '/dual.js':(dual,'text/javascript'),
            '/preview.js':((HERE/'preview.js').read_text(),'text/javascript'),
            '/style.css':((WEB/'style.css').read_text()+'\n'+(HERE/'preview.css').read_text(),'text/css')}


class Preview(Handler):
    # Deliberately no fallthrough to any native command handler or proxy.
    def log_request(self, *args, **kwargs):
        pass

    def do_GET(self):
        if self.headers.get('Host') != self.server.authority:
            return self.send(403,dict(error='仅限本机'))
        path = urlsplit(self.path).path
        if path in self.server.files:
            data,ctype = self.server.files[path]
            return self.send(200, data.encode(),ctype+'; charset=utf-8')
        pair = self.server.pair
        if path == '/api/preview':
            return self.send(200,pair.report())
        with pair.lock:
            if path == '/api/arms':
                return self.send(200,dict(arms=[dict(id=a,channel=ARM_CHANNELS[a],state=c.snapshot())
                                                  for a,c in pair.models.items()]))
            for a,c in pair.models.items():
                if path == f'/api/arms/{a}/state' or (path == '/api/state' and a=='right'):
                    return self.send(200,c.snapshot())
        self.send(404,dict(error='无此模拟接口'))

    def do_POST(self):
        if (self.headers.get('Host') != self.server.authority
                or self.headers.get('Origin') != 'http://'+self.server.authority
                or not secrets.compare_digest(self.headers.get('X-Control-Token',''), self.server.token)):
            return self.send(403,dict(error='请从本机重新打开模拟页面'))
        try:
            n = int(self.headers.get('Content-Length', '0'))
            if not 0 < n <= 16384:
                raise ValueError('请求长度错误')
            body = json.loads(self.rfile.read(n))
            if not isinstance(body,dict):
                raise ValueError('请求格式错误')
            pair = self.server.pair
            if self.path == '/api/preview/load':
                pair.seed(body.get('source'))
                return self.send(200, pair.report())
            for a,channel in ARM_CHANNELS.items():
                if self.path == f'/api/arms/{a}/{channel}/command':
                    return self.send(200, pair.simulate(a,body))
            self.send(404,dict(error='无此模拟操作'))
        except (ValueError,TypeError,KeyError,RuntimeError,OSError) as exc:
            self.send(400,dict(error=str(exc)))


def main():
    if len(sys.argv) != 1:
        raise SystemExit('本程序只提供双臂模拟，不接受启动参数。')
    with ThreadingHTTPServer((HOST,PORT),Preview) as server:
        server.authority = f'{HOST}:{PORT}'
        server.token = secrets.token_urlsafe(32)
        server.files = files(server.token)
        server.pair = Pair()
        try:
            server.pair.seed('snapshot')
        except (ValueError,TypeError,KeyError,RuntimeError,OSError):
            print('未获得稳定的未使能快照，使用默认模拟姿态。',flush=True)
        done = threading.Event()
        thread = threading.Thread(target=server.pair.run,args=(done,),daemon=True)
        thread.start()
        print(f'R5 Studio 仅模拟 http://{server.authority}/',flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            done.set()
            thread.join()


if __name__ == '__main__':
    main()
