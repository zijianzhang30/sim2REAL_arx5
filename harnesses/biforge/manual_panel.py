"""Local proposal page. No Host connection, credentials, or motion commands."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import secrets
import sys
import tempfile
from time import monotonic, strftime
import numpy as np
from . import r5_capture
from .manual_pair import (ARMS, RUNTIME, ROOT, STATION, Halt, geometry, measured, private_runtime,
                          manual_entry, validate_request, StationWorld, verify_model)

from .ready_pose import errors, reference

ASSETS = ROOT/'scripts/manual_panel'
PORT = 18769
AUTHORITY = '127.0.0.1:'+str(PORT)


def session(root):
    private_runtime(root)
    try:
        data = json.loads((root/'manual-panel.json').read_bytes())
        os.kill(data['pid'],0)
    except (FileNotFoundError,ProcessLookupError):
        return dict(phase='idle')
    if data['phase']=='ready':
        if not re.fullmatch('[a-f0-9]{32}',data['nonce']) or not 0 < data['deadline']-monotonic() <= 60:
            return dict(phase='expired')
        if (root/('step-'+data['nonce'])).exists():
            return dict(phase='review')
    return {k:data[k] for k in ('phase','nonce','deadline','number') if k in data}


def submit(root,body):
    if not isinstance(body,dict) or set(body)!={'nonce','proposal'}:
        raise Halt('请求格式有误')
    validate_request(body['proposal'])
    current = session(root)
    if current['phase']!='ready' or current['nonce']!=body['nonce']:
        raise Halt('请等待本轮手动复核就绪')
    # Link an immutable complete proposal into a one-use slot, never overwrite or queue.
    path = root/('step-'+current['nonce'])
    with tempfile.NamedTemporaryFile(dir=root,mode='w') as tmp:
        json.dump(dict(body,expires=min(current['deadline'],monotonic()+3)),tmp)
        tmp.flush()
        os.link(tmp.name,path)
    return dict(accepted_for_review=True,dispatched=False)


def status(world,geom,goal=None):
    rows = r5_capture.state(STATION,world,include_command=True)
    s = measured(rows)
    mode = 'holding' if all(row['mode']=='holding' for row in rows.values()) else 'disabled'
    entry = manual_entry(s,geom,mode)
    check = entry['evidence']
    # Only a scalar comparison is displayed, never a motion target.
    deviation = errors(s,goal) if goal is not None else {}
    arms = {}
    for a in ARMS:
        pos,_ = world.convert(a,s['tcp'][a]['xyz'],s['tcp'][a]['quat_wxyz'],to_base=True)
        arms[a] = dict(reference_error=round(deviation[a],2) if a in deviation else None,
                       joints=np.round(rows[a]['joints'],2).tolist(),mode=rows[a]['mode'],
                       xyz=np.round(np.array(pos)*1000,1).tolist(),
                       gap=round(check['self_m'][a]*1000,2),links=check['closest_self_groups'][a])
    current = session(RUNTIME)
    if current['phase']=='ready' and entry['mode']!='review':
        current=dict(phase='blocked')
    if current['phase']=='idle' and entry['mode']=='inspect_only':
        current=dict(phase='inspect_only')
    return dict(stamp=strftime('%H:%M:%S'),arms=arms,session=current,warnings=check['warnings'])


class Panel(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def answer(self,code,data,mime='application/json'):
        if not isinstance(data,bytes):
            data=json.dumps(data,allow_nan=False,ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Content-Type',mime+'; charset=utf-8')
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.headers.get('Host')!=AUTHORITY:
            return self.answer(403,{})
        if self.path=='/status':
            try:
                data=status(self.server.world,self.server.geom,self.server.goal)
            except Exception:
                return self.answer(503,dict(error='反馈不可用或双臂未停稳'))
            return self.answer(200,data)
        assets={'/':('index.html','text/html'),'/panel.css':('panel.css','text/css'),
                '/panel.js':('panel.js','text/javascript')}
        if self.path not in assets:
            return self.answer(404,{})
        name,mime=assets[self.path]
        return self.answer(200,(ASSETS/name).read_bytes().replace(b'__NONCE__',self.server.token.encode()),mime)

    def do_POST(self):
        if (self.path!='/proposal' or self.headers.get('Host')!=AUTHORITY
                or self.headers.get('Origin')!='http://'+AUTHORITY
                or self.headers.get('Content-Type')!='application/json'
                or not secrets.compare_digest(self.headers.get('X-Panel-Key',''),self.server.token)):
            return self.answer(403,{})
        try:
            self.connection.settimeout(2)
            size=int(self.headers.get('Content-Length',0))
            if not 0 < size <= 512:
                raise Halt('请求无效')
            result=submit(RUNTIME,json.loads(self.rfile.read(size)))
        except (OSError,KeyError,ValueError,Halt,TypeError):
            return self.answer(409,dict(error='未接收提议。请核对终端和本轮状态，不要重复提交。'))
        return self.answer(202,result)


if __name__=='__main__':
    if len(sys.argv)!=1:
        raise SystemExit('网页仅接收单步提议')
    os.umask(0o077)
    verify_model(STATION)
    private_runtime(RUNTIME)
    with ThreadingHTTPServer(('127.0.0.1',PORT),Panel) as server:
        server.token=secrets.token_hex(32)
        server.world=StationWorld(STATION)
        server.geom=geometry()
        try:
            server.goal=reference(STATION)
        except (OSError,ValueError,Halt,TypeError,KeyError):
            server.goal=None
        print('R5 手动调整面板  http://'+AUTHORITY+'/',flush=True)
        server.serve_forever()
