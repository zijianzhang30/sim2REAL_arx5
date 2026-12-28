"""Run the pinned PyRUA-Lean SAM3 implementation outside the Isaac interpreter."""

import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys


def _send(stream, data):
    stream.sendall(struct.pack('!I', len(data)))
    stream.sendall(data)


def _receive(stream, limit):
    def read_exact(size):
        data = bytearray(size)
        remaining = memoryview(data)
        while remaining:
            received = stream.recv_into(remaining)
            if not received:
                raise EOFError('SAM3 worker closed the connection')
            remaining = remaining[received:]
        return data

    size, = struct.unpack('!I', read_exact(4))
    if size > limit:
        raise ValueError(f'SAM3 message exceeds {limit} bytes')
    return read_exact(size)


class Sam3Worker:
    def __init__(self, python, checkpoint, official_source, log_path, timeout=120):
        self.python = str(python)
        self.checkpoint = str(checkpoint)
        self.official_source = str(official_source)
        self.log_path = log_path
        self.timeout = timeout
        self.process = self.connection = None

    def _start(self):
        parent, child = socket.socketpair()
        try:
            with self.log_path.open('ab') as log:
                self.process = subprocess.Popen(
                    [self.python, str(Path(__file__).resolve()), str(child.fileno()), self.checkpoint],
                    pass_fds=(child.fileno(),), stdout=log, stderr=log,
                    env={**os.environ, 'PYTHONPATH': self.official_source},
                )
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()
        parent.settimeout(self.timeout)
        self.connection = parent

    def segment(self, rgb, height, width, text_prompt, point, min_score):
        try:
            if self.connection is None:
                self._start()
            _send(self.connection, json.dumps({
                'shape': [height, width, 3], 'text_prompt': text_prompt, 'point': point,
                'min_score': min_score,
            }).encode())
            _send(self.connection, rgb)
            result = json.loads(_receive(self.connection, 64 * 1024))
        except (OSError, EOFError, ValueError) as exc:
            self.close()
            raise RuntimeError(f'SAM3 worker did not return a result: {exc}') from exc
        if result.get('error'):
            self.close()
            raise RuntimeError(result['error'])
        return result

    def close(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        if self.process is not None:
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
            self.process = None


def _serve(connection, checkpoint):
    import numpy as np
    from pyrualean.hosts.sam3_local import shared

    while True:
        try:
            request = json.loads(_receive(connection, 64 * 1024))
        except EOFError:
            return
        try:
            data = _receive(connection, 32 * 1024 * 1024)
            image = np.frombuffer(data, dtype=np.uint8).reshape(request['shape'])
            result = shared(checkpoint).segment(
                image, text_prompt=request['text_prompt'], point=request['point'],
                min_score=request['min_score'],
            )
            response = {'found': result.found}
            if result.found:
                rows, cols = np.nonzero(result.mask)
                response.update(centroid=[int(rows.mean()), int(cols.mean())], area_px=int(rows.size),
                                score=result.score, box=result.box)
        except (ValueError, RuntimeError, OSError, EOFError) as exc:
            response = {'error': f'{type(exc).__name__}: {exc}'}
        _send(connection, json.dumps(response).encode())


if __name__ == '__main__':
    with socket.socket(fileno=int(sys.argv[1])) as stream:
        _serve(stream, sys.argv[2])
