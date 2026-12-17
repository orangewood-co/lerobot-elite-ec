"""A loopback-only EC socket. No tests open a HID device or connect to an arm."""

import json
import socket
import socketserver
import threading
from types import SimpleNamespace

import pytest

from lerobot_robot_elite_ec import EliteECConfig


@pytest.fixture
def ec():
    results = {
        "getSoftVersion": "3.8.2",
        "getRobotMode": 2,
        "getRobotState": 0,
        "getServoStatus": True,
        "getMotorStatus": True,
        "get_estop_status": 0,
        "getCollisionState": 0,
        "get_collision_enable_status": 1,
        "getAutoRunToolNumber": 2,
        "poseMul": [36.19523, 92.03528, 4.40585, 0.35, -0.48, 0.72],
        "get_joint_pos": [0, -90, 90, -90, 90, 0],
        "get_tcp_pose": [300, -125, 500, 0, 0, 0],
        "moveBySpeedl": True,
        "stopl": True,
    }
    requests = []

    class Controller(socketserver.StreamRequestHandler):
        def handle(self):
            self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            for line in self.rfile:
                request = json.loads(line)
                requests.append(request)
                method = request["method"]
                value = results[method]
                response = {"jsonrpc": "2.0", "id": request["id"]}
                if isinstance(value, dict):
                    response.update(value)
                elif method == "getSoftVersion":
                    response["result"] = value
                else:
                    response["result"] = json.dumps(value)
                data = json.dumps(response).encode() + b"\n"
                if method == "poseMul":
                    self.wfile.write(data[:8])
                    data = data[8:]
                self.wfile.write(data)

    with socketserver.TCPServer(("127.0.0.1", 0), Controller) as server:
        thread = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
        thread.start()
        ip, port = server.server_address
        try:
            yield SimpleNamespace(
                config=EliteECConfig(ip=ip, port=port, enable_motion=True),
                requests=requests,
                results=results,
                motion=lambda: [r for r in requests if r["method"] in {"moveBySpeedl", "stopl"}],
            )
        finally:
            server.shutdown()
            thread.join()
