"""Talks to the simulator process only: staged trouble, resets, and where things really are, for scoring."""
import json
import os
import socket


class SimLink:
    def __init__(self, work):
        self.path, self.mine = str(work / "sim.ctl.sock"), str(work / f"ctl-{os.getpid()}.sock")
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
        self.socket.bind(self.mine)
        self.socket.settimeout(5)

    def __call__(self, do, **more):
        self.socket.sendto(json.dumps({"do": do, **more}).encode(), self.path)
        return json.loads(self.socket.recv(65536))
