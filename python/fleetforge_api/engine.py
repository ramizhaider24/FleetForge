"""Async wrapper around the C++ engine server (line-delimited JSON over stdin/stdout)."""
import asyncio
import json
import os
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def server_path():
    for cand in (os.environ.get("FF_SERVER"), ROOT / "build" / "ff_server", ROOT / "build-linux" / "ff_server"):
        if cand and Path(cand).is_file():
            return str(cand)
    raise FileNotFoundError("ff_server not built; run ./ff build")


class EngineError(RuntimeError):
    pass


class Engine:
    def __init__(self):
        self.proc = None
        self.lock = asyncio.Lock()
        self.restarts = 0
        self.last_step_s = 0.0

    async def start(self):
        self.proc = await asyncio.create_subprocess_exec(server_path(), stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, limit=64 * 1024 * 1024)

    @property
    def alive(self):
        return self.proc is not None and self.proc.returncode is None

    async def request(self, msg: dict) -> dict:
        async with self.lock:
            if not self.alive:
                raise EngineError("engine not running")
            t0 = time.perf_counter()
            self.proc.stdin.write((json.dumps(msg) + "\n").encode())
            await self.proc.stdin.drain()
            line = await self.proc.stdout.readline()
            if not line:
                raise EngineError("engine exited")
            self.last_step_s = time.perf_counter() - t0
            resp = json.loads(line)
            if resp.get("type") == "error":
                raise EngineError(resp["message"])
            return resp

    async def stop(self):
        if self.alive:
            try:
                self.proc.stdin.write(b'{"cmd":"shutdown"}\n')
                await self.proc.stdin.drain()
                await asyncio.wait_for(self.proc.wait(), 3)
            except Exception:
                self.proc.kill()
        self.proc = None
