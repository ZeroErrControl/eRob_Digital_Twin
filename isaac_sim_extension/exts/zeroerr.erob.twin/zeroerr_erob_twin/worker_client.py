"""Run the open-source ZeroErr eRob Digital Twin solver in its own Python subprocess so Kit UI never stalls."""
import json
import os
from pathlib import Path
from queue import Queue
import subprocess
import threading


class Worker:
    def __init__(self, companion: Path):
        env = os.environ.copy()
        python = env.get("EROB_TWIN_PYTHON")
        repo_root = env.get("EROB_TWIN_ROOT")
        config = companion / "runtime_config.json"
        if config.is_file():
            cfg = json.loads(config.read_text(encoding="utf-8-sig"))
            python = python or cfg.get("python")
            repo_root = repo_root or cfg.get("repo_root")
        if not python:
            raise RuntimeError(
                "Set up the eRob Digital Twin Python runtime first (set EROB_TWIN_PYTHON or run setup_runtime.py)."
            )
        python_path = Path(python)
        if not python_path.is_absolute() or not python_path.is_file():
            raise RuntimeError(f"Configured solver Python does not exist: {python_path}")
        if repo_root:
            env["EROB_TWIN_ROOT"] = str(Path(repo_root).resolve())
        worker = companion / "runtime" / "worker.py"
        self.events = Queue()
        self.process = subprocess.Popen(
            [str(python_path), "-I", "-u", str(worker)],
            cwd=str(companion),
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        self.last_error = ""
        threading.Thread(target=self._read_errors, daemon=True).start()
        threading.Thread(target=self._read_events, daemon=True).start()

    def _read_errors(self):
        try:
            for line in self.process.stderr:
                if line.strip():
                    self.last_error = line.strip()[-400:]
        finally:
            self.process.stderr.close()

    def _read_events(self):
        try:
            for line in self.process.stdout:
                self.events.put(json.loads(line))
        except (OSError, ValueError) as exc:
            self.events.put({"error": str(exc)})
        finally:
            self.process.stdout.close()
            self.events.put({"error": "eRob Digital Twin runtime exited. " + self.last_error})

    def send(self, request):
        self.process.stdin.write(json.dumps(request, allow_nan=False) + "\n")
        self.process.stdin.flush()

    def close(self):
        def reap():
            try:
                self.send({"op": "quit"})
            except (BrokenPipeError, ValueError, OSError):
                pass
            finally:
                try:
                    self.process.stdin.close()
                except OSError:
                    pass
            try:
                self.process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

        threading.Thread(target=reap, daemon=True).start()
