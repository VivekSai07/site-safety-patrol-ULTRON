"""Bounded local persistence and selected-only archives; no network operations."""

import hashlib
import io
import json
import pickle
import queue
import re
import subprocess
import sys
import threading
import time
import zipfile
from concurrent.futures import Future
from pathlib import Path


def atomic_json(path, value):
    """Write JSON to `path` through a temporary file and an atomic rename."""
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False))
    temporary.replace(path)


class EvidenceWriter:
    """Bounded background writer for captured frames under `root/frames`."""

    def __init__(self, root, slots=2):
        self.root = Path(root)
        (self.root / "frames").mkdir()
        self.slots = threading.BoundedSemaphore(slots)
        self.requests = queue.Queue(maxsize=slots)
        self.pending = {}
        self.identities = set()
        self.acknowledged = set()
        self.lock = threading.Lock()
        self.saved = []
        self.closed = False
        self.process = subprocess.Popen(
            [sys.executable, "-m", "ultron.evidence_store", "--worker", str(self.root)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        self.sender = threading.Thread(target=self._send, name="sweep-save-send", daemon=True)
        self.receiver = threading.Thread(target=self._receive, name="sweep-save-receive", daemon=True)
        self.sender.start()
        self.receiver.start()

    def submit(self, frame, rgb, depth, timeout=10.0):
        if self.closed:
            raise RuntimeError("Writer closed")
        if not re.fullmatch(r"[A-Za-z0-9_-]+", frame["image_id"]):
            raise ValueError("Invalid capture ID")
        identity = frame["image_id"]
        with self.lock:
            if identity in self.identities:
                raise ValueError("Capture ID must never be reused")
            self.identities.add(identity)
        if not self.slots.acquire(timeout=timeout):
            raise RuntimeError("SAVE_BACKPRESSURE")
        future = Future()
        try:
            with self.lock:
                self.pending[identity] = future
            self.requests.put((dict(frame), rgb.copy(), depth.copy()), timeout=timeout)
            return future
        except BaseException:
            with self.lock:
                self.pending.pop(identity, None)
            self.slots.release()
            raise

    def _fail_pending(self, message):
        with self.lock:
            pending = list(self.pending.values())
            self.pending.clear()
        for future in pending:
            future.set_exception(RuntimeError(message))
            self.slots.release()

    def _send(self):
        try:
            while True:
                task = self.requests.get()
                # Both ends are our own private subprocess pipes, never external input.
                pickle.dump(task, self.process.stdin, protocol=4)
                self.process.stdin.flush()
                if task is None:
                    break
        except Exception:
            self._fail_pending("SAVE_WORKER_DISCONNECTED")
        finally:
            self.process.stdin.close()

    def _receive(self):
        try:
            while True:
                result = pickle.load(self.process.stdout)
                identity = result["image_id"]
                with self.lock:
                    future = self.pending.pop(identity, None)
                    if (
                        "error" not in result
                        and identity in self.identities
                        and identity not in self.acknowledged
                    ):
                        self.acknowledged.add(identity)
                        self.saved.append(result)
                if future is not None:
                    if "error" in result:
                        future.set_exception(RuntimeError(result["error"]))
                    else:
                        future.set_result(result)
                    self.slots.release()
        except Exception:
            self._fail_pending("SAVE_WORKER_DISCONNECTED")
        finally:
            self.process.stdout.close()

    def close(self, timeout=10.0):
        self.closed = True
        try:
            self.requests.put_nowait(None)
        except queue.Full:
            pass
        try:
            self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            _terminate(self.process)
        self.receiver.join(timeout=0.2)
        self._fail_pending("SAVE_WORKER_STOPPED")


def _save_frame(root, frame, rgb, depth):
    import numpy as np
    from PIL import Image

    relative = f"frames/{frame['image_id']}.png"
    path = root / relative
    buffer = io.BytesIO()
    Image.fromarray(rgb).save(buffer, format="PNG", compress_level=1)
    data = buffer.getvalue()
    temporary = path.with_suffix(".tmp")
    temporary.write_bytes(data)
    temporary.replace(path)
    depth_path = root / f"frames/{frame['image_id']}-depth.npy"
    with depth_path.with_suffix(".tmp").open("wb") as stream:
        np.save(stream, depth.astype(np.float32))
    depth_path.with_suffix(".tmp").replace(depth_path)
    frame.update(
        path=relative,
        sha256=hashlib.sha256(data).hexdigest(),
        bytes=len(data),
        depth=str(depth_path.relative_to(root)),
    )
    # Completed originals remain recoverable even if acknowledgement delivery fails.
    atomic_json(root / f"frames/{frame['image_id']}.json", frame)
    return frame


def _worker(root):
    while True:
        try:
            task = pickle.load(sys.stdin.buffer)
        except EOFError:
            break
        if task is None:
            break
        frame, rgb, depth = task
        try:
            result = _save_frame(root, frame, rgb, depth)
        except Exception as exc:
            result = {"image_id": frame["image_id"], "error": str(exc)}
        pickle.dump(result, sys.stdout.buffer, protocol=4)
        sys.stdout.buffer.flush()


def _terminate(process):
    process.terminate()
    try:
        process.wait(timeout=0.2)
    except subprocess.TimeoutExpired:
        process.kill()
        try:
            process.wait(timeout=0.2)
        except subprocess.TimeoutExpired:
            pass


def package_selected(root, manifest, *, budget_s=10.0, max_bytes=100_000_000):
    """Zip the manifest's selected evidence after checksum checks, within time and size budgets."""
    root = Path(root).resolve()
    started = time.monotonic()
    archive = root / "selected-evidence.zip"
    temporary = archive.with_suffix(".zip.tmp")
    total = 0
    paths = set()
    try:
        with zipfile.ZipFile(temporary, "w", compression=zipfile.ZIP_STORED) as bundle:
            for frame in manifest["selected"]:
                if time.monotonic() - started >= budget_s:
                    raise RuntimeError("PACKAGE_BUDGET")
                path = (root / frame["path"]).resolve()
                if not path.is_relative_to(root) or path == root:
                    raise ValueError("Evidence outside run")
                name = path.relative_to(root).as_posix()
                if name in paths:
                    continue
                data = path.read_bytes()
                if hashlib.sha256(data).hexdigest() != frame["sha256"]:
                    raise ValueError("Evidence checksum mismatch")
                total += len(data)
                if total > max_bytes:
                    raise RuntimeError("PACKAGE_SIZE_BUDGET")
                paths.add(name)
                bundle.writestr(name, data)
            bundle.writestr("selected-manifest.json", json.dumps(manifest, indent=2))
        if time.monotonic() - started >= budget_s:
            raise RuntimeError("PACKAGE_BUDGET")
        temporary.replace(archive)
        return {
            "status": "PACKAGED",
            "path": archive.name,
            "bytes": archive.stat().st_size,
            "image_bytes": total,
            "elapsed_s": time.monotonic() - started,
            "compression": "ZIP_STORED",
            "uploaded": False,
        }
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise


def package_bounded(root, *, budget_s=10.0):
    """The optional packager is terminable even if a filesystem operation stalls."""
    started = time.monotonic()
    process = subprocess.Popen(
        [sys.executable, "-m", "ultron.evidence_store", "--package", str(root), str(budget_s)],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        data, _ = process.communicate(timeout=budget_s)
        if process.returncode != 0:
            raise RuntimeError("PACKAGE_WORKER_FAILED")
        report = json.loads(data)
        report["worker_elapsed_s"] = time.monotonic() - started
        return report
    except subprocess.TimeoutExpired:
        _terminate(process)
        raise RuntimeError("PACKAGE_BUDGET_CLEANUP_DEFERRED") from None
    finally:
        process.stdout.close()


if __name__ == "__main__" and len(sys.argv) == 3 and sys.argv[1] == "--worker":
    _worker(Path(sys.argv[2]))
elif __name__ == "__main__" and len(sys.argv) == 4 and sys.argv[1] == "--package":
    directory = Path(sys.argv[2])
    manifest = json.loads((directory / "selected-manifest.json").read_text())
    print(json.dumps(package_selected(directory, manifest, budget_s=float(sys.argv[3]))))
