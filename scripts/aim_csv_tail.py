"""Read-only CSV follower. Sent to python3 on the NUC over SSH."""
import os
import sys
import time
from pathlib import Path


def latest(directories):
    candidates = []
    for directory in directories:
        for path in directory.glob("infantry_tunnel_robot_????????_??????.csv"):
            try:
                if not path.is_symlink() and path.is_file():
                    stat = path.stat()
                    candidates.append((stat.st_mtime_ns, path, stat.st_ino))
            except FileNotFoundError:
                continue
    return max(candidates, default=(0, None, None))[1:]


def follow(directories, output):
    stream = None
    current = None
    scan_at = 0
    try:
        while True:
            now = time.monotonic()
            if now >= scan_at:
                scan_at = now + .5
                path, inode = latest(directories)
                if current != (path, inode) or (
                        stream and os.fstat(stream.fileno()).st_size < stream.tell()):
                    if stream:
                        stream.close()
                        stream = None
                    current = (path, inode)
                    if path:
                        try:
                            stream = path.open("rb")
                        except FileNotFoundError:
                            current = None
                            continue
                        output.write(b"#file\t" + bytes(path) + b"\n")
                        header = backlog = True
                    else:
                        output.write(b"#waiting\n")
                # Let a broken SSH pipe end the reader even when the CSV is idle.
                output.write(b"#ping\n")
            if stream:
                if header:
                    line = stream.readline()
                    if line.endswith(b"\n"):
                        output.write(line)
                        header = False
                        # Bound the initial transfer, retaining the CSV header.
                        offset = os.fstat(stream.fileno()).st_size - 10 * 1024**2
                        if offset > stream.tell():
                            stream.seek(offset)
                            stream.readline()
                    else:
                        stream.seek(0)
                if not header:
                    chunk = stream.read(256 * 1024)
                    end = chunk.rfind(b"\n") + 1
                    if end < len(chunk):
                        stream.seek(end - len(chunk), 1)
                    if end:
                        output.write(chunk[:end])
                    if len(chunk) == 256 * 1024 and end:
                        continue
                    if backlog:
                        output.write(b"#ready\n")
                        backlog = False
            output.flush()
            time.sleep(.025)
    finally:
        if stream:
            stream.close()


if __name__ == "__main__":
    home = Path.home()
    roots = (home / "Desktop/agkd/gkd-control-simpal", home / "GKD_Control")
    follow([root / sub for root in roots for sub in
            ("build", "build/linux/x86_64/debug/build")], sys.stdout.buffer)
