"""Linux synthetic map memory probe. Run with python3; requires /dev/shm."""
import mmap
import os
import tempfile
from pathlib import Path

MIB = 1024 * 1024
LAYERS = {
    "points (100k x 16 B)": 100000 * 16,
    "surface (100 x 100 x 128 B)": 100 * 100 * 128,
    "occupancy (101 x 101 x 31 x 1 B)": 101 * 101 * 31,
    "distance (100 x 100 x 4 B)": 100 * 100 * 4,
}


def shared_pss(pid, path):
    active = False
    total = 0
    for line in Path(f"/proc/{pid}/smaps").read_text().splitlines():
        if "-" in line.split()[0]:
            active = line.endswith(path)
        elif active and line.startswith("Pss:"):
            total += int(line.split()[1])
    return total / 1024


def measure(versions):
    length = sum(LAYERS.values()) * versions
    with tempfile.NamedTemporaryFile(dir="/dev/shm") as backing:
        backing.truncate(length)
        with mmap.mmap(backing.fileno(), length) as writer:
            for offset in range(0, length, mmap.PAGESIZE):
                writer[offset] = 1
            ready_r, ready_w = os.pipe()
            stop_r, stop_w = os.pipe()
            pid = os.fork()
            if pid == 0:
                try:
                    os.close(ready_r)
                    os.close(stop_w)
                    writer.close()
                    with mmap.mmap(backing.fileno(), length, access=mmap.ACCESS_READ) as reader:
                        sum(reader[::mmap.PAGESIZE])
                        os.write(ready_w, b'1')
                        os.read(stop_r, 1)
                finally:
                    os._exit(0)
            os.close(ready_w)
            os.close(stop_r)
            try:
                if os.read(ready_r, 1) != b'1':
                    raise RuntimeError("reader failed before mapping all pages")
                resident = sum(shared_pss(p, backing.name) for p in (pid, os.getpid()))
                print(f"{versions} version(s): payload {length / MIB:.3f} MiB, combined mapping PSS {resident:.3f} MiB")
            finally:
                os.close(stop_w)
                os.close(ready_r)
                os.waitpid(pid, 0)


if __name__ == "__main__":
    for name, size in LAYERS.items():
        print(f"{name}: {size / MIB:.3f} MiB")
    for count in (1, 2):
        measure(count)
