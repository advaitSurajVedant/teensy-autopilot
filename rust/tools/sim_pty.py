#!/usr/bin/env python3
"""Run a host simulation (stdin/stdout) behind a pseudo-terminal, so tools/bench.py
can talk to it like a Teensy. Linux/macOS only.

    python tools/sim_pty.py cargo run -q -p autopilot --example sim_bench_baro --features testkit
    # prints e.g. /dev/pts/5, then in another terminal:
    python tools/bench.py run baro --no-upload --auto --port /dev/pts/5
"""
import os
import pty
import select
import subprocess
import sys
import termios
import tty


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    master, slave = pty.openpty()
    tty.setraw(slave)  # no echo, no line editing
    attrs = termios.tcgetattr(slave)
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    print(os.ttyname(slave), flush=True)
    child = subprocess.Popen(sys.argv[1:], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    try:
        while child.poll() is None:
            ready, _, _ = select.select([master, child.stdout], [], [], 0.1)
            if master in ready:
                data = os.read(master, 4096)
                child.stdin.write(data.replace(b"\r", b"\n"))
            if child.stdout in ready:
                data = os.read(child.stdout.fileno(), 65536)
                if not data:
                    break
                os.write(master, data)
    except KeyboardInterrupt:
        pass
    finally:
        child.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
