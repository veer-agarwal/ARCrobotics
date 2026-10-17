"""Run a command on a pseudo-terminal and copy its output to a log file.

    python3 -m arc_sim.ptyrun LOGFILE -- COMMAND [ARGS...]

`./arc up` starts the simulator in the background, but run-sim.sh calls
`docker compose run` on a service with `tty: true`, which expects a terminal.
Running it on a pseudo-terminal gives it one, so it behaves exactly as it does
when a person types the command, and its output still lands in the run log.

The command stays in this process's process group, so `./arc down` stops both
with one signal. Exit status is the command's.
"""
import os
import pty
import signal
import subprocess
import sys


def main(argv):
    if len(argv) < 3 or argv[1] != '--':
        sys.stderr.write(__doc__)
        return 2
    log_path, command = argv[0], argv[2:]
    master, slave = pty.openpty()
    child = subprocess.Popen(command, stdin=slave, stdout=slave, stderr=slave)
    os.close(slave)

    def forward(signum, frame):
        if child.poll() is None:
            child.send_signal(signum)
    signal.signal(signal.SIGTERM, forward)
    signal.signal(signal.SIGINT, forward)

    with open(log_path, 'ab', buffering=0) as log:
        while True:
            try:
                data = os.read(master, 65536)
            except OSError:          # EIO: every writer has closed the terminal
                break
            if not data:
                break
            log.write(data)
    os.close(master)
    return child.wait()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
