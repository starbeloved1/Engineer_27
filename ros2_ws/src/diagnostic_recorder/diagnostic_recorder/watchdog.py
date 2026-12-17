"""Keep a writer available while this launcher lives, including after owner handoff."""
import argparse
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import time

from .session import identity


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--owner', type=int, required=True)
    args, _ = parser.parse_known_args()
    owner = identity(args.owner)
    cache = Path('.cache') / ('diagnostics_' + os.getenv('ROS_DOMAIN_ID', '0'))
    cache.mkdir(parents=True, exist_ok=True)
    # Run once to register even if this domain already has a writer.
    first = True
    with (cache/'writer').open('a') as lock:
        while owner and identity(args.owner) == owner:
            if not first:
                time.sleep(1)
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    continue
                fcntl.flock(lock, fcntl.LOCK_UN)
                if identity(args.owner) != owner:
                    return
            first = False
            subprocess.run([sys.executable, '-m', 'diagnostic_recorder.recorder', *sys.argv[1:]],
                           check=False)


if __name__ == '__main__':
    main()
