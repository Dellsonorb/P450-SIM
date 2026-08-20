#!/usr/bin/env python3
import json
import pathlib
import signal
import sys
import time


running = True


def stop(_signum, _frame):
    global running
    running = False


signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
pathlib.Path(sys.argv[1]).write_text(json.dumps({"state": "READY"}) + "\n")
while running:
    time.sleep(0.02)
