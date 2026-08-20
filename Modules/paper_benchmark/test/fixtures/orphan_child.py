#!/usr/bin/env python3
import pathlib
import subprocess
import sys


child = subprocess.Popen((sys.executable, "-c", "import time; time.sleep(60)"))
pathlib.Path(sys.argv[1]).write_text(str(child.pid), encoding="utf-8")
