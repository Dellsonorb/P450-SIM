#!/usr/bin/env python3
import pathlib
import subprocess
import sys


child = subprocess.Popen(
    (sys.executable, "-c", "import time; time.sleep(60)"),
    start_new_session=True,
)
pathlib.Path(sys.argv[1]).write_text(str(child.pid), encoding="utf-8")
# Exit immediately and leave the child re-parented outside our original
# session.  It remains discoverable through the inherited ownership marker.
