#!/usr/bin/env python3
"""Generate five PDF+PNG benchmark figure classes from analysis CSVs."""

import argparse
import json
import pathlib

from paper_benchmark.plotting import generate_plots


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--analysis-dir", required=True, type=pathlib.Path)
    parser.add_argument("--output-dir", required=True, type=pathlib.Path)
    args = parser.parse_args()
    manifest = generate_plots(args.analysis_dir, args.output_dir)
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
