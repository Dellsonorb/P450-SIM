#!/usr/bin/env python3
"""Aggregate one or more sealed paper trial roots into CSV tables."""

import argparse
import json
import pathlib

from paper_benchmark.analysis import analyze_roots, write_analysis


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("trial_roots", nargs="+", type=pathlib.Path)
    parser.add_argument("--output-dir", required=True, type=pathlib.Path)
    args = parser.parse_args()
    result = analyze_roots(args.trial_roots)
    manifest = write_analysis(result, args.output_dir)
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
