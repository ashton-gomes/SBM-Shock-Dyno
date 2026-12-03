#!/usr/bin/env python3
"""Offline CSV entry point using the logger's shared F-V analysis."""
import argparse
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dyno_analysis import add_analysis_arguments, process_file

def main():
    parser = argparse.ArgumentParser(description="Shock dyno force-velocity analysis")
    parser.add_argument("file", help="Captured CSV")
    add_analysis_arguments(parser)
    args = parser.parse_args()
    try:
        process_file(args.file, args)
    except (ValueError, OSError) as exc:
        parser.exit(2, f"Analysis error: {exc}\n")

if __name__ == "__main__":
    main()
