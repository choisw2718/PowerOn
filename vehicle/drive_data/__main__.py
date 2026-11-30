import argparse
from getpass import getpass
import json
from pathlib import Path

from . import DEFAULT_DIR, differences, current_differences
from .analysis import analyze_run, finite, write_samples
from .transfer import collect_pi, DEFAULT_REMOTE


def main():
    parser = argparse.ArgumentParser(description="Collect, compare and analyze drive sessions")
    commands = parser.add_subparsers(dest="action", required=True)
    sync = commands.add_parser("sync")
    sync.add_argument("target", help="Pi user@host")
    sync.add_argument("--remote-root", default=DEFAULT_REMOTE)
    sync.add_argument("--data-dir", type=Path, default=DEFAULT_DIR)
    sync.add_argument("--ask-password", action="store_true")
    compare = commands.add_parser("compare")
    compare.add_argument("first", type=Path)
    other = compare.add_mutually_exclusive_group()
    other.add_argument("second", type=Path, nargs="?")
    other.add_argument("--current", action="store_true", help="Compare the checkout's algorithm and hardware profile")
    analyze = commands.add_parser("analyze", help="Summarize a recorded drive and export sampled data")
    analyze.add_argument("run", type=Path)
    analyze.add_argument("--csv", type=Path, help="Write per-sample telemetry to a new CSV file")
    reference = analyze.add_mutually_exclusive_group()
    reference.add_argument("--reference-csv", type=Path, help="External straight-line measurements: t_s,distance_m")
    reference.add_argument("--straight-distance-m", type=float,
                           help="Forward distance for a session containing just one unpowered straight push")
    analyze.add_argument("--reference-offset-s", type=float, default=0.0,
                         help="Add this offset to external times to align them with the recorded session")
    args = parser.parse_args()
    if args.action == "sync":
        password = getpass("Pi password: ") if args.ask_password else None
        print(f"Received {collect_pi(args.target, args.remote_root, args.data_dir, password)} session(s).")
    elif args.action == "analyze":
        try:
            if args.reference_offset_s and not args.reference_csv:
                raise ValueError("--reference-offset-s requires --reference-csv")
            result, rows = analyze_run(args.run, args.reference_csv, finite(args.reference_offset_s),
                                       straight_distance_m=args.straight_distance_m)
            if args.csv is not None:
                write_samples(args.csv, rows)
        except (OSError, ValueError, TypeError, KeyError) as error:
            analyze.error(str(error))
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    else:
        first = json.loads((args.first / "manifest.json").read_text(encoding="utf-8"))
        if args.second:
            second = json.loads((args.second / "manifest.json").read_text(encoding="utf-8"))
            result = differences(first, second)
        else:
            result = current_differences(first)
            print("Current checkout comparison covers algorithm sources, hardware profile, CAD and declared revision.")
        print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
