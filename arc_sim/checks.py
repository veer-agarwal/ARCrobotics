"""Host-side checks of a run's outputs. The live checkers that need ROS run in
the container (arc_sim/backends/gazebo.py check_commands); these read files
the run wrote to runs/<run>/.

    python3 -m arc_sim.checks aim-csv RUN_DIR/autoaim [--min-rows N]
"""
import argparse
import csv
import glob
import os
import sys


def aim_csv(directory, min_rows=20):
    """(ok, message): aim_metrics.py wrote a per-run CSV here with data rows.

    aim_metrics.py writes one row per aim solution as it arrives, so a live run
    has rows before it stops. The values themselves are not judged: aim error
    thresholds are not agreed yet (see ROADMAP.md, open inputs).
    """
    files = sorted(glob.glob(os.path.join(directory, 'run_*.csv')), key=os.path.getmtime)
    if not files:
        return False, f'no run_*.csv in {directory}: aim_metrics.py did not log'
    with open(files[-1], encoding='utf-8', newline='') as handle:
        rows = list(csv.reader(handle))
    data = len(rows) - 1
    name = os.path.basename(files[-1])
    if data < min_rows:
        return False, f'{name}: {max(data, 0)} rows, fewer than {min_rows}'
    return True, f'{name}: {data} aim solutions logged ({len(rows[0])} columns)'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='check', required=True)
    p = sub.add_parser('aim-csv')
    p.add_argument('directory')
    p.add_argument('--min-rows', type=int, default=20)
    args = parser.parse_args(argv)
    ok, message = aim_csv(args.directory, args.min_rows)
    print(('PASS  ' if ok else 'FAIL  ') + 'aim metrics: ' + message)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
