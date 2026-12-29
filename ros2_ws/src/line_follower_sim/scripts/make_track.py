#!/usr/bin/env python3
import argparse
import sys
from pathlib import Path

# Keep the entry-point path even with colcon --symlink-install.
scripts = Path(__file__).parent
if not (scripts / 'track.py').is_file():
    from ament_index_python.packages import get_package_share_directory

    scripts = Path(get_package_share_directory('line_follower_sim')) / 'scripts'
sys.path.insert(0, str(scripts))
from track import world  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description='Генерация SDF-мира с трассой для робота')
    parser.add_argument('--shape', choices=['straight', 'bend', 'wave'], required=True)
    parser.add_argument('--width', type=float, required=True, help='Ширина линии, м')
    parser.add_argument('--gap-start', type=float, default=None, help='Начало разрыва, м')
    parser.add_argument('--gap-end', type=float, default=None, help='Конец разрыва, м')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()

    case = {
        'shape': args.shape,
        'width': args.width,
        'gap': [args.gap_start, args.gap_end] if args.gap_start is not None else None,
    }
    args.out.write_text(world(case), encoding='utf-8')
    print(f'Записан мир: {args.out}')


if __name__ == '__main__':
    main()
