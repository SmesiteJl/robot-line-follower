#!/usr/bin/env python3
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from track import world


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
