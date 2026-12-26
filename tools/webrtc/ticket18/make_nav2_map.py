#!/usr/bin/env python3
# Generate the clean free-space map used by the ticket 18 real Nav2 run.
# Usage: python3 make_nav2_map.py /tmp/t18_nav2_map
import argparse
from pathlib import Path

WIDTH = 100
HEIGHT = 80
RESOLUTION = 0.05
ORIGIN = (-2.5, -2.0)
BORDER = 4


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix', nargs='?', default='/tmp/t18_nav2_map')
    args = parser.parse_args()
    prefix = Path(args.prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    pixels = bytearray()
    for row in range(HEIGHT):
        for col in range(WIDTH):
            border = (col < BORDER or col >= WIDTH - BORDER or
                      row < BORDER or row >= HEIGHT - BORDER)
            pixels.append(0 if border else 254)
    pgm = prefix.with_suffix('.pgm')
    pgm.write_bytes(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode('ascii') + bytes(pixels))
    yaml = prefix.with_suffix('.yaml')
    yaml.write_text(
        f'image: {pgm}\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n',
        encoding='utf-8')
    print(yaml)


if __name__ == '__main__':
    main()
