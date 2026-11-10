#!/usr/bin/env python3
"""Compare one LaserScan from Slamtec's rplidar_node with one from my_rplidar (step 09).

Claude-written helper. Save one scan from each node, with the lidar standing still:

    ros2 topic echo --once --full-length /scan > official.yaml   # rplidar_node running
    ros2 topic echo --once --full-length /scan > mine.yaml       # lidar_node running
    python3 tools/compare_scans.py official.yaml mine.yaml scan_compare.svg

(--full-length matters: without it, ros2 topic echo cuts arrays after 128 values.)

Prints the fields to compare, how closely the two outlines match, and whether
yours fits better as-is, turned 180 degrees or mirrored (a sign error in step 03).
Writes an SVG with both scans drawn as points, seen from above, +x up.
"""
import math
import sys

import yaml


def load_scan(path):
    with open(path) as f:
        for doc in yaml.safe_load_all(f):
            if isinstance(doc, dict) and 'ranges' in doc:
                return doc
    sys.exit(f'{path}: no LaserScan found (was it saved with ros2 topic echo --once?)')


def points(scan):
    """Beams with a valid range as (x, y) in metres."""
    pts = []
    for i, r in enumerate(scan['ranges']):
        if isinstance(r, (int, float)) and math.isfinite(r) and \
                scan['range_min'] <= r <= scan['range_max']:
            a = scan['angle_min'] + i * scan['angle_increment']
            pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def match(a, b, tol=0.05):
    """Median distance from each point in a to the nearest point in b, and the share within tol."""
    if not a or not b:
        return float('nan'), 0.0
    d = sorted(min(math.hypot(x - u, y - v) for u, v in b) for x, y in a)
    return d[len(d) // 2], sum(1 for v in d if v <= tol) / len(d)


def write_svg(path, official, mine, size=600, span=None):
    span = span or max([max(abs(x), abs(y)) for x, y in official + mine] + [0.5])
    s = (size / 2 - 20) / span                       # metres -> pixels
    c = size / 2

    def dots(pts, colour, r):
        # ROS +x (forward) is drawn up, +y (left) is drawn left.
        return ''.join(f'<circle cx="{c - y * s:.1f}" cy="{c - x * s:.1f}" r="{r}" fill="{colour}"/>'
                       for x, y in pts)

    with open(path, 'w') as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size + 30}">'
                f'<rect width="100%" height="100%" fill="white"/>'
                f'<line x1="{c}" y1="{c}" x2="{c}" y2="{c - 40}" stroke="black" stroke-width="2"/>'
                f'<text x="{c + 4}" y="{c - 30}" font-size="12">+x (front)</text>'
                f'{dots(official, "#d9822b", 2.5)}{dots(mine, "#1f5fbf", 1.5)}'
                f'<text x="10" y="{size + 20}" font-size="13">'
                f'<tspan fill="#d9822b">orange: rplidar_node</tspan>   '
                f'<tspan fill="#1f5fbf">blue: my_rplidar</tspan>   '
                f'grid scale: {span:.1f} m to the edge</text></svg>')


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    official, mine = load_scan(sys.argv[1]), load_scan(sys.argv[2])
    svg = sys.argv[3] if len(sys.argv) > 3 else 'scan_compare.svg'

    print(f'{"field":<18}{"rplidar_node":>16}{"my_rplidar":>16}')
    for key in ('angle_min', 'angle_max', 'angle_increment', 'range_min', 'range_max', 'scan_time'):
        print(f'{key:<18}{official[key]:>16.4f}{mine[key]:>16.4f}')
    print(f'{"frame_id":<18}{official["header"]["frame_id"]:>16}{mine["header"]["frame_id"]:>16}')
    print(f'{"beams":<18}{len(official["ranges"]):>16}{len(mine["ranges"]):>16}')
    po, pm = points(official), points(mine)
    print(f'{"beams with a range":<18}{len(po):>16}{len(pm):>16}')

    variants = {
        'as-is': pm,
        'turned 180 deg': [(-x, -y) for x, y in pm],
        'mirrored (y -> -y)': [(x, -y) for x, y in pm],
    }
    print('\nHow well my_rplidar lies on rplidar_node (median gap, share within 5 cm):')
    results = {name: match(v, po) for name, v in variants.items()}
    for name, (med, share) in results.items():
        print(f'  {name:<20} median {med * 100:6.1f} cm   within 5 cm: {share * 100:5.1f} %')
    best = min(results, key=lambda n: results[n][0])
    print(f'\nBest fit: {best}.', 'Outlines line up.' if best == 'as-is' else
          'Check step 03 (sign or 180 deg turn) and flip_x_axis on rplidar_node.')

    write_svg(svg, po, pm)
    print(f'Wrote {svg}')


if __name__ == '__main__':
    main()
