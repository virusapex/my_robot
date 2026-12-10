"""Control the AutoRace 2026 Gazebo world: traffic light, barrier gate, and random draw."""
import argparse
import math
import random
import subprocess
import time

WORLD = 'autorace_2026'
LIGHT_XY = (-0.605380, -1.321495)
LIGHT_YAW = -1.256637
LIGHT_Z = {'red': 0.164, 'yellow': 0.146, 'green': 0.128}
GATE_POSE = (-1.02, -0.65, 0.05)


def _set_pose(name: str, x: float, y: float, z: float, yaw: float = 0.0, roll: float = 0.0) -> None:
    if roll != 0.0:
        qx, qw = math.sin(roll / 2.0), math.cos(roll / 2.0)
        orient = f'orientation: {{x: {qx:.6f}, w: {qw:.6f}}}'
    else:
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        orient = f'orientation: {{z: {qz:.6f}, w: {qw:.6f}}}'
    req = f'name: "{name}", position: {{x: {x:.6f}, y: {y:.6f}, z: {z:.6f}}}, {orient}'
    res = subprocess.run(
        [
            'gz', 'service', '-s', f'/world/{WORLD}/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', req,
        ],
        check=True, capture_output=True, text=True,
    )
    if 'data: true' not in res.stdout:
        raise RuntimeError(f'Gazebo rejected set_pose for {name}: {res.stdout} {res.stderr}')


def set_light(color: str) -> None:
    x, y = LIGHT_XY
    for name, z_on in LIGHT_Z.items():
        _set_pose(f'light_{name}', x, y, z_on if name == color else -1.0, yaw=LIGHT_YAW)
    print(f'Traffic light -> {color}')


def cycle_light(seed: int | None = None) -> None:
    rng = random.Random(seed)
    red_s = rng.uniform(1.0, 3.0)
    yellow_s = rng.uniform(2.0, 4.0)
    set_light('red')
    time.sleep(red_s)
    set_light('yellow')
    time.sleep(yellow_s)
    set_light('green')


def set_gate(state: str) -> None:
    angle = -math.pi / 2.0 if state == 'open' else 0.0
    _set_pose('gate_boom', *GATE_POSE, roll=angle)
    print(f'Barrier gate -> {state}')


def set_layout(first: str, occupied: str) -> None:
    y_left, y_right = 1.532, 1.908
    ys = (y_left, y_right, y_left) if first == 'left' else (y_right, y_left, y_right)
    for idx, (x, y) in enumerate(zip((-0.19, -0.68, -1.17), ys), start=1):
        _set_pose(f'work_block_{idx}', x, y, 0.0)
    park_x = -1.22 if occupied == 'left' else -0.68
    _set_pose('parking_marker', park_x, 0.87, 0.0)
    print(f'Layout -> first_block={first}, occupied_bay={occupied}')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)

    p_light = sub.add_parser('light', help='Set or cycle traffic light')
    p_light.add_argument('state', choices=('red', 'yellow', 'green', 'cycle'))
    p_light.add_argument('--seed', type=int, default=None)

    p_gate = sub.add_parser('gate', help='Open or close barrier gate')
    p_gate.add_argument('state', choices=('open', 'close'))

    p_layout = sub.add_parser('layout', help='Place roadwork blocks and parking marker')
    p_layout.add_argument('--first', choices=('left', 'right'), default='left')
    p_layout.add_argument('--occupied', choices=('left', 'right'), default='left')
    p_layout.add_argument('--random', action='store_true', help='Choose random draw')
    p_layout.add_argument('--seed', type=int, default=None)

    args = parser.parse_args()
    if args.cmd == 'light':
        if args.state == 'cycle':
            cycle_light(args.seed)
        else:
            set_light(args.state)
    elif args.cmd == 'gate':
        set_gate(args.state)
    elif args.cmd == 'layout':
        if args.random:
            rng = random.Random(args.seed)
            first = rng.choice(('left', 'right'))
            occupied = rng.choice(('left', 'right'))
        else:
            first, occupied = args.first, args.occupied
        set_layout(first, occupied)


if __name__ == '__main__':
    main()
