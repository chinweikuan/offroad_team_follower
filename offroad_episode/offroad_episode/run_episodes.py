"""Run episodes one after another, each in a fresh simulation (ADR 0013).

    ros2 run offroad_episode run_episodes --scenarios S1 S4 --seeds 100000-100009 \\
        --out /root/ws/runs/test

For each scenario and seed, this launches episode.launch.py in its own process group and
Gazebo partition, waits for /episode/status to say the episode ended, then stops the
launch with SIGINT, which makes the recorder save, and kills whatever is left. It writes:

    <out>/<scenario>_<seed>.npz    the recording (offroad_observation's recorder)
    <out>/<scenario>_<seed>.json   scenario, seed, method, why it ended, times, commit,
                                   and gaps between recorded rows
    <out>/logs/<scenario>_<seed>.log

An episode that does not end within --timeout seconds of real time, or whose launch
exits on its own, is stopped and recorded as such; the next one runs anyway.
"""

import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from offroad_msgs.msg import EpisodeStatus
from rclpy.qos import DurabilityPolicy, QoSProfile

from offroad_episode.ending import End

STOP_WAIT = 30.0  # s of real time for the launch to stop after SIGINT
LATE_ROW = 0.15  # s of simulated time between rows recorded every 0.1 s


def parse_seeds(text: str) -> list[int]:
    """'100000-100002,100010' -> [100000, 100001, 100002, 100010]."""
    seeds = []
    for part in text.split(','):
        if '-' in part:
            first, last = (int(v) for v in part.split('-'))
            seeds.extend(range(first, last + 1))
        elif part:
            seeds.append(int(part))
    return seeds


def row_gaps(path: Path) -> dict:
    """Gaps between rows within the episode. Gazebo does not wait for the nodes: a node
    that falls behind for a moment leaves simulated time without observations."""
    with np.load(path) as data:
        time, start = data['time'], float(data['episode_start'])
    gaps = np.diff(time[time >= start]) if start >= 0 else np.array([])
    if gaps.size == 0:
        return {}
    return {'max_row_gap': round(float(gaps.max()), 3),
            'late_rows': int(np.count_nonzero(gaps > LATE_ROW))}


def git_commit() -> str:
    try:
        return subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], capture_output=True,
                              text=True, check=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return 'unknown'


class Runner:
    def __init__(self, out: Path, method: str, timeout: float, real_time_factor: str,
                 launch_args: tuple[str, ...] = ()):
        self.out = out
        self.method = method
        self.launch_args = tuple(launch_args)
        self.timeout = timeout
        self.real_time_factor = real_time_factor
        self.commit = git_commit()
        self.node = rclpy.create_node('episode_runner')

    def run(self, scenario: str, seed: int) -> dict:
        name = f'{scenario}_{seed}'
        (self.out / 'logs').mkdir(parents=True, exist_ok=True)
        log = open(self.out / 'logs' / f'{name}.log', 'w')
        env = dict(os.environ, GZ_PARTITION=f'episode_{os.getpid()}_{name}')
        command = ['ros2', 'launch', 'offroad_episode', 'episode.launch.py',
                   f'scenario:={scenario}', f'seed:={seed}', f'method:={self.method}',
                   f'output_dir:={self.out}', f'episode:={name}',
                   f'real_time_factor:={self.real_time_factor}', *self.launch_args]
        statuses = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # A fresh subscription per episode, so nothing of the last episode is received.
        subscription = self.node.create_subscription(
            EpisodeStatus, '/episode/status', statuses.append, latched)
        began = time.monotonic()
        launch = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env,
                                  start_new_session=True)
        result = {'scenario': scenario, 'seed': seed, 'method': self.method,
                  'launch_args': list(self.launch_args), 'commit': self.commit}
        try:
            while True:
                rclpy.spin_once(self.node, timeout_sec=0.2)
                ended = [s for s in statuses if s.status == EpisodeStatus.STATUS_ENDED]
                if ended:
                    status = ended[-1]
                    stamp = status.header.stamp.sec + status.header.stamp.nanosec * 1e-9
                    result.update(end=End(status.end).name.lower(), failure=status.failure,
                                  detail=status.detail, start_time=status.start_time,
                                  episode_seconds=round(stamp - status.start_time, 2))
                    break
                if launch.poll() is not None:
                    result.update(end='crashed', failure=True,
                                  detail=f'the launch exited with code {launch.returncode}')
                    break
                if time.monotonic() - began > self.timeout:
                    result.update(end='timeout', failure=True,
                                  detail=f'no end within {self.timeout:.0f} s of real time')
                    break
        finally:
            self.node.destroy_subscription(subscription)
            self.stop(launch)
            log.close()
        result['wall_seconds'] = round(time.monotonic() - began, 1)
        recording = self.out / f'{name}.npz'
        result['saved'] = recording.exists()
        if result['saved']:
            result.update(row_gaps(recording))
        (self.out / f'{name}.json').write_text(json.dumps(result, indent=2) + '\n')
        return result

    @staticmethod
    def stop(launch: subprocess.Popen):
        """SIGINT to the launch, which passes it on to its nodes once, so the recorder
        saves; then kill whatever is left in the group."""
        group = launch.pid  # start_new_session made it the group's leader
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=STOP_WAIT)
            except subprocess.TimeoutExpired:
                pass
        try:
            os.killpg(group, signal.SIGKILL)  # Gazebo sometimes ignores SIGINT
        except ProcessLookupError:
            pass
        launch.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--scenarios', nargs='+', required=True, help='S1 to S8')
    parser.add_argument('--seeds', required=True, help='e.g. 100000-100009,100020')
    parser.add_argument('--out', type=Path, required=True, help='output directory')
    parser.add_argument('--method', default='none')
    parser.add_argument('--timeout', type=float, default=180.0,
                        help='s of real time per episode')
    parser.add_argument('--real-time-factor', default='0', help='0 runs as fast as it can')
    parser.add_argument('--launch-args', nargs='*', default=[],
                        help='more name:=value arguments for episode.launch.py, recorded')
    parser.add_argument('--skip-done', action='store_true',
                        help='skip episodes that already have a .json')
    args = parser.parse_args()

    args.out = args.out.resolve()
    rclpy.init()
    try:
        runner = Runner(args.out, args.method, args.timeout, args.real_time_factor,
                        args.launch_args)
        for scenario in args.scenarios:
            for seed in parse_seeds(args.seeds):
                if args.skip_done and (args.out / f'{scenario}_{seed}.json').exists():
                    continue
                r = runner.run(scenario, seed)
                print(f"{scenario} {seed}: {r['end']} after {r.get('episode_seconds', '-')} s "
                      f"of simulated time, {r['wall_seconds']} s of real time, largest gap "
                      f"{r.get('max_row_gap', '-')} s{'' if r['saved'] else ', NOT SAVED'}",
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
