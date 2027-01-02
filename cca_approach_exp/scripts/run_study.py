"""Runs the whole study and makes its tables and figures: E1 (pose_goal), E2 (full_sequence), the gamma study and the unrestricted run
for every robot, one robot and one run at a time, then the timings of the real-robot tasks, then the analysis.

Usage, in a shell with both workspaces sourced (see the README):  python3 run_study.py [options], e.g. --max-queries 3 for a quick test.
Start it with python3, not as an executable: on macOS, /usr/bin/env would drop the library paths of the workspaces.

Starts and stops everything it needs: the offline joint states and move_group of each robot, the experiment nodes without RViz, and the
validation server of the real-robot tasks. Everything is logged to the log directory, with the progress in progress.log. Stops at the first run
that fails. The results are collected in the log directory and only copied to the output directory when all runs have succeeded, so
that the output directory never has a mix of old and new results from an interrupted study.
"""
import argparse
import csv
import datetime
import os
import platform
import shutil
import signal
import subprocess
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.dirname(HERE)
DATA = os.path.join(PACKAGE, 'data')
NODE_OUTPUT = '/tmp'  # Where the nodes write their CSVs
EXPERIMENTS = ['pose_goal', 'full_sequence', 'gamma', 'unrestricted', 'real_tasks']
START_TIMEOUT = 180  # Seconds for move_group to start
STALL_TIMEOUT = 900  # Seconds without any output after which a run counts as hanging

SPOT_STATE = ['ros2', 'launch', 'spot_description', 'offline_state_publisher.launch.py', 'configuration:=ready', 'has_arm:=True',
              'kinematic_model:=mobile_manipulation']
SPOT_STACK = {
    'state_publisher': SPOT_STATE,
    # computeCartesianPath needs this frame, which the driver publishes on the real robot
    'odom_tf': ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'odom', '--child-frame-id', 'base_footprint'],
    'move_group': ['ros2', 'launch', 'spot_moveit_config', 'move_group.launch.py', 'kinematic_model:=mobile_manipulation']}
KINOVA_STACK = {
    'state_publisher': ['ros2', 'launch', 'cca_approach_exp', 'offline_state_publisher_kinova_gen3_7dof.launch.py', 'configuration:=Home'],
    'move_group': ['ros2', 'launch', 'kinova_gen3_7dof_robotiq_2f_85_moveit_config', 'move_group.launch.py']}
# --robots -> name in the file names, launch file, and programs that have to run next to it
ROBOTS = {'spot_arm': ('spot', 'cca_approach_exp_spot.launch.py', SPOT_STACK),
          'kinova': ('kinova', 'cca_approach_exp_kinova_gen3_7dof.launch.py', KINOVA_STACK),
          'spot_body_arm': ('spot_body_arm', 'cca_approach_exp_spot_body_arm.launch.py', SPOT_STACK)}


class StudyError(Exception):
    pass


class Process:
    """A program in its own process group, so that stopping it also stops everything it started"""

    def __init__(self, command, log_path):
        self.log_path = log_path
        with open(log_path, 'w') as log:
            # Programs started in the background of a shell ignore SIGINT, which ros2 launch needs to stop cleanly
            self.process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
                                            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))

    def log(self):
        with open(self.log_path, errors='replace') as f:
            return f.read()

    def group_alive(self):
        self.process.poll()
        try:
            os.killpg(self.process.pid, 0)
            return True
        except (ProcessLookupError, PermissionError):  # macOS gives the latter if only zombies are left
            return False

    def stop(self):
        for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
            if not self.group_alive():
                return
            try:
                os.killpg(self.process.pid, sig)
            except (ProcessLookupError, PermissionError):
                return
            end = time.time() + wait
            while self.group_alive() and time.time() < end:
                time.sleep(0.2)


class Study:
    def __init__(self, args):
        self.args = args
        self.results = os.path.join(args.log_dir, 'results')
        os.makedirs(self.results)
        self.stack = {}
        self.runs = []

    def log(self, message):
        line = f'[{datetime.datetime.now():%Y-%m-%d %H:%M:%S}] {message}'
        print(line, flush=True)
        with open(os.path.join(self.args.log_dir, 'progress.log'), 'a') as f:
            f.write(line + '\n')

    def start_stack(self, name, commands):
        self.log(f'Starting {", ".join(commands)} for {name}')
        self.stack = {k: Process(c, os.path.join(self.args.log_dir, f'{name}_{k}.log')) for k, c in commands.items()}
        end = time.time() + START_TIMEOUT
        while 'move_group' in self.stack and 'You can start planning now!' not in self.stack['move_group'].log():
            self.check_stack()
            if time.time() > end:
                raise StudyError(f'move_group did not start within {START_TIMEOUT} s, see {self.stack["move_group"].log_path}')
            time.sleep(1)
        time.sleep(5)  # Let the joint states arrive and the load settle
        self.check_stack()

    def check_stack(self):
        for name, p in self.stack.items():
            if p.process.poll() is not None or 'process has died' in p.log():
                raise StudyError(f'{name} stopped, see {p.log_path}')

    def stop_stack(self):
        for p in self.stack.values():
            p.stop()
        self.stack = {}

    def run(self, name, command, outputs, count=None):
        """Runs a launch file to its end, checks its CSVs and collects them. count: (name of a CSV, number of queries it must have)"""
        self.log(f'{name}: running')
        start = time.time()
        p = Process(command, os.path.join(self.args.log_dir, f'{name}.log'))
        try:
            while p.process.poll() is None:
                time.sleep(1)
                self.check_stack()
                if time.time() - os.path.getmtime(p.log_path) > STALL_TIMEOUT:
                    raise StudyError(f'{name} has had no output for {STALL_TIMEOUT} s, see {p.log_path}')
        finally:
            p.stop()
        # ros2 launch can return 0 even if the node has crashed
        if p.process.returncode != 0 or 'process has died' in p.log():
            raise StudyError(f'{name} failed (exit code {p.process.returncode}), see {p.log_path}')
        for output in outputs:
            path = os.path.join(NODE_OUTPUT, output)
            if not os.path.exists(path) or os.path.getmtime(path) < start - 1:
                raise StudyError(f'{name} did not write {path}, see {p.log_path}')
        if count:
            with open(os.path.join(NODE_OUTPUT, count[0])) as f:
                queries = {row[0] for row in csv.reader(f) if row and row[0].isdigit()}
            if len(queries) != count[1]:
                raise StudyError(f'{name}: {count[0]} has {len(queries)} queries instead of {count[1]}, see {p.log_path}')
        for output in outputs:
            shutil.copy2(os.path.join(NODE_OUTPUT, output), self.results)
        self.runs.append((name, (time.time() - start) / 60))
        self.log(f'{name}: done in {self.runs[-1][1]:.1f} min')

    def query_file(self, robot, unrestricted):
        """Path and number of queries"""
        name = f'queries_{robot}{"_unrestricted" if unrestricted else ""}.yaml'
        path = os.path.join(PACKAGE, 'queries', name)
        with open(path) as f:
            queries = yaml.load(f, getattr(yaml, 'CSafeLoader', yaml.SafeLoader))
        if self.args.max_queries and self.args.max_queries < len(queries['queries']):
            queries['queries'] = queries['queries'][:self.args.max_queries]
            path = os.path.join(self.args.log_dir, name)
            with open(path, 'w') as f:
                yaml.safe_dump(queries, f, sort_keys=False)
        return path, len(queries['queries'])

    def run_robot(self, option):
        robot, launch_file, stack = ROBOTS[option]
        experiments = [e for e in self.args.experiments if e != 'real_tasks']
        if not experiments:
            return
        self.start_stack(option, stack)
        for experiment in experiments:
            unrestricted = experiment == 'unrestricted'
            path, n = self.query_file(robot, unrestricted)
            main = f'planner_metrics_{"pose_goal_unrestricted" if unrestricted else experiment}_{robot}.csv'
            outputs = [main]
            if experiment == 'full_sequence':
                outputs.append(f'failure_causes_full_sequence_{robot}.csv')
            if experiment == 'pose_goal' and robot == 'spot':
                outputs.append('trajectories_pose_goal_spot.csv')  # For the figure of the end-effector paths
            self.run(f'{option}_{experiment}',
                     ['ros2', 'launch', 'cca_approach_exp', launch_file, 'rviz:=false', f'query_file:={path}',
                      f'experiment:={"pose_goal" if unrestricted else experiment}',
                      f'skip_star_planners:={str(self.args.skip_star_planners).lower()}'], outputs, (main, n))
        self.stop_stack()

    def run_real_tasks(self):
        self.start_stack('real_tasks', {'state_publisher': SPOT_STATE})
        self.run('real_tasks', ['ros2', 'launch', 'cca_approach_demo', 'exp_planning_times.launch.py'],
                 ['real_tasks_times.csv', 'real_tasks_paths.csv'])
        self.stop_stack()

    def write_run_info(self):
        def git(*args):
            return subprocess.run(['git', '-C', PACKAGE, *args], capture_output=True, text=True).stdout.strip()

        dirty = ' with uncommitted changes' if git('status', '--porcelain', '--untracked-files=no') else ''
        with open(os.path.join(self.results, 'run_info.txt'), 'w') as f:
            f.write(f'Written by run_study.py, {datetime.datetime.now():%Y-%m-%d %H:%M}\n'
                    f'Commit: {git("rev-parse", "--short", "HEAD")}{dirty}\n'
                    f'Machine: {platform.system()} {platform.release()}, {platform.machine()}, {os.cpu_count()} logical cores\n'
                    f'RRTstar and PRMstar: {"left out" if self.args.skip_star_planners else "included"}\nRuns:\n'
                    + ''.join(f'  {name}: {minutes:.1f} min\n' for name, minutes in self.runs))

    def main(self):
        self.log(f'Robots: {", ".join(self.args.robots)}. Experiments: {", ".join(self.args.experiments)}. RRTstar and PRMstar: '
                 f'{"left out" if self.args.skip_star_planners else "included"}. Logs: {self.args.log_dir}')
        for option in self.args.robots:
            self.run_robot(option)
        if 'real_tasks' in self.args.experiments:
            if 'spot_arm' in self.args.robots:
                self.run_real_tasks()
            else:
                self.log('real_tasks: left out, since it is done with spot_arm')
        if not self.runs:
            raise StudyError('Nothing to run')
        self.write_run_info()
        os.makedirs(self.args.output_dir, exist_ok=True)
        for name in sorted(os.listdir(self.results)):
            shutil.copy2(os.path.join(self.results, name), self.args.output_dir)
        self.log(f'All runs done. Copied the results to {self.args.output_dir}')
        # With all robots that have results there, also if only some were run now
        log_path = os.path.join(self.args.log_dir, 'analysis.log')
        with open(log_path, 'w') as f:
            code = subprocess.run([sys.executable, os.path.join(DATA, 'analyze_results.py'), self.args.output_dir], stdout=f,
                                  stderr=subprocess.STDOUT).returncode
        if code != 0:
            raise StudyError(f'The analysis failed, see {log_path}')
        self.log(f'Tables and figures are in {os.path.join(self.args.output_dir, "analysis")}')


def parse_args():
    parser = argparse.ArgumentParser(description='Runs the whole study and makes its tables and figures')
    parser.add_argument('--robots', nargs='+', choices=list(ROBOTS), default=list(ROBOTS), help='default: all')
    parser.add_argument('--experiments', nargs='+', choices=EXPERIMENTS, default=EXPERIMENTS, help='default: all')
    parser.add_argument('--skip-star-planners', action='store_true',
                        help='leave out RRTstar and PRMstar for all robots. They always use their full planning time and take most of the study')
    parser.add_argument('--max-queries', type=int, help='only the first queries of every file, for a test. The results then go to the log '
                        'directory unless --output-dir is given')
    parser.add_argument('--output-dir', help='where the results and analysis/ go, default: data/revision of this package')
    parser.add_argument('--log-dir', help='new directory for the logs, default: ~/cca_study_logs/<date and time>')
    parser.add_argument('--ros-domain-id', type=int, default=87, help='keeps the study apart from other ROS programs, default: 87')
    args = parser.parse_args()
    if args.max_queries is not None and args.max_queries < 1:
        parser.error('--max-queries must be at least 1')
    args.log_dir = os.path.abspath(args.log_dir or os.path.expanduser(f'~/cca_study_logs/{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}'))
    if os.path.exists(args.log_dir) and os.listdir(args.log_dir):
        parser.error(f'{args.log_dir} is not empty')
    args.output_dir = os.path.abspath(args.output_dir or (os.path.join(args.log_dir, 'output') if args.max_queries
                                                          else os.path.join(DATA, 'revision')))
    return args


def check_environment(args):
    """Finds missing packages before hours of runs rather than after"""
    packages = ['cca_approach_exp', 'cca_ros']
    if {'spot_arm', 'spot_body_arm'} & set(args.robots):
        packages += ['spot_description', 'spot_moveit_config', 'cca_spot']
    if 'kinova' in args.robots:
        packages += ['kinova_gen3_7dof_robotiq_2f_85_moveit_config', 'cca_kinova_gen3_7dof']
    if 'real_tasks' in args.experiments and 'spot_arm' in args.robots:
        packages += ['cca_approach_demo']
    if not shutil.which('ros2'):
        raise StudyError('ros2 not found. Source the ROS installation and both workspaces first, see the README')
    missing = [p for p in packages if subprocess.run(['ros2', 'pkg', 'prefix', p], capture_output=True).returncode != 0]
    if missing:
        raise StudyError(f'ROS packages not found: {", ".join(missing)}. Source both workspaces, see the README')
    if subprocess.run([sys.executable, '-c', 'import numpy, pandas, matplotlib'], capture_output=True).returncode != 0:
        raise StudyError(f'The analysis needs numpy, pandas and matplotlib in {sys.executable}')


def main():
    args = parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.ros_domain_id), ROS_LOCALHOST_ONLY='1', SPOT_ACCESSORIES='ARM')
    try:
        check_environment(args)
    except StudyError as e:
        sys.exit(f'STOPPED: {e}')
    # Also clean up when stopped with kill
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if sys.platform == 'darwin':  # Keep the machine awake until this script ends
        subprocess.Popen(['caffeinate', '-i', '-w', str(os.getpid())])
    study = Study(args)
    try:
        study.main()
    except StudyError as e:
        study.log(f'STOPPED: {e}')
        study.log(f'The results so far are in {study.results}. Nothing was copied to the output directory unless stated above.')
        sys.exit(1)
    except KeyboardInterrupt:
        study.log('STOPPED by the user')
        sys.exit(1)
    finally:
        study.stop_stack()


if __name__ == '__main__':
    main()
