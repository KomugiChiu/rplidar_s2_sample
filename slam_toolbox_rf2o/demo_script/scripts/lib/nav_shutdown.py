"""Request managed shutdown while TF, map and sensor publishers are still alive."""
from pathlib import Path
import os
import sys
import time

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes


def managed(path):
    launches = {'nav2': 'bringup_bond_launch.py', 'keepout': 'keepout_filter_launch.py'}
    for line in path.read_text().splitlines():
        fields = line.split()
        if len(fields) != 2 or fields[1] not in launches or not fields[0].isdigit():
            continue
        pid, name = int(fields[0]), fields[1]
        proc = Path('/proc') / str(pid)
        try:
            args = (proc / 'cmdline').read_bytes().decode().split('\0')
            if os.getsid(pid) != pid or not any(Path(a).name == launches[name] for a in args):
                continue
            env = dict(item.split('=', 1) for item in
                       (proc / 'environ').read_bytes().decode(errors='replace').split('\0') if '=' in item)
        except (FileNotFoundError, ProcessLookupError):
            continue
        if env.get('ROS_DOMAIN_ID') != os.environ['ROS_DOMAIN_ID']:
            print(f'Skipping lifecycle call for {name}: different domain', flush=True)
            continue
        yield name


def main(path):
    names = set(managed(path))
    if not names:
        return
    services = ['navigation', 'localization'] if 'nav2' in names else []
    if 'keepout' in names:
        services.append('keepout')
    rclpy.init()
    node = rclpy.create_node('demo_nav_shutdown')
    try:
        # Discover all managers together. Keep shutdown ordered and reserve
        # time for the two smaller managers inside stop.sh's 26 s timeout.
        clients = {}
        for suffix in services:
            service = f'/lifecycle_manager_{suffix}/manage_nodes'
            clients[service] = node.create_client(ManageLifecycleNodes, service)
        start = time.monotonic()
        deadline = start + 6.0
        failed = False
        for index, (service, client) in enumerate(clients.items()):
            if not client.service_is_ready() and not client.wait_for_service(
                    timeout_sec=max(0.0, deadline - time.monotonic())):
                print(f'{service} unavailable', flush=True)
                failed = True
                continue
            future = client.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN))
            # Navigation cleans up many nodes serially on the board.
            remaining = len(clients) - index - 1
            budget = start + 24.0 - time.monotonic() - 4.0 * remaining
            limit = 12.0 if service == '/lifecycle_manager_navigation/manage_nodes' else 6.0
            rclpy.spin_until_future_complete(node, future, timeout_sec=max(0.0, min(limit, budget)))
            ok = future.done() and not future.exception() and future.result().success
            print(f'{service} shutdown={ok}', flush=True)
            failed |= not ok
        if failed:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
