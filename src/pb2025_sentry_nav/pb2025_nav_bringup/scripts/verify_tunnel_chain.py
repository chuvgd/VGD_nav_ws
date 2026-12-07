import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', default='/tmp/vgd_tunnel_validation')
    arguments = parser.parse_args()
    output = Path(arguments.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    bringup_path = Path(get_package_share_directory('pb2025_nav_bringup'))
    config = yaml.safe_load((bringup_path / 'config/simulation/nav2_params.yaml').read_text())
    results = {}
    processes = []
    logs = []
    costmap_active = False
    rclpy.init()
    node = rclpy.create_node('tunnel_validation')
    received = {}
    counts = {}
    subscriptions = []

    def receive(kind, message):
        counts[kind] = counts.get(kind, 0) + 1
        received[kind] = message

    for kind, topic, message_type in [
        ('scan', 'scan', LaserScan), ('map', 'map', OccupancyGrid),
        ('costmap', 'costmap/costmap', OccupancyGrid),
        ('ground', 'ground_segmentation/ground_points', PointCloud2),
        ('obstacle', 'ground_segmentation/obstacle_points', PointCloud2),
    ]:
        qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
               if message_type == OccupancyGrid else qos_profile_sensor_data)
        subscriptions.append(node.create_subscription(
            message_type, topic, lambda message, kind=kind: receive(kind, message), qos))
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child, z_pos, yaw in [
        ('odom', 'base_footprint', 0., 0.), ('base_footprint', 'front_mid360', .21338, 0.),
        ('base_footprint', 'gimbal_yaw_fake', .06, 0.),
    ]:
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.z = z_pos
        transform.transform.rotation.z = math.sin(yaw / 2)
        transform.transform.rotation.w = math.cos(yaw / 2)
        if child == 'front_mid360':
            transform.transform.translation.x = .35
            transform.transform.translation.y = -.04335
            transform.transform.rotation.x = math.sin(math.pi / 12)
            transform.transform.rotation.w = math.cos(math.pi / 12)
        transforms.append(transform)
    broadcaster.sendTransform(transforms)
    cloud_publisher = node.create_publisher(PointCloud2, 'input_cloud', 10)
    obstacle_publisher = node.create_publisher(PointCloud2, 'ground_segmentation/obstacle_points', 10)

    def start(package, executable, parameters, remappings=()):
        parameter_path = output / (executable + '.yaml')
        parameter_path.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        command = [str(Path(get_package_prefix(package)) / 'lib' / package / executable),
                   '--ros-args', '--params-file', str(parameter_path)]
        for source, target in remappings:
            command += ['-r', source + ':=' + target]
        logfile = (output / (executable + '.log')).open('w')
        logs.append(logfile)
        processes.append(subprocess.Popen(command, stdout=logfile, stderr=logfile))

    def spin(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            failed = [process.returncode for process in processes if process.poll() is not None]
            assert not failed, 'Node exited: ' + str(failed)

    def publish(points, publisher, frame='base_footprint', duration=2.):
        if frame == 'front_mid360':
            coordinates = np.asarray(points, dtype=float) - [.35, -.04335, .21338]
            cosine_roll, sine_roll = math.cos(math.pi / 6), math.sin(math.pi / 6)
            points = coordinates @ np.array([
                [1., 0., 0.], [0., cosine_roll, -sine_roll],
                [0., sine_roll, cosine_roll]])
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            header = Header(frame_id=frame, stamp=node.get_clock().now().to_msg())
            publisher.publish(point_cloud2.create_cloud_xyz32(header, points))
            spin(.1)

    def transition(transition_id):
        client = node.create_client(ChangeState, '/costmap/costmap/change_state')
        assert client.wait_for_service(timeout_sec=8), 'Costmap lifecycle service missing'
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = client.call_async(request)
        deadline = time.monotonic() + 10
        while not future.done() and time.monotonic() < deadline:
            spin(.05)
        assert future.done() and future.result().success, 'Costmap transition failed'
        node.destroy_client(client)

    try:
        converter = dict(config['pointcloud_to_laserscan']['ros__parameters'])
        converter['use_sim_time'] = False
        start('pointcloud_to_laserscan', 'pointcloud_to_laserscan_node', converter,
              [('cloud_in', 'ground_segmentation/obstacle_points')])
        slam = dict(config['slam_toolbox']['ros__parameters'])
        slam.update(use_sim_time=False, scan_topic='/scan', minimum_time_interval=0.,
                    minimum_travel_distance=0., minimum_travel_heading=0.)
        start('slam_toolbox', 'sync_slam_toolbox_node', slam)
        spin(2.)
        publish([(1., 0., .25), (1., .1, .26), (float('nan'), 0., .1)], obstacle_publisher)
        assert counts.get('scan', 0) == 0, 'Empty scan reached SLAM'
        assert counts.get('map', 0) == 0, 'Empty map was published'
        results['empty_input'] = 'PASS: no scan or zero-sized map'
        print(results['empty_input'], flush=True)
        segmentation = dict(config['ground_segmentation']['ros__parameters'])
        segmentation['use_sim_time'] = False
        start('ground_segmentation_ros2', 'ground_segmentation_ros2_node', segmentation,
              [('/ground_segmentation/input_pointcloud', '/input_cloud')])
        spin(1.)
        ground_z = .21338 + config['ground_segmentation']['ros__parameters']['lidar_to_ground']
        results['ground_seed_z'] = ground_z
        ground = [(float(x_pos), float(y_pos), ground_z)
                  for x_pos in np.arange(.4, 3.1, .04)
                  for y_pos in np.arange(-.32, .33, .04)]
        walls = [(float(x_pos), y_pos, float(z_pos) + ground_z)
                 for x_pos in np.arange(.4, 3.1, .04)
                 for y_pos in [-.35, .35]
                 for z_pos in np.arange(.04, .61, .03)]
        beam = [(float(x_pos), float(y_pos), z_pos + ground_z)
                for x_pos in np.arange(1.5, 1.66, .025)
                for y_pos in np.arange(-.34, .35, .025) for z_pos in [.25, .26]]
        points = ground + walls + beam
        publish(points, cloud_publisher, frame='front_mid360', duration=4.)
        assert received.get('ground') is not None, 'Ground segmentation produced no output'
        assert received.get('map') is not None, 'SLAM produced no map'
        grid = received['map']
        assert grid.info.width > 0 and grid.info.height > 0
        assert len(grid.data) == grid.info.width * grid.info.height
        orientation = grid.info.origin.orientation
        assert abs(sum(value * value for value in [orientation.x, orientation.y,
                                                   orientation.z, orientation.w]) - 1.) < 1e-4
        results['map'] = dict(width=grid.info.width, height=grid.info.height,
                              size=len(grid.data), valid=True)
        scan_count = counts['scan']
        publish([(1., 0., .25 + ground_z)], obstacle_publisher)
        assert counts['scan'] == scan_count, 'An empty scan reached initialized SLAM'
        assert received['map'].info.width > 0 and received['map'].info.height > 0
        results['empty_after_mapping'] = 'PASS: last valid map retained'
        print('Valid SLAM map: ' + str(results['map']), flush=True)
        costmap = dict(config['local_costmap']['local_costmap']['ros__parameters'])
        costmap.update(use_sim_time=False, rolling_window=False, width=6, height=4,
                       origin_x=-1., origin_y=-2., publish_frequency=10.,
                       always_send_full_costmap=True,
                       plugins=['ground_consistency_layer', 'inflation_layer'])
        layer = dict(costmap['ground_consistency_layer'])
        layer.update(ground_points_topic='/ground_segmentation/ground_points',
                     nonground_points_topic='/ground_segmentation/obstacle_points')
        costmap['ground_consistency_layer'] = layer
        start('nav2_costmap_2d', 'nav2_costmap_2d', costmap)
        transition(1)
        transition(3)
        costmap_active = True
        publish(points, cloud_publisher, frame='front_mid360', duration=3.)
        assert 'costmap' in received, 'Costmap did not publish'

        def cell(x_pos, y_pos):
            grid = received['costmap']
            column = int((x_pos - grid.info.origin.position.x) / grid.info.resolution)
            row = int((y_pos - grid.info.origin.position.y) / grid.info.resolution)
            return int(grid.data[row * grid.info.width + column])

        corridor_cost = cell(1.575, .025)
        wall_cost = max(cell(1.575, .325), cell(1.575, .375))
        assert 0 <= corridor_cost < 99, ('Inflation blocked passage', corridor_cost)
        assert wall_cost == 100, ('Wall was not lethal', wall_cost)
        results['costmap'] = dict(inflated_beam_center=corridor_cost, wall=wall_cost)
        client = node.create_client(SetParameters, '/costmap/costmap/set_parameters')
        assert client.wait_for_service(timeout_sec=5)
        request = SetParameters.Request(parameters=[Parameter(
            name='inflation_layer.enabled', value=ParameterValue(
                type=ParameterType.PARAMETER_BOOL, bool_value=False))])
        future = client.call_async(request)
        deadline = time.monotonic() + 5
        while not future.done() and time.monotonic() < deadline:
            spin(.05)
        assert future.done() and all(result.successful for result in future.result().results)
        node.destroy_client(client)
        publish(points, cloud_publisher, frame='front_mid360', duration=2.)
        raw_corridor_cost = cell(1.575, .025)
        assert raw_corridor_cost == 0, ('Beam was not FREE_SPACE', raw_corridor_cost)
        results['costmap']['beam_center_without_inflation'] = raw_corridor_cost
        block = [(float(x_pos), float(y_pos), float(z_pos) + ground_z)
                 for x_pos in np.arange(1.50, 1.66, .025)
                 for y_pos in np.arange(-.06, .09, .025)
                 for z_pos in np.arange(.06, .23, .025)]
        publish(points + block, cloud_publisher, frame='front_mid360', duration=3.)
        block_cost = cell(1.575, .025)
        assert block_cost == 100, ('Low obstacle was not lethal', block_cost)
        results['costmap']['low_obstacle'] = block_cost
        print('Costmap checks: ' + str(results['costmap']), flush=True)
        results['status'] = 'PASS'
    finally:
        if costmap_active:
            transition(4)
            transition(2)
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for logfile in logs:
            logfile.close()
        (output / 'results.json').write_text(json.dumps(results, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
