"""Publish a synthetic 2 m wall on dedicated test topics. No goals or commands."""
from array import array
from time import monotonic

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


def main():
    rclpy.init()
    node = rclpy.create_node('check_d435_map')
    info_pub = node.create_publisher(CameraInfo, '/d435_test/info', 5)
    depth_pub = node.create_publisher(Image, '/d435_test/depth', 5)
    odom_pub = node.create_publisher(Odometry, '/d435_test/odom', 5)
    info = CameraInfo(width=640, height=480)
    info.header.frame_id = 'camera_depth_optical_frame'
    info.p = [400., 0., 320., 0., 0., 400., 240., 0., 0., 0., 1., 0.]
    image = Image(width=640, height=480, encoding='16UC1', step=1280)
    image.data = array('B', b'\xd0\x07' * (640 * 480))
    odom = Odometry(child_frame_id='base_link')
    odom.header.frame_id = 'world'
    odom.pose.pose.position.z = 1.0
    odom.pose.pose.orientation.w = 1.0

    def publish():
        stamp = node.get_clock().now().to_msg()
        info.header.stamp = stamp
        image.header = info.header
        odom.header.stamp = stamp
        info_pub.publish(info)
        odom_pub.publish(odom)
        depth_pub.publish(image)

    passed = False

    def check(cloud):
        nonlocal passed
        if cloud.header.frame_id != 'world' or not cloud.width:
            return
        for x, y, z in read_points(cloud, field_names=['x', 'y', 'z']):
            if abs(x - 2.0) < 0.11 and abs(y) < 0.2 and abs(z - 1.0) < 0.2:
                passed = True
                break

    node.create_subscription(PointCloud2, '/drone_0_grid/grid_map/occupancy', check, 5)
    node.create_timer(0.05, publish)
    deadline = monotonic() + 20
    try:
        while not passed and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not passed:
        raise SystemExit('FAIL: no occupied voxel near (2, 0, 1) in world within 20 s')
    print('PASS: 2 m wall detected in front of the camera')


if __name__ == '__main__':
    main()
