from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def default_config(package: str, filename: str) -> str:
  return os.path.join(get_package_share_directory(package), "config", filename)


def generate_launch_description():
  default_lidar_config = default_config("workload_lidar3d", "lidar3d.yaml")
  default_rgbd_config = default_config("workload_rgbd_cam", "rgbd_cam.yaml")
  default_imu_config = default_config("workload_imu", "imu.yaml")
  default_odom_config = default_config("workload_odom", "odom.yaml")

  lidar_config = LaunchConfiguration("lidar_config")
  rgbd_config = LaunchConfiguration("rgbd_config")
  imu_config = LaunchConfiguration("imu_config")
  odom_config = LaunchConfiguration("odom_config")

  return LaunchDescription(
      [
          DeclareLaunchArgument(
              "lidar_config",
              default_value=default_lidar_config,
              description="YAML config for workload_lidar3d",
          ),
          DeclareLaunchArgument(
              "rgbd_config",
              default_value=default_rgbd_config,
              description="YAML config for workload_rgbd_cam",
          ),
          DeclareLaunchArgument(
              "imu_config",
              default_value=default_imu_config,
              description="YAML config for workload_imu",
          ),
          DeclareLaunchArgument(
              "odom_config",
              default_value=default_odom_config,
              description="YAML config for workload_odom",
          ),
          Node(
              package="workload_lidar3d",
              executable="lidar3d_node",
              name="workload_lidar3d",
              output="screen",
              parameters=[lidar_config],
          ),
          Node(
              package="workload_rgbd_cam",
              executable="rgbd_cam_node",
              name="workload_rgbd_cam",
              output="screen",
              parameters=[rgbd_config],
          ),
          Node(
              package="workload_imu",
              executable="imu_node",
              name="workload_imu",
              output="screen",
              parameters=[imu_config],
          ),
          Node(
              package="workload_odom",
              executable="odom_node",
              name="workload_odom",
              output="screen",
              parameters=[odom_config],
          ),
      ]
  )
