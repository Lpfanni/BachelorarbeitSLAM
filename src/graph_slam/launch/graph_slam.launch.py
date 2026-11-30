from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
	# Declare arguments
	base_frame_arg = DeclareLaunchArgument(
		'base_frame',
		default_value='base_link',
		description='Base frame for the robot'
	)

	map_frame_arg = DeclareLaunchArgument(
		'map_frame',
		default_value='map',
		description='Map frame for the SLAM system'
	)

	odom_frame_arg = DeclareLaunchArgument(
		'odom_frame',
		default_value='odom',
		description='Odometry frame'
	)

	publish_rate_arg = DeclareLaunchArgument(
		'publish_rate',
		default_value='10',
		description='Publish rate in Hz'
	)

	# Create nodes
	graph_slam_node = Node(
		package='graph_slam',
		executable='graph_slam_node',
		name='graph_slam',
		output='screen',
		parameters=[{
			'base_frame': LaunchConfiguration('base_frame'),
			'map_frame': LaunchConfiguration('map_frame'),
			'odom_frame': LaunchConfiguration('odom_frame'),
			'publish_rate': LaunchConfiguration('publish_rate'),
		}],
		remappings=[
			('odom', '/odom'),
			('pose', '/slam/pose'),
			('path', '/slam/path'),
			('visualization/markers', '/slam/markers'),
		]
	)

	return LaunchDescription([
		base_frame_arg,
		map_frame_arg,
		odom_frame_arg,
		publish_rate_arg,
		graph_slam_node,
	])
