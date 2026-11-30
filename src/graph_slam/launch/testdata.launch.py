import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
	pkg_share = get_package_share_directory('graph_slam')

	# Workspace-relative default paths to the generated CSVs. The workspace
	# root is mounted at /workspace inside the Docker container.
	default_data_dir = '/workspace/data/testdata/generated'

	# Launch arguments
	data_dir_arg = DeclareLaunchArgument(
		'data_dir',
		default_value=default_data_dir,
		description='Directory with generated test data CSVs'
	)

	playback_rate_arg = DeclareLaunchArgument(
		'playback_rate',
		default_value='30.0',
		description='Replay rate in Hz'
	)

	loop_arg = DeclareLaunchArgument(
		'loop',
		default_value='false',
		description='Loop the test data when finished'
	)

	rviz_arg = DeclareLaunchArgument(
		'rviz',
		default_value='false',
		description='Start RViz with the SLAM comparison config'
	)

	rviz_config = os.path.join(pkg_share, 'config', 'slam_compare.rviz')
	params_file = os.path.join(pkg_share, 'config', 'params.yaml')

	# Parameter-YAML des graph_slam_node; ueberschreibbar, damit Sweeps
	# (tools/sweep/run_sim_sweep.py) eigene YAMLs durchreichen koennen.
	graph_slam_params_arg = DeclareLaunchArgument(
		'graph_slam_params', default_value=params_file,
		description='Parameter-YAML des graph_slam_node')

	data_dir = LaunchConfiguration('data_dir')

	# Test data replay node: publishes /odom (noisy), /gt/* and
	# /slam/input/cones
	testdata_replay_node = Node(
		package='graph_slam',
		executable='testdata_replay_node',
		name='testdata_replay',
		output='screen',
		parameters=[{
			'odom_csv': [data_dir, '/odometry_noisy.csv'],
			'odom_gt_csv': [data_dir, '/odometry_gt.csv'],
			'observations_csv': [data_dir, '/cone_observations_noisy.csv'],
			'cones_gt_csv': [data_dir, '/cones_gt.csv'],
			'playback_rate': LaunchConfiguration('playback_rate'),
			'loop': LaunchConfiguration('loop'),
		}],
	)

	# Graph SLAM node
	graph_slam_node = Node(
		package='graph_slam',
		executable='graph_slam_node',
		name='graph_slam',
		output='screen',
		parameters=[LaunchConfiguration('graph_slam_params')],
		remappings=[
			('odom', '/odom'),
			('pose', '/slam/pose'),
			('path', '/slam/path'),
			('visualization/markers', '/slam/markers'),
			('visualization/cones', '/slam/cones'),
		]
	)

	# RViz with comparison config (optional)
	rviz_node = Node(
		package='rviz2',
		executable='rviz2',
		name='rviz2',
		arguments=['-d', rviz_config],
		condition=IfCondition(LaunchConfiguration('rviz')),
		output='screen',
	)

	return LaunchDescription([
		data_dir_arg,
		playback_rate_arg,
		loop_arg,
		rviz_arg,
		graph_slam_params_arg,
		testdata_replay_node,
		graph_slam_node,
		rviz_node,
	])
