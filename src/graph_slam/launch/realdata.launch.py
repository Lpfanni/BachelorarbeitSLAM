import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
	pkg_share = get_package_share_directory('graph_slam')
	real_data_csv_arg = DeclareLaunchArgument(
		'real_data_csv',
		default_value='/workspace/data/rgb_1280/rgb_1280_detections_with_can_gyro.csv',
		description='Raw real-data detection CSV (with merged gyro_rate_z)')
	playback_rate_arg = DeclareLaunchArgument(
		'playback_rate', default_value='30.0', description='Replay rate in Hz')
	# OAK-D RGB camera socket 0, NATIVE intrinsics (calibration.json). Die
	# Detektionen liegen im nativen Massstab eines 1280x720-Center-Crops vor
	# (cx/cy um den Crop-Offset verschoben); bewiesen ueber die Kegelhoehe.
	camera_fx_arg = DeclareLaunchArgument('camera_fx', default_value='757.52')
	camera_fy_arg = DeclareLaunchArgument('camera_fy', default_value='757.26')
	camera_cx_arg = DeclareLaunchArgument('camera_cx', default_value='626.53')
	camera_cy_arg = DeclareLaunchArgument('camera_cy', default_value='359.20')
	min_confidence_arg = DeclareLaunchArgument('real_min_confidence', default_value='0.8')
	max_depth_arg = DeclareLaunchArgument('real_max_depth_m', default_value='30.0')
	wheelbase_arg = DeclareLaunchArgument('real_wheelbase_m', default_value='1.55')
	# Speedometer-Skalenkorrektur (Raddrehzahl-Sensor; Annaeherungstest auf
	# den Detektionen: ~2.2 % zu hoch). 1.0 = aus.
	speed_scale_arg = DeclareLaunchArgument('real_speed_scale', default_value='1.0')
	# steering_deg in der CSV verhaelt sich wie Lenkradgrad (per Kameramessung
	# verifiziert); ratio = steering_wheel_to_road_wheel aus dv_config
	# steering.yaml, Vorzeichenflip laut Motor-Sign-Konvention. Grenzen gelten
	# fuer den Radlenkwinkel.
	steering_ratio_arg = DeclareLaunchArgument('real_steering_to_road_ratio', default_value='-3.5')
	steering_zero_arg = DeclareLaunchArgument('real_steering_zero_deg', default_value='0.0')
	steering_min_arg = DeclareLaunchArgument('real_steering_min_deg', default_value='-31.0')
	steering_max_arg = DeclareLaunchArgument('real_steering_max_deg', default_value='31.0')
	# Kamera-Montage relativ zu base_link (N12-Messung: 0.9 m hoch, 5 deg Pitch).
	cam_offset_x_arg = DeclareLaunchArgument('camera_offset_x', default_value='0.0')
	cam_offset_y_arg = DeclareLaunchArgument('camera_offset_y', default_value='0.0')
	cam_height_arg = DeclareLaunchArgument('camera_height', default_value='0.9')
	cam_yaw_arg = DeclareLaunchArgument('camera_yaw_deg', default_value='0.0')
	cam_pitch_arg = DeclareLaunchArgument('camera_pitch_deg', default_value='5.0')
	cam_roll_arg = DeclareLaunchArgument('camera_roll_deg', default_value='0.0')
	depth_is_range_arg = DeclareLaunchArgument('depth_is_range', default_value='false')
	undistort_arg = DeclareLaunchArgument('camera_undistort', default_value='true')
	loop_arg = DeclareLaunchArgument(
		'loop', default_value='false', description='Loop the replay')
	rviz_arg = DeclareLaunchArgument(
		'rviz', default_value='false', description='Start RViz')

	params_file = os.path.join(pkg_share, 'config', 'params.yaml')
	rviz_config = os.path.join(pkg_share, 'config', 'slam.rviz')

	# Parameter-YAML des graph_slam_node; ueberschreibbar, damit Parameter-
	# Sweeps (tools/sweep/run_sweep.py) eigene YAMLs durchreichen koennen.
	graph_slam_params_arg = DeclareLaunchArgument(
		'graph_slam_params', default_value=params_file,
		description='Parameter-YAML des graph_slam_node')

	replay_node = Node(
		package='graph_slam',
		executable='testdata_replay_node',
		name='realdata_replay',
		output='screen',
		parameters=[{
			'real_data_mode': True,
			'real_data_csv': LaunchConfiguration('real_data_csv'),
			'publish_ground_truth': False,
			'camera_fx': LaunchConfiguration('camera_fx'),
			'camera_fy': LaunchConfiguration('camera_fy'),
			'camera_cx': LaunchConfiguration('camera_cx'),
			'camera_cy': LaunchConfiguration('camera_cy'),
			'real_min_confidence': LaunchConfiguration('real_min_confidence'),
			'real_max_depth_m': LaunchConfiguration('real_max_depth_m'),
			'real_wheelbase_m': LaunchConfiguration('real_wheelbase_m'),
			'real_speed_scale': LaunchConfiguration('real_speed_scale'),
			'real_steering_to_road_ratio': LaunchConfiguration('real_steering_to_road_ratio'),
			'real_steering_zero_deg': LaunchConfiguration('real_steering_zero_deg'),
			'real_steering_min_deg': LaunchConfiguration('real_steering_min_deg'),
			'real_steering_max_deg': LaunchConfiguration('real_steering_max_deg'),
			'camera_offset_x': LaunchConfiguration('camera_offset_x'),
			'camera_offset_y': LaunchConfiguration('camera_offset_y'),
			'camera_height': LaunchConfiguration('camera_height'),
			'camera_yaw_deg': LaunchConfiguration('camera_yaw_deg'),
			'camera_pitch_deg': LaunchConfiguration('camera_pitch_deg'),
			'camera_roll_deg': LaunchConfiguration('camera_roll_deg'),
			'depth_is_range': LaunchConfiguration('depth_is_range'),
			'camera_undistort': LaunchConfiguration('camera_undistort'),
			'playback_rate': LaunchConfiguration('playback_rate'),
			'loop': LaunchConfiguration('loop'),
		}],
	)

	graph_slam_node = Node(
		package='graph_slam',
		executable='graph_slam_node',
		name='graph_slam',
		output='screen',
		# yaw_rate_info=0: Im Realdaten-Replay stammen dtheta_odom und yaw_rate
		# aus derselben Gyro-Quelle; eine Fusion wuerde sie doppelt zaehlen.
		# optimize_every_n=5: haeufigere Optimierung bei realem Rauschen.
		parameters=[LaunchConfiguration('graph_slam_params'),
			{'yaw_rate_info': 0.0, 'optimize_every_n': 5}],
		remappings=[
			('odom', '/odom'),
			('pose', '/slam/pose'),
			('path', '/slam/path'),
			('visualization/markers', '/slam/markers'),
			('visualization/cones', '/slam/cones'),
		],
	)

	rviz_node = Node(
		package='rviz2',
		executable='rviz2',
		name='rviz2',
		arguments=['-d', rviz_config],
		condition=IfCondition(LaunchConfiguration('rviz')),
		output='screen',
	)

	return LaunchDescription([
		real_data_csv_arg, playback_rate_arg,
		camera_fx_arg, camera_fy_arg, camera_cx_arg, camera_cy_arg,
		min_confidence_arg, max_depth_arg, wheelbase_arg, speed_scale_arg,
		steering_ratio_arg,
		steering_zero_arg, steering_min_arg, steering_max_arg,
		cam_offset_x_arg, cam_offset_y_arg, cam_height_arg,
		cam_yaw_arg, cam_pitch_arg, cam_roll_arg,
		depth_is_range_arg, undistort_arg,
		loop_arg, rviz_arg, graph_slam_params_arg,
		replay_node, graph_slam_node, rviz_node,
	])
