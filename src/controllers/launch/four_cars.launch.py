from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cars = [
        {
            'name': 'ego_follow_gap_controller',
            'executable': 'ego_overtake_node',
            'scan': '/scan',
            'odom': '/ego_racecar/odom',
            'drive': '/drive',
            'lap': '/ego_lap_info',
            'ego': True,
        },
        {
            'name': 'opp_follow_gap_controller',
            'executable': 'opponent_node',
            'scan': '/opp_scan',
            'odom': '/opp_racecar/odom',
            'drive': '/opp_drive',
            'lap': '/opp_lap_info',
        },
        {
            'name': 'opp2_follow_gap_controller',
            'executable': 'opponent_node',
            'scan': '/opp2_scan',
            'odom': '/opp2_racecar/odom',
            'drive': '/opp2_drive',
            'lap': '/opp2_lap_info',
        },
        {
            'name': 'opp3_follow_gap_controller',
            'executable': 'opponent_node',
            'scan': '/opp3_scan',
            'odom': '/opp3_racecar/odom',
            'drive': '/opp3_drive',
            'lap': '/opp3_lap_info',
        },
    ]

    nodes = []
    for car in cars:
        nodes.append(Node(
            package='controllers',
            executable=car['executable'],
            name=car['name'],
            output='screen',
            remappings=[
                ('/scan', car['scan']),
                ('/car_odom', car['odom']),
                ('/drive', car['drive']),
                ('/lap_info', car['lap']),
            ],
        ))

    return LaunchDescription(nodes)
