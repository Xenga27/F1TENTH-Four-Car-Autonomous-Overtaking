import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RaceMonitor(Node):
    def __init__(self):
        super().__init__('race_monitor')

        self.robots = {
            'EGO': '/ego_lap_info',
            'OPP': '/opp_lap_info',
            'OPP2': '/opp2_lap_info',
            'OPP3': '/opp3_lap_info',
        }

        self.data = {
            name: {
                'lap_times': [],
                'total_time': 0.0,
                'finished': False,
            }
            for name in self.robots
        }

        for name, topic in self.robots.items():
            self.create_subscription(
                String,
                topic,
                lambda msg, robot=name: self.lap_callback(msg, robot),
                10
            )

        self.create_timer(0.5, self.display)

    def lap_callback(self, msg, robot):
        try:
            data = json.loads(msg.data)
            self.data[robot] = {
                'lap_times': data['lap_times'],
                'total_time': data['total_time'],
                'finished': data['finished'],
            }
        except (KeyError, ValueError, TypeError) as error:
            self.get_logger().error(f'{robot}: Invalid lap data: {error}')

    def display(self):
        print('\033[2J\033[H', end='')
        print('=' * 112)
        print('                         F1TENTH - 4 ROBOT RACE MONITOR')
        print('=' * 112)

        header = (
            f"{'ROBOT':<7}"
            + ''.join(f'{("L" + str(i)):<8}' for i in range(1, 11))
            + f"{'TOTAL':<11}{'BEST':<9}{'STATUS':<12}"
        )
        print(header)
        print('-' * 112)

        for robot, info in self.data.items():
            times = info['lap_times']
            row = f'{robot:<7}'

            for i in range(10):
                value = f'{times[i]:.2f}' if i < len(times) else '-'
                row += f'{value:<8}'

            best = f'{min(times):.2f}' if times else '-'
            status = 'FINISHED' if info['finished'] else 'RUNNING'
            row += f"{info['total_time']:<11.2f}{best:<9}{status:<12}"

            print(row)

        print('-' * 112)
        for robot, info in self.data.items():
            print(f"{robot}: {len(info['lap_times'])}/10 laps completed")

        print('=' * 112, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = RaceMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
