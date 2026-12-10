
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import csv
import time
from pathlib import Path
from datetime import datetime
from rclpy.qos import QoSProfile


class ToFLoggerNode(Node):

    def __init__(self):
        super().__init__('tof_logger_node')

        # CSV保存先
        self.log_dir = Path.home() / 'ros2_ws' / 'tof_logs'
        self.log_dir.mkdir(parents=True, exist_ok=True)

        # ファイル名に日時を付ける
        filename = datetime.now().strftime(
            'tof_log_12_01.csv'
        )

        self.file_path = self.log_dir / filename

        self.file = open(
            self.file_path,
            'w',
            newline='',
            encoding='utf-8'
        )

        self.writer = csv.writer(self.file)

        # 経過時間計測
        self.start_time = time.monotonic()

        # CSVヘッダー作成
        header = [
            'timestamp',
            'elapsed_time',
            'state',
            'frame',
            'validCount',
            'ratio255',
            'a',
            'b',
            'c',
            'mean_error',
            'SSE_calib',
            'up_obs_count',
            'down_obs_count',
            'cal_error_count',
            'detectCount',
            'stopFlag'
        ]

        # 実測距離64個
        header += [
            f'd_{i}_{j}'
            for i in range(8)
            for j in range(8)
        ]

        # 地面モデルとの残差64個
        header += [
            f'residual_calib_{i}_{j}'
            for i in range(8)
            for j in range(8)
        ]

        # 測距ステータス64個
        header += [
            f'status_{i}_{j}'
            for i in range(8)
            for j in range(8)
        ]

        self.writer.writerow(header)
        self.file.flush()

        # Topic購読
        qos = QoSProfile(depth=100)

        self.subscription = self.create_subscription(
            String,
            'tof_data',
            self.tof_callback,
            qos
        )

        self.get_logger().info(
            f'ToF Logger started: {self.file_path}'
        )

    def tof_callback(self, msg):

        # カンマで分割
        data = msg.data.split(',')

        # データ数の確認
        # state 1 + その他205 = 206
        if len(data) != 206:
            self.get_logger().warning(
                f'Invalid data length: {len(data)} (expected 206)'
            )
            return

        # STOP / GOの確認
        state = data[0]

        if state not in ['STOP', 'GO']:
            return

        # 時刻情報
        timestamp = datetime.now().astimezone().isoformat(
            timespec='milliseconds'
        )

        elapsed_time = time.monotonic() - self.start_time

        # CSVに保存するデータ
        row = [
            timestamp,
            round(elapsed_time, 3)
        ]

        # XIAOから受信した全データ
        row.extend(data)

        # CSVに1行追加
        self.writer.writerow(row)

        # データ消失を抑えるため書き込みを確定
        self.file.flush()

    def destroy_node(self):

        if hasattr(self, 'file') and not self.file.closed:
            self.file.close()
            self.get_logger().info(
                f'CSV saved: {self.file_path}'
            )

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = ToFLoggerNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

