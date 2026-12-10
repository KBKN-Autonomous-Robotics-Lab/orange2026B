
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

        # ログ記録状態
        self.logging_enabled = False

        # CSV関連
        self.file = None
        self.writer = None
        self.file_path = None

        # 経過時間計測
        self.start_time = None

        qos = QoSProfile(depth=100)

        # ToFデータ購読
        self.tof_subscription = self.create_subscription(
            String,
            'tof_data',
            self.tof_callback,
            qos
        )

        # ログ開始指令購読
        self.flag_subscription = self.create_subscription(
            String,
            'get_logs_flag',
            self.flag_callback,
            qos
        )

        self.get_logger().info(
            'ToF Logger started. Waiting for Start command.'
        )

    def create_csv(self):

        # ファイル名に日時を付ける
        filename = datetime.now().strftime(
            'tof_log_%Y%m%d_%H%M%S.csv'
        )

        self.file_path = self.log_dir / filename

        self.file = open(
            self.file_path,
            'w',
            newline='',
            encoding='utf-8'
        )

        self.writer = csv.writer(self.file)

        # CSVヘッダー
        header = [
            'state',
            'ratio255',
            'SSE_calib',
            'up_obs_count',
            'down_obs_count',
        ]

        # 測距ステータス64個
        header += [
            f'error_{i}_{j}'
            for i in range(8)
            for j in range(8)
        ]

        self.writer.writerow(header)
        self.file.flush()

        self.start_time = time.monotonic()

        self.get_logger().info(
            f'CSV logging started: {self.file_path}'
        )

    def flag_callback(self, msg):

        # Startを受信したらログ記録開始
        if msg.data == 'Start':

            # すでに記録中なら何もしない
            if self.logging_enabled:
                return

            self.create_csv()
            self.logging_enabled = True

            self.get_logger().info('Received Start command.')

    def tof_callback(self, msg):

        # Startを受信するまでは記録しない
        if not self.logging_enabled:
            return

        # カンマで分割
        data = msg.data.strip().split(',')

        # 最後のカンマによる空要素を削除
        if data and data[-1] == '':
            data.pop()

        # STOP / GOの確認
        state = data[0].strip() if data else ''

        if state not in ['STOP', 'GO']:
            return

        # データ数の確認
        if len(data) != 69:
            self.get_logger().warning(
                f'Invalid data length: {len(data)} (expected 69)'
            )
            return

        # CSVに保存するデータ
        row = data

        # CSVに1行追加
        self.writer.writerow(row)
        self.file.flush()
        
    """
    def create_csv(self):

        filename = datetime.now().strftime(
            'tof_log_%Y%m%d_%H%M%S.csv'
        )

        self.file_path = self.log_dir / filename

        self.file = open(
            self.file_path,
            'w',
            newline='',
            encoding='utf-8'
        )

        self.writer = csv.writer(self.file)

        # CSVヘッダー
        self.writer.writerow([
            'timestamp',
            'state'
        ])

        self.file.flush()

        self.get_logger().info(
            f'CSV logging started: {self.file_path}'
        )

    def flag_callback(self, msg):

        if msg.data == 'Start':

            if self.logging_enabled:
                return

            self.create_csv()
            self.logging_enabled = True

            self.get_logger().info(
                'Received Start command.'
            )

    def tof_callback(self, msg):

        # Startを受信するまでは記録しない
        if not self.logging_enabled:
            return

        state = msg.data.strip()

        # STOP / GO以外は記録しない
        if state not in ['STOP', 'GO']:
            return

        # 時刻情報
        timestamp = datetime.now().astimezone().isoformat(
            timespec='milliseconds'
        )

        # CSVに保存
        self.writer.writerow([
            timestamp,
            state
        ])

        self.file.flush()
        
    def destroy_node(self):

        if self.file is not None and not self.file.closed:
            self.file.close()

            self.get_logger().info(
                f'CSV saved: {self.file_path}'
            )

        super().destroy_node()
    """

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
