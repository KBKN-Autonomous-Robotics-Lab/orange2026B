
import os
import csv
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class PointCloudProfile(Node):
    def __init__(self):
        super().__init__("pointcloud_profile")

        # ==========================================
        # 1. 点群の抽出範囲
        # ==========================================

        # ロボット前方の解析範囲 [m]
        self.X_MIN = 0.6
        self.X_MAX = 3.6

        # 左右車輪の中心位置 [m]
        self.LEFT_WHEEL_Y = 0.175
        self.RIGHT_WHEEL_Y = -0.175

        # 車輪中心から左右10cm（合計20cm）の範囲を抽出
        self.WHEEL_HALF_WIDTH = 0.10

        # ==========================================
        # 2. CSVの保存先
        # ==========================================

        # 解析用フォルダを指定（存在しなければ作成）
        self.output_dir = os.path.expanduser("~/ros2_ws/terrain_analysis")
        os.makedirs(self.output_dir, exist_ok=True)

        # ==========================================
        # 3. QoSの設定
        # ==========================================

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ==========================================
        # 4. 点群トピックの購読
        # ==========================================

        # /pcd_rotationからPointCloud2を受信
        self.sub = self.create_subscription(
            PointCloud2, "/pcd_rotation", self.callback, qos
        )

        # 1フレームを保存したかどうかを管理
        self.saved = False

        self.get_logger().info("Waiting for /pcd_rotation...")

    def callback(self, msg):
        # 保存済みの場合は処理しない
        if self.saved:
            return

        # ==========================================
        # 5. PointCloud2をNumPy配列に変換
        # ==========================================

        # PointCloud2からX, Y, Z座標を取得
        cloud = point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True
        )

        # 構造化配列から通常のN行×3列の配列に変換
        points = np.column_stack((
            cloud["x"], cloud["y"], cloud["z"]
        )).astype(np.float64)

        if len(points) == 0:
            self.get_logger().warn("No points received")
            return

        # X, Y, Z座標をそれぞれ取り出す
        x = points[:, 0]
        y = points[:, 1]

        # ==========================================
        # 6. 車輪走行領域の点群抽出
        # ==========================================

        # 前方0.6～3.6mの点群を抽出
        x_mask = (x >= self.X_MIN) & (x <= self.X_MAX)

        # 左車輪：Y=+0.175mを中心に±0.10m
        left_mask = x_mask & (np.abs(y - self.LEFT_WHEEL_Y) <= self.WHEEL_HALF_WIDTH)

        # 右車輪：Y=-0.175mを中心に±0.10m
        right_mask = x_mask & (np.abs(y - self.RIGHT_WHEEL_Y) <= self.WHEEL_HALF_WIDTH)

        # ==========================================
        # 7. 左右の点群をCSVに保存
        # ==========================================

        point_counts = {}

        for name, mask in [("left", left_mask), ("right", right_mask)]:
            selected = points[mask]
            filename = os.path.join(self.output_dir, f"{name}_profile.csv")

            # CSVにX, Y, Z座標を書き込む
            with open(filename, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["x", "y", "z"])
                writer.writerows(selected)

            point_counts[name] = len(selected)
            self.get_logger().info(f"{name}: {len(selected)} points saved")

        # ==========================================
        # 8. 計測情報をテキストファイルに保存
        # ==========================================

        # PointCloud2に記録されたタイムスタンプ
        stamp = msg.header.stamp
        timestamp = stamp.sec + stamp.nanosec * 1e-9

        info_path = os.path.join(self.output_dir, "profile_info.txt")

        with open(info_path, "w") as f:
            f.write("Topic: /pcd_rotation\n")
            f.write(f"Frame ID: {msg.header.frame_id}\n")
            f.write(f"Timestamp: {timestamp:.9f}\n")
            f.write(f"X range: {self.X_MIN} - {self.X_MAX} m\n")
            f.write(f"Left wheel Y: {self.LEFT_WHEEL_Y} m\n")
            f.write(f"Right wheel Y: {self.RIGHT_WHEEL_Y} m\n")
            f.write(f"Wheel half width: {self.WHEEL_HALF_WIDTH} m\n")
            f.write(f"Total input points: {len(points)}\n")
            f.write(f"Left points: {point_counts['left']}\n")
            f.write(f"Right points: {point_counts['right']}\n")

        # ==========================================
        # 9. 保存完了
        # ==========================================

        # 1フレーム保存したら終了する
        self.saved = True
        self.get_logger().info("CSV and profile information saved successfully")


def main(args=None):
    # ROS 2の初期化
    rclpy.init(args=args)
    node = PointCloudProfile()

    try:
        # 1フレームの保存が完了するまで待機
        while rclpy.ok() and not node.saved:
            rclpy.spin_once(node, timeout_sec=1.0)

    except KeyboardInterrupt:
        pass

    finally:
        # ノードを終了
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

