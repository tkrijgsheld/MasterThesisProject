import rclpy
from manus_ros2_msgs.msg import ManusNodeHierarchy, ManusNodePoses
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import pickle
import numpy as np
from student_utils import StampedData
import utils


class MinimalSubscriber(Node):
    def __init__(self):
        super().__init__("ESKF_ros2_client")


        self.marker_positions = [StampedData(), StampedData(), StampedData(), StampedData(), StampedData(), StampedData(), StampedData()]
        self.marker_orientations = [StampedData(), StampedData(), StampedData(), StampedData(), StampedData(), StampedData(), StampedData()]
        self.imu_f = StampedData()
        self.imu_w = StampedData()

        self.sub_cam_poses = self.create_subscription(
            PoseStamped,
            "camera_pose",
            self.cam_callback,
            20,
        )
        qos_profile = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_imu = self.create_subscription(
            Imu,
            "/camera/camera/imu",
            self.imu_callback,
            qos_profile,
        )

    def cam_callback(self, msg: PoseStamped):
        M = np.array([[0,0,1], [1,0,0], [0,-1,0]])
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        position = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        orientation = np.array([msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z])

        id = int(msg.header.frame_id)

        print(f"Marker id found: {id}")

        self.marker_positions[id].t.append(timestamp)
        self.marker_positions[id].data.append(position)
        self.marker_orientations[id].t.append(timestamp)
        self.marker_orientations[id].data.append(orientation)

    def imu_callback(self, msg: Imu):
        M = np.array([[0,0,1], [1,0,0], [0,-1,0]])
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        lin_acc = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        ang_vel = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])

        self.imu_f.t.append(timestamp)
        self.imu_f.data.append(lin_acc)
        self.imu_w.t.append(timestamp)
        self.imu_w.data.append(ang_vel)

def main(args = None):
    try:
        rclpy.init(args=args)
        node = MinimalSubscriber()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except:
        for i in range(len(node.marker_positions)):
            node.marker_positions[i].convert_lists_to_numpy()
            node.marker_orientations[i].convert_lists_to_numpy()
        node.imu_f.convert_lists_to_numpy()
        node.imu_w.convert_lists_to_numpy()
        data = {"cam_pos": node.marker_positions, "cam_orien": node.marker_orientations, "imu_f": node.imu_f, "imu_w": node.imu_w}
        with open("src/manus_ros2/client_scripts/ESKF_repo/data/markers_and_imu_data.pkl", "wb") as f:
            print("writing data")
            pickle.dump(data, f)


if __name__ == "__main__":
    main()