import copy
import sys
import threading
from pathlib import Path
from scipy.spatial.transform import Rotation as rot
import mink
import mujoco
import mujoco.viewer
import numpy as np
import open3d as o3d
import rclpy
from loop_rate_limiters import RateLimiter
from manus_ros2_msgs.msg import ManusNodeHierarchy, ManusNodePoses 
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import PoseStamped
from collections import deque

from rclpy.node import Node

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("-p", "--Pointcloud", help="Show pointcloud in Mujoco", default=False)
parser.add_argument("-s", "--Skeleton", help="Show skeleton of hands in Open3d window", default=False)
parser.add_argument("-f", "--File", help="Xml file of the scene to load, assuming it is in the mik_repo/examples/shadow_hand folder", default="scene_both_hands")
parser.add_argument("-l", "--Left", help="Add this if the left hand model is not included in file", action='store_false')
parser.add_argument("-r", "--Right", help="Add this if the right hand model is not included in file", action='store_false')
args = parser.parse_args()

SHADOW_HAND_XML = f"{Path(__file__).parent.as_posix()}/mink_repo/examples/shadow_hand/{args.File}.xml"

PALM_ROTATION = 90

def get_transformation_matrix(translation, quaternion):
    rotation = rot.from_quat(quaternion, scalar_first=True)
    R = rotation.as_matrix()
    T = np.eye(4)
    T[:3,:3] = R
    T[:3,3] = translation
    return T

def inv_hom(T):
    R = T[:3,:3]
    t = T[:3,3]
    Tinv = np.eye(4)
    Tinv[:3,:3] = R.T
    Tinv[:3,3]  = -R.T.dot(t)
    return Tinv

class HandControl:
    """Class to run the hand simulation"""

    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(SHADOW_HAND_XML)
        self.configuration = mink.Configuration(self.model)

        self.model = self.configuration.model
        self.data = self.configuration.data

        # launch mujoco viewer
        self.viewer = mujoco.viewer.launch_passive(
            model=self.model,
            data=self.data,
            show_left_ui=False,
            show_right_ui=False,
        )
        mujoco.mjv_defaultFreeCamera(self.model, self.viewer.cam)

        self.viewer.opt.sitegroup[4] = 1
        self.viewer.sync()

        # lock for multi-threading
        self.lock = threading.Lock()
        self.rate = RateLimiter(frequency=100.0, warn=False)

        self.hands = {}

        # set up hands
        if args.Left:
            self.lh = Hand("lh", self)
            self.hands["lh"] = self.lh
        if args.Right:
            self.rh = Hand("rh", self)
            self.hands["rh"] = self.rh

    def step(self, dt):
        for hand in self.hands.values():
            with self.lock:
                if hand.target_updated:
                    hand.set_mocap_bodies_fingers()

                    mujoco.mj_camlight(self.model, self.data)
            
                hand.set_mocap_body_forearm()

                # Visualize point cloud
                for point in hand.point_cloud:
                    if self.viewer.user_scn.ngeom >= self.viewer.user_scn.maxgeom:
                        print("Too many point cloud points to visualize")
                        break
                    mujoco.mjv_initGeom(
                        self.viewer.user_scn.geoms[self.viewer.user_scn.ngeom],
                        type=mujoco.mjtGeom.mjGEOM_SPHERE,
                        size=[0.002, 0, 0],
                        pos=point,
                        mat=np.eye(3).flatten(),
                        rgba=[1, 1, 1, 0.5],
                    )
                    self.viewer.user_scn.ngeom += 1
                
                # Visualize ignored points that are on the other glove in a different color
                for point in hand.point_cloud_other_glove:
                    if self.viewer.user_scn.ngeom >= self.viewer.user_scn.maxgeom:
                        print("Too many point cloud points to visualize")
                        break
                    mujoco.mjv_initGeom(
                        self.viewer.user_scn.geoms[self.viewer.user_scn.ngeom],
                        type=mujoco.mjtGeom.mjGEOM_SPHERE,
                        size=[0.002, 0, 0],
                        pos=point,
                        mat=np.eye(3).flatten(),
                        rgba=[1, 0, 1, 0.5],
                    )
                    self.viewer.user_scn.ngeom += 1
            
        # step environment
        mujoco.mj_step(self.model, self.data)
        self.viewer.sync()

# Class for both left and right hand
class Hand:
    """Class for controlling one hand in mujoco, either left or right"""
    def __init__(self, which_hand: str, hand_control: HandControl):
        self.which_hand = which_hand  # "lh" or "rh"
        if which_hand == "lh":
            self.pos_from_cam = np.zeros(3)
        else:
            self.pos_from_cam = np.array([0.5, 0, 0])
        self.rot_from_cam = np.array([1, 0, 0, 0])
        self.hand_ctl = hand_control
        
        self.fingers = ["thumb", "first", "middle", "ring", "little"]

        # Absolute poses of the fingertips
        self.finger_tips = None
        self.finger_tips_rotations = None

        # Poses of the fingertips relative to the glove
        self.raw_finger_tips = None
        self.raw_finger_tip_rotations = None

        self.target_updated = False

        try:
            self.rotation_offset = copy.deepcopy(self.hand_ctl.data.body(f"{self.which_hand}_forearm").xquat)
        except KeyError:
            print("ERROR: ")
            print(f"    No body named {self.which_hand}_forearm found.")
            print("    Please choose a different scene, or tell me to exclude this hand with the -l or -r flags.")
            sys.exit(1)
        # I take the wrist pos from the left hand for both hands, casue the right hand already has a different offset, which I do not want here
        self.wrist_position_offset = copy.deepcopy(self.hand_ctl.data.site("lh_wrist_site").xpos)

        self.init_cam_pose_received = False

        # First world ArUco marker pose
        self.init_cam_pos = np.zeros(3)
        self.init_cam_rot = np.array([1, 0, 0, 0])

        # Intermediate world ArUco pose
        self.later_marker_scan_pos = np.zeros(3)
        self.later_marker_scan_rot = np.array([1, 0, 0, 0])

        # Data used for hand eye calibration
        self.finger_marker_data = {}

        # Poses of the fingertips at the time the marker data arived
        self.final_raw_finger_tips = {}
        self.final_raw_finger_tip_rotations = {}

        try:
            self.hand_ctl.model.body(f"{self.which_hand}_palm").quat = rot.from_euler('z', PALM_ROTATION, degrees=True).as_quat(scalar_first=True)
        except KeyError:
            print(f"No body named {self.which_hand}_palm found")

        self.root_pos = np.zeros(3)

        # IDs referring to the mocap bodies of the fingers
        self.mocap_bodies_fingers = {}

        for finger in self.fingers:
            weld_id = mujoco.mj_name2id(self.hand_ctl.model, mujoco.mjtObj.mjOBJ_EQUALITY, f"weld_{which_hand}_{finger}")
            self.mocap_bodies_fingers[finger] = weld_id
        self.mocap_body_forearm = mujoco.mj_name2id(self.hand_ctl.model, mujoco.mjtObj.mjOBJ_EQUALITY, f"weld_{which_hand}_forearm")

        self.point_cloud = []
        self.point_cloud_other_glove = []

    def set_relpose(self):
        '''
        Set the pose of the forearm mocap body relative to the camera based on the hand eye calibration results. 
        This is used to visualize the camera pose in mujoco and to get a better estimate of the hand pose by using the camera pose as a prior.
        '''
        with self.hand_ctl.lock:
            if self.target_updated:
                cam_quats = []
                average_pos = np.zeros(3)
                for finger in self.fingers:
                    if finger not in self.finger_marker_data.keys():
                        continue # Only do this for fingers that have finished the calibration

                    finger_marker_pos = self.finger_marker_data[finger]["pos"]
                    finger_marker_quat = self.finger_marker_data[finger]["quat"]
                    finger_manus_pos = self.final_raw_finger_tips[finger]
                    finger_manus_quat = self.final_raw_finger_tip_rotations[finger]

                    T_marker = get_transformation_matrix(finger_marker_pos, finger_marker_quat)
                    T_manus = get_transformation_matrix(finger_manus_pos, finger_manus_quat)
                    T_root_to_cam = inv_hom(T_manus @ T_marker)

                    t_root_to_cam = T_root_to_cam[:3,3]
                    average_pos += t_root_to_cam
                    R_root_to_cam = T_root_to_cam[:3,:3]
                    quat_root_to_cam = rot.from_matrix(R_root_to_cam).as_quat(scalar_first=True)
                    cam_quats.append(quat_root_to_cam)

                cam_rots = rot.from_quat(cam_quats, scalar_first=True)
                average_rot = cam_rots.mean()
                rot_offset = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]]).T
                average_rot = rot.from_matrix(rot_offset) * average_rot # Adjust for different coordinate systems
                average_pos /= len(cam_quats)

                average_pos[2] -= self.wrist_position_offset[0] - 0.03 # Adjust for wrist offset in z direction and a small offset

                average_quat = average_rot.as_quat(scalar_first=True)

                print(f"{self.which_hand} hand rel pose set to pos: {average_pos}, quat: {average_quat}")
                self.hand_ctl.model.eq_data[self.mocap_body_forearm, 3:6] = average_pos
                self.hand_ctl.model.eq_data[self.mocap_body_forearm, 6:10] = average_quat

    def update_target(self, finger_positions, finger_rotations, raw_positions, raw_rotations):
        """update finger tip target positions"""
        with self.hand_ctl.lock:
            self.target_updated = True
            self.finger_tips = copy.deepcopy(finger_positions)
            self.finger_tips_rotations = copy.deepcopy(finger_rotations)
            self.raw_finger_tips = copy.deepcopy(raw_positions)
            self.raw_finger_tip_rotations = copy.deepcopy(raw_rotations)

    def set_mocap_bodies_fingers(self):
        """set mocap bodies according to the dat from the glove"""
        for finger in self.fingers:
            mocap_body_id = self.mocap_bodies_fingers[finger]
            self.hand_ctl.data.mocap_pos[mocap_body_id] = self.finger_tips[finger]
            self.hand_ctl.data.mocap_quat[mocap_body_id] = self.finger_tips_rotations[finger]

    def set_marker_scan_pose(self):
        """
        Set the pose of the axis representing the world ArUco marker frame. This may differ from the origin, 
        and this axis is used to visualize the drift or other errors in the camera pose estimation.
        """
        T_W_C0 = get_transformation_matrix(self.init_cam_pos, self.init_cam_rot) # C0 expressed in world
        T_C0_Ct = get_transformation_matrix(self.pos_from_cam, self.rot_from_cam) # Ct expressed in C0

        x_rotation_offset = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
        T_C0_Ct = x_rotation_offset @ T_C0_Ct

        T_W_Ct = T_W_C0 @ T_C0_Ct # Ct expressed in world

        # Move aruco marker 0 frame to visualize and measure drift
        T_a_to_c = get_transformation_matrix(self.later_marker_scan_pos, self.later_marker_scan_rot)
        T_c_to_a = inv_hom(T_a_to_c)
        T_w_to_a = T_W_Ct @ T_c_to_a

        quat_w = rot.from_matrix(T_w_to_a[:3,:3]).as_quat(scalar_first=True)
        try:
            self.hand_ctl.model.body(f"{self.which_hand}_worldArucoMarkerFrame").pos = T_w_to_a[:3,3]
            self.hand_ctl.model.body(f"{self.which_hand}_worldArucoMarkerFrame").quat = quat_w
            print(f"Set {self.which_hand}_worldArucoMarkerFrame to pos: {T_w_to_a[:3,3]}, quat: {quat_w}")
        except KeyError:
            print("WARNING: ")
            print(f"    No body named {self.which_hand}_worldArucoMarkerFrame found")
            print("    Skipping visualization of aruco marker frame")

        print(f"T_W_Ct:\n{T_W_Ct}")
        print(f"T_m_to_c:\n{T_a_to_c}")
        print(f"T_w_to_m:\n{T_w_to_a}")

    def set_mocap_body_forearm(self):
        """set mocap body for forearm to follow camera pose"""
        T_W_C0 = get_transformation_matrix(self.init_cam_pos, self.init_cam_rot) # C0 expressed in world
        T_C0_Ct = get_transformation_matrix(self.pos_from_cam, self.rot_from_cam) # Ct expressed in C0

        x_rotation_offset = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
        T_C0_Ct = x_rotation_offset @ T_C0_Ct

        T_W_Ct = T_W_C0 @ T_C0_Ct # Ct expressed in world

        new_pos = T_W_Ct[:3, 3]

        new_rot = rot.from_matrix(T_W_Ct[:3, :3]).as_quat(scalar_first=True)

        self.hand_ctl.data.mocap_pos[self.mocap_body_forearm] = new_pos
        self.hand_ctl.data.mocap_quat[self.mocap_body_forearm] = new_rot

        # For vizualization of cam: add offset between cam and imu from realsense topics

        Z_180 = np.array([[ -1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        R_c_in_imu = np.array(
            [[0.9997848272323608,  0.018162183463573456,  -0.010022164322435856],
            [-0.018163636326789856,  0.9998350143432617,  -5.398669600253925e-05], 
            [0.010019530542194843,  0.0002360140351811424,  0.9999497532844543]])
        t_c_in_imu = np.array([0.015350679628014564, -0.0002319999988233595, 0.0005299999978629351])
        T_imu_to_cam = np.eye(4)
        T_imu_to_cam[:3,:3] = R_c_in_imu
        T_imu_to_cam[:3,3] = t_c_in_imu
        T_W_Imu = T_W_Ct @ Z_180 @ inv_hom(T_imu_to_cam)
        new_pos_cam_vis = T_W_Imu[:3, 3]
        new_rot_cam_vis = rot.from_matrix(T_W_Imu[:3, :3]).as_quat(scalar_first=True)
        try:
            self.hand_ctl.model.body(f"{self.which_hand}_cam").pos = new_pos_cam_vis
            self.hand_ctl.model.body(f"{self.which_hand}_cam").quat = new_rot_cam_vis
        except KeyError:
            print(f"No body named {self.which_hand}_cam found")

class GloveViz:
    """open3d visualization for glove data"""

    def __init__(self, glove_id):
        if args.Skeleton:
            self.viz = o3d.visualization.Visualizer()
            self.viz.create_window()

        self.glove_id = glove_id
        self.node_meshes = {}
        self.line_sets = None

        self.frame_mesh_restore_rot_mat = np.eye(3)
        self.frame_mesh = None


class MinimalSubscriber(Node):
    def __init__(self, hand_control: HandControl):
        super().__init__("manus_ros2_client_py")

        self.createSubscriptions()

        if args.Skeleton:
            self.timer = self.create_timer(0.02, self.timer_callback)
        self.glove_viz_map: dict[str, GloveViz] = {}

        self.hand_ctl = hand_control

    def createSubscriptions(self):
        # subscribe to glove data topics
        # /manus_node_poses_X: poses for all nodes on the glove
        # /manus_node_hierarchy_X: hierarchy of nodes on the glove

        # Left is 0, right is 1
        # for the manus glvoes, which ever glove is connected first gets the 0 index
        self.sub_poses_left = self.create_subscription(
            ManusNodePoses,
            "/manus_node_poses_0",
            self.node_callback_left,
            20,
        )
        if (args.Left and args.Right):
            self.sub_poses_right = self.create_subscription(
                ManusNodePoses,
                "/manus_node_poses_1",
                self.node_callback_right,
                20,
            )
        self.sub_hierarchies_left = self.create_subscription(
            ManusNodeHierarchy,
            "/manus_node_hierarchy_0",
            self.hierarchy_callback,
            20,
        )
        self.sub_hierarchies_right = self.create_subscription(
            ManusNodeHierarchy,
            "/manus_node_hierarchy_1",
            self.hierarchy_callback,
            20,
        )
        self.sub_cam_poses_right = self.create_subscription(
            Odometry,
            "/vins_estimator_cam1/camera_pose",
            self.cam_callback_right,
            20,
        )
        self.sub_cam_poses_left = self.create_subscription(
            Odometry,
            "/vins_estimator_cam0/camera_pose",
            self.cam_callback_left,
            20,
        )
        self.init_sub_cam_pose_right = self.create_subscription(
            PoseStamped,
            "/feature_tracker_cam1/initial_pose",
            self.init_cam_pose_callback_right,
            20,
        )
        self.init_sub_cam_pose_left = self.create_subscription(
            PoseStamped,
            "/feature_tracker_cam0/initial_pose",
            self.init_cam_pose_callback_left,
            20,
        )
        self.sub_cam_pose_hand_eye_right = self.create_subscription(
            PoseStamped,
            "/feature_tracker_cam1/hand_eye_pose",
            self.cam_pose_hand_eye_callback_right,
            20,
        )
        self.sub_cam_pose_hand_eye_left = self.create_subscription(
            PoseStamped,
            "/feature_tracker_cam0/hand_eye_pose",
            self.cam_pose_hand_eye_callback_left,
            20,
        )
        # Using history cloud to get it a little less dense. The point_cloud topic creates a lot of lag in mujoco.
        if args.Pointcloud:
            self.sub_pointcloud_left = self.create_subscription(
                PointCloud,
                "/vins_estimator_cam0/history_cloud",
                self.point_cloud_callback_left,
                20,
            )
            self.sub_pointcloud_right = self.create_subscription(
                PointCloud,
                "/vins_estimator_cam1/history_cloud",
                self.point_cloud_callback_right,
                20,
            )
            # Point clouds taht are too close to the other hand
            self.sub_pointcloud_other_glove_left = self.create_subscription(
                PointCloud,
                "/vins_estimator_cam0/point_cloud_other_glove",
                self.point_cloud_other_glove_callback_left,
                20,
            )
            self.sub_pointcloud_other_glove_right = self.create_subscription(
                PointCloud,
                "/vins_estimator_cam1/point_cloud_other_glove",
                self.point_cloud_other_glove_callback_right,
                20,
            )

    def compute_finger_tip_poses(self, which_hand: str, finger: str, pos_factor: float):
        """Computes the poses for the fingertips given by the Manus data publisher."""
        rot_mat_forearm = o3d.geometry.TriangleMesh.get_rotation_matrix_from_quaternion(self.hand_ctl.data.body(f"{which_hand}_forearm").xquat)
        rot_mat_offset = o3d.geometry.TriangleMesh.get_rotation_matrix_from_quaternion(
            self.hand_ctl.hands[which_hand].rotation_offset
        )
        rot_mat_palm = rot.from_euler('z', PALM_ROTATION, degrees=True).as_matrix()

        new_pose = self.root_pose.inverse().multiply(self.tip_pose)
        pos = new_pose.translation()
        pos = np.array([pos[0], -pos[1], -pos[2]])
        pos *= pos_factor
        self.new_raw_positions[finger] = pos
        pos = rot_mat_forearm @ rot_mat_palm @ rot_mat_offset.T @ pos
        pos += self.hand_ctl.data.site(f"{which_hand}_wrist_site").xpos
        self.tip_positions[finger] = pos

        new_rot = new_pose.rotation()
        rot_mat = new_rot.as_matrix()
        x_180 = np.array([[1,0,0],[0,-1,0],[0,0,-1]])
        rot_mat = x_180 @ rot_mat
        self.new_raw_rotations[finger] = rot.from_matrix(rot_mat).as_quat(scalar_first=True)
        rot_mat = rot_mat_forearm @ rot_mat_palm @ rot_mat_offset.T @ rot_mat
        tip_rot = rot.from_matrix(rot_mat).as_quat(scalar_first=True)
        self.tip_rotations[finger] = tip_rot

    def node_callback(self, msg: ManusNodePoses, which_hand: str):
        """callback for glove node poses"""
        if msg.glove_id not in self.glove_viz_map:
            return

        glove_viz = self.glove_viz_map[msg.glove_id]

        points = []
        self.root_pose: mink.SE3 = None

        # update open3d visualization
        for node_id, pose in zip(msg.node_ids, msg.poses):
            if node_id not in glove_viz.node_meshes:
                continue

            if args.Skeleton:
                mesh = glove_viz.node_meshes[node_id]
                mesh.translate([pose.position.x, pose.position.y, pose.position.z], relative=False)
                glove_viz.viz.update_geometry(mesh)

            points.append([pose.position.x, pose.position.y, pose.position.z])

            # draw axis aligned with the hand root node
            if node_id == 0:
                rot_mat = o3d.geometry.TriangleMesh.get_rotation_matrix_from_quaternion(
                    [pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]
                )
                if args.Skeleton:
                    glove_viz.frame_mesh.rotate(glove_viz.frame_mesh_restore_rot_mat)
                    glove_viz.frame_mesh_restore_rot_mat = np.linalg.inv(rot_mat)
                    glove_viz.frame_mesh.rotate(rot_mat)
                    glove_viz.frame_mesh.translate([pose.position.x, pose.position.y, pose.position.z], relative=False)
                    glove_viz.viz.update_geometry(glove_viz.frame_mesh)
                self.root_pose = mink.SE3.from_rotation_and_translation(
                    mink.SO3.from_matrix(rot_mat),
                    np.array([pose.position.x, pose.position.y, pose.position.z]),
                )

        assert self.root_pose is not None
        if args.Skeleton:
            glove_viz.line_sets.points = o3d.utility.Vector3dVector(points)
            glove_viz.viz.update_geometry(glove_viz.line_sets)

        # get finger tip poses
        self.tip_positions = {}
        self.tip_rotations = {}
        self.new_raw_rotations = {}
        self.new_raw_positions = {}

        for node_id, pose in zip(msg.node_ids, msg.poses):
            if node_id not in glove_viz.node_meshes:
                continue

            rot_mat = o3d.geometry.TriangleMesh.get_rotation_matrix_from_quaternion(
                [pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]
            )
            self.tip_pose = mink.SE3.from_rotation_and_translation(
                mink.SO3.from_matrix(rot_mat),
                np.array([pose.position.x, pose.position.y, pose.position.z]),
            )

            # thumb: 24
            if node_id == 24:
                self.compute_finger_tip_poses(which_hand, "thumb", 1.0)
            # first: 5
            elif node_id == 5:
                self.compute_finger_tip_poses(which_hand, "first", 1.0)
            # middle: 10
            elif node_id == 10:
                self.compute_finger_tip_poses(which_hand, "middle", 1.0)
            # ring 20
            elif node_id == 20:
                self.compute_finger_tip_poses(which_hand, "ring", 1.0)
            # little: 15
            elif node_id == 15:
                self.compute_finger_tip_poses(which_hand, "little", 1.1)

        assert len(self.tip_positions) == 5
        self.hand_ctl.hands[which_hand].update_target(self.tip_positions, self.tip_rotations, self.new_raw_positions, self.new_raw_rotations)
        self.hand_ctl.hands[which_hand].root_pos = self.root_pose.translation()
        # print(self.tip_positions)

    def node_callback_left(self, msg: ManusNodePoses):
        """callback for glove node poses - left hand"""
        self.node_callback(msg, "lh")

    def node_callback_right(self, msg: ManusNodePoses):
        """callback for glove node poses - right hand"""
        self.node_callback(msg, "rh")

    def hierarchy_callback(self, msg: ManusNodeHierarchy):
        """callback for glove node hierarchy"""

        # add a new glove visualization
        if msg.glove_id not in self.glove_viz_map:
            glove_viz = GloveViz(msg.glove_id)

            for node_id, pose in zip(msg.node_ids, msg.poses):
                mesh = o3d.geometry.TriangleMesh.create_sphere(radius=0.005)
                mesh.compute_vertex_normals()
                mesh.translate([pose.position.x, pose.position.y, pose.position.z], relative=False)
                glove_viz.node_meshes[node_id] = mesh

                if args.Skeleton:
                    glove_viz.viz.add_geometry(mesh)

                    # draw axis aligned with the hand root node
                    if node_id == 0:
                        frame_mesh = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.1)

                        rot_mat = o3d.geometry.TriangleMesh.get_rotation_matrix_from_quaternion(
                            [pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]
                        )
                        glove_viz.frame_mesh = frame_mesh
                        glove_viz.frame_mesh_restore_rot_mat = np.linalg.inv(rot_mat)

                        frame_mesh.rotate(rot_mat)
                        frame_mesh.translate([pose.position.x, pose.position.y, pose.position.z], relative=False)
                        glove_viz.viz.add_geometry(frame_mesh)

            # draw glove skeletons
            if args.Skeleton:
                points = [[pose.position.x, pose.position.y, pose.position.z] for pose in msg.poses]
                node_id_to_index = {node_id: i for i, node_id in enumerate(msg.node_ids)}
                lines = [
                    [node_id_to_index[node_id], node_id_to_index[parent_node_id]]
                    for node_id, parent_node_id in zip(msg.node_ids, msg.parent_node_ids)
                    if parent_node_id in node_id_to_index
                ]
                line_sets = o3d.geometry.LineSet(
                    points=o3d.utility.Vector3dVector(points),
                    lines=o3d.utility.Vector2iVector(lines),
                )
                glove_viz.viz.add_geometry(line_sets)
                glove_viz.line_sets = line_sets

            self.glove_viz_map[msg.glove_id] = glove_viz

    def cam_callback(self, msg: Odometry, which_hand: str):
        """callback for camera pose"""

        pos = msg.pose.pose.position
        quat = msg.pose.pose.orientation

        # update hand position and orientation based on camera pose
        with self.hand_ctl.lock:
            self.hand_ctl.hands[which_hand].pos_from_cam = [pos.x, pos.y, pos.z]
            self.hand_ctl.hands[which_hand].rot_from_cam = [quat.w, quat.x, quat.y, quat.z]

    def cam_callback_left(self, msg: Odometry):
        """callback for camera pose - left hand"""
        self.cam_callback(msg, "lh")

    def cam_callback_right(self, msg: Odometry):
        """callback for camera pose - right hand"""
        self.cam_callback(msg, "rh")

    def init_cam_pose_callback(self, msg: PoseStamped, which_hand: str):
        """Callback for the initial camera pose, from the ArUco marker data."""
        pos = msg.pose.position
        quat = msg.pose.orientation
        with self.hand_ctl.lock:
            if self.hand_ctl.hands[which_hand].init_cam_pose_received:
                self.hand_ctl.hands[which_hand].later_marker_scan_pos = np.array([pos.x, pos.y, pos.z])
                self.hand_ctl.hands[which_hand].later_marker_scan_rot = np.array([quat.w, quat.x, quat.y, quat.z])
                self.hand_ctl.hands[which_hand].set_marker_scan_pose()
            else:
                self.hand_ctl.hands[which_hand].init_cam_pose_received = True
                self.hand_ctl.hands[which_hand].init_cam_pos = np.array([pos.x, pos.y, pos.z])
                self.hand_ctl.hands[which_hand].init_cam_rot = np.array([quat.w, quat.x, quat.y, quat.z])

    def init_cam_pose_callback_left(self, msg: PoseStamped):
        self.init_cam_pose_callback(msg, "lh")

    def init_cam_pose_callback_right(self, msg: PoseStamped):
        self.init_cam_pose_callback(msg, "rh")

    def cam_pose_hand_eye_callback(self, msg: PoseStamped, which_hand: str):
        """Callback for the hand-eye calibration from the fingertip ArUco markers"""
        hand = self.hand_ctl.hands[which_hand]
        if hand.target_updated == False:
            print("Hand eye calibration not possible, because there is no data from manus")
            return
        pos = msg.pose.position
        quat = msg.pose.orientation
        finger = msg.header.frame_id
        with self.hand_ctl.lock:
            hand.finger_marker_data[finger] = {
                "pos": np.array([pos.x, pos.y, pos.z]),
                "quat": np.array([quat.w, quat.x, quat.y, quat.z]),
            }
            hand.final_raw_finger_tips[finger] = copy.deepcopy(hand.raw_finger_tips[finger])
            hand.final_raw_finger_tip_rotations[finger] = copy.deepcopy(hand.raw_finger_tip_rotations[finger])
        hand.set_relpose()

    def cam_pose_hand_eye_callback_left(self, msg: PoseStamped):
        self.cam_pose_hand_eye_callback(msg, "lh")

    def cam_pose_hand_eye_callback_right(self, msg: PoseStamped):
        self.cam_pose_hand_eye_callback(msg, "rh")

    def point_cloud_callback(self, msg: PointCloud, which_hand: str, other_glove = False):
        """callback for point cloud data. Only used when args.Pointcloud is true"""
        
        point_cloud = []
        mocap_id = self.hand_ctl.hands[which_hand].mocap_body_forearm
        mocap_rot_mat = rot.from_quat(self.hand_ctl.data.mocap_quat[mocap_id], scalar_first=True).as_matrix()
        mocap_pos = self.hand_ctl.data.mocap_pos[mocap_id]

        x_rot_offset_mat = np.array([[1,0,0],[0,0,1],[0,-1,0]]).T

        for point in msg.points:
            p = np.array([point.x, point.y, point.z])
            p = mocap_rot_mat @ x_rot_offset_mat @ p + mocap_pos
            point_cloud.append(p)
        with self.hand_ctl.lock:
            if other_glove:
                self.hand_ctl.hands[which_hand].point_cloud_other_glove = point_cloud
            else:
                self.hand_ctl.hands[which_hand].point_cloud = point_cloud

    def point_cloud_callback_right(self, msg: PointCloud):
        self.point_cloud_callback(msg, "rh")

    def point_cloud_callback_left(self, msg: PointCloud):
        self.point_cloud_callback(msg, "lh")

    def point_cloud_other_glove_callback_right(self, msg: PointCloud):
        self.point_cloud_callback(msg, "rh", other_glove=True)

    def point_cloud_other_glove_callback_left(self, msg: PointCloud):
        self.point_cloud_callback(msg, "lh", other_glove=True)

    def timer_callback(self):
        for glove_viz in self.glove_viz_map.values():
            glove_viz.viz.poll_events()
            glove_viz.viz.update_renderer()


def spin_node(hand_control):
    rclpy.init(args=sys.argv)

    minimal_subscriber = MinimalSubscriber(hand_control)
    rclpy.spin(minimal_subscriber)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()


def main():
    hand_control = HandControl()

    spin_thread = threading.Thread(target=spin_node, daemon=True, args=(hand_control,))
    spin_thread.start()

    rate = RateLimiter(frequency=100.0, warn=False)
    while hand_control.viewer.is_running():
        hand_control.step(rate.dt)
        rate.sleep()


if __name__ == "__main__":
    main()
