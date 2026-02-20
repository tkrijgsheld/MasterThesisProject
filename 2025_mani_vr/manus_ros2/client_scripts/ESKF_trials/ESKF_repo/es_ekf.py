<<<<<<< HEAD:manus_ros2/client_scripts/ESKF_repo/es_ekf.py
=======
# Main code for the Coursera SDC Course 2 final project
#
# Author: Trevor Ablett
# University of Toronto Institute for Aerospace Studies

# Assignments Solution Author: Engin Bozkurt

import pickle
import sys
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import data.student_utils as student_utils

sys.modules['student_utils'] = student_utils

from rotations import Quaternion, skew_symmetric
sys.path.append('./data')

#### 1. Data ###################################################################################

################################################################################################
# This is where you will load the data from the pickle files. For parts 1 and 2, you will use
# p1_data.pkl. For part 3, you will use p3_data.pkl.
################################################################################################
with open('src/manus_ros2/client_scripts/ESKF_repo/data/markers_and_imu_data.pkl', 'rb') as file:
    data = pickle.load(file)

################################################################################################
# Each element of the data dictionary is stored as an item from the data dictionary, which we
# will store in local variables, described by the following:
#   gt: Data object containing ground truth. with the following fields:
#     a: Acceleration of the vehicle, in the inertial frame
#     v: Velocity of the vehicle, in the inertial frame
#     p: Position of the vehicle, in the inertial frame
#     alpha: Rotational acceleration of the vehicle, in the inertial frame
#     w: Rotational velocity of the vehicle, in the inertial frame
#     r: Rotational position of the vehicle, in Euler (XYZ) angles in the inertial frame
#     _t: Timestamp in ms.
#   imu_f: StampedData object with the imu specific force data (given in vehicle frame).
#     data: The actual data
#     t: Timestamps in ms.
#   imu_w: StampedData object with the imu rotational velocity (given in the vehicle frame).
#     data: The actual data
#     t: Timestamps in ms.
#   gnss: StampedData object with the GNSS data.
#     data: The actual data
#     t: Timestamps in ms.
#   lidar: StampedData object with the LIDAR data (positions only).
#     data: The actual data
#     t: Timestamps in ms.
################################################################################################
# gt = data['gt'] # I do not have this
imu_f = data['imu_f']
imu_w = data['imu_w']
# gnss = data['gnss'] # I do not have this
cam_pos = data['cam_pos'] # I will replace this by camera_pose data
cam_ori = data['cam_orien'] # I added this, to make sure I can init an estimation for q_est from this

################################################################################################
# Let's plot the ground truth trajectory to see what it looks like. When you're testing your
# code later, feel free to comment this out.
################################################################################################
# gt_fig = plt.figure()
# ax = gt_fig.add_subplot(111, projection='3d')
# ax.plot(gt.p[:,0], gt.p[:,1], gt.p[:,2])
# ax.set_xlabel('x [m]')
# ax.set_ylabel('y [m]')
# ax.set_zlabel('z [m]')
# ax.set_title('Ground Truth trajectory')
# ax.set_zlim(-1, 5)
# plt.show()

################################################################################################
# Remember that our LIDAR data is actually just a set of positions estimated from a separate
# scan-matching system, so we can just insert it into our solver as another position
# measurement, just as we do for GNSS. However, the LIDAR frame is not the same as the frame
# shared by the IMU and the GNSS. To remedy this, we transform the LIDAR data to the IMU frame
# using our known extrinsic calibration rotation matrix C_li and translation vector t_li_i.
#
# THIS IS THE CODE YOU WILL MODIFY FOR PART 2 OF THE ASSIGNMENT.
################################################################################################
# This is the correct calibration rotation matrix, corresponding to an euler rotation of 0.05, 0.05, .1.


# There is also a slight transform from imu to rgb. to change rgb to imu, use transpose of this
C_li = np.array([[0.9997848272323608, -0.018163636326789856, 0.010019530542194843],
                            [0.018162183463573456, 0.9998350143432617, 0.0002360140351811424],
                            [-0.010022164322435856, -5.398669600253925e-05, 0.9999497532844543]])
t_li_i = np.array([0.005520000122487545 + 0.014699393883347511,
                                -0.005100000184029341 - 0.00026388533296994865,
                                -0.011739999987185001 + 0.00016622449038550258])

# for i in range(len(cam_pos)):
#     cam_pos[i].data = (C_li.T @ cam_pos[i].data.T).T - t_li_i


# Transform from optical camera frame to CARLA's frame
def quaternion_to_rotation_matrix(q):
    """
    Convert a quaternion into a 3x3 rotation matrix.
    
    Parameters:
        q (array-like): Quaternion in the form [w, x, y, z]
    
    Returns:
        np.ndarray: 3x3 rotation matrix
    """
    w, x, y, z = q

    # Normalize quaternion to avoid scaling issues
    norm = np.linalg.norm(q)
    if norm == 0:
        raise ValueError("Zero-norm quaternion is invalid")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm

    return np.array([
        [1 - 2*(y**2 + z**2),   2*(x*y - w*z),       2*(x*z + w*y)],
        [2*(x*y + w*z),         1 - 2*(x**2 + z**2), 2*(y*z - w*x)],
        [2*(x*z - w*y),         2*(y*z + w*x),       1 - 2*(x**2 + y**2)]
    ])

def rotation_matrix_to_quaternion(R):
    """
    Convert a 3x3 rotation matrix into a quaternion [w, x, y, z].
    
    Parameters:
        R (np.ndarray): 3x3 rotation matrix
    
    Returns:
        np.ndarray: Quaternion [w, x, y, z]
    """
    if R.shape != (3, 3):
        raise ValueError("Input must be a 3x3 matrix")

    trace = np.trace(R)

    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    q = np.array([w, x, y, z])
    # Normalize for safety
    return q / np.linalg.norm(q)

def rotate_quat_with_mat(q, R):
    mat_q = quaternion_to_rotation_matrix(q)
    mat_q = R.dot(mat_q)
    return rotation_matrix_to_quaternion(mat_q)

M = np.array([[1,0,0], [0,-1,0], [0,0,1]])
# for i in range(len(imu_f.t)):
#     imu_f.data[i] = M @ imu_f.data[i]
#     imu_w.data[i] = M @ imu_w.data[i]

for i in range(len(cam_pos)):
    for j in range(len(cam_pos[i].data)):
        cam_pos[i].data[j] = M @ cam_pos[i].data[j]
        cam_ori[i].data[j] = rotate_quat_with_mat(cam_ori[i].data[j], M)

#### 2. Constants ##############################################################################

################################################################################################
# Now that our data is set up, we can start getting things ready for our solver. One of the
# most important aspects of a filter is setting the estimated sensor variances correctly.
# We set the values here.
################################################################################################
var_imu_f = 0.01
var_imu_w = 0.01
var_gnss = 0.1
var_lidar = 35
gravity = 9.81

################################################################################################
# We can also set up some constants that won't change for any iteration of our solver.
################################################################################################
g = np.array([0, 0, -gravity])  # gravity
l_jac = np.zeros([9, 6])
l_jac[3:, :] = np.eye(6)  # motion model noise jacobian
h_jac = np.zeros([3, 9])
h_jac[:, :3] = np.eye(3)  # measurement model jacobian

#### 3. Initial Values #########################################################################

################################################################################################
# Let's set up some initial values for our ES-EKF solver.
################################################################################################
p_est = np.zeros([imu_f.data.shape[0], 3])  # position estimates
v_est = np.zeros([imu_f.data.shape[0], 3])  # velocity estimates
q_est = np.zeros([imu_f.data.shape[0], 4])  # orientation estimates as quaternions
p_cov = np.zeros([imu_f.data.shape[0], 9, 9])  # covariance matrices at each timestep

def average_quaternions(Q):
    M = Q.shape[0]
    A = np.zeros((4, 4))
    for i in range(M):
        q = Q[i, :].reshape(4, 1)
        A += np.outer(q, q)
    A /= M
    eigenvalues, eigenvectors = np.linalg.eig(A)
    max_index = np.argmax(eigenvalues)
    avg_q = eigenvectors[:, max_index]
    if avg_q[0] < 0:
        avg_q = -avg_q
    return avg_q

def average_positions(P):
    return np.mean(P, axis=0)

def get_min_start_time(cam_pos):
    min_time = float('inf')
    for i in range(len(cam_pos)):
        if cam_pos[i].t[0] < min_time:
            min_time = cam_pos[i].t[0]
    return min_time


def average_cam_poses(cam_pos, cam_ori):
    starttime = get_min_start_time(cam_pos)
    positions = []
    orientations = []
    for i in range(len(cam_pos)):
        for j in range(len(cam_pos[i].t)):
            if starttime + 2 > cam_pos[i].t[j]:
                positions.append(cam_pos[i].data[j])
                orientations.append(cam_ori[i].data[j])
                break
    avg_position = average_positions(np.array(positions))
    avg_orientation = average_quaternions(np.array(orientations))
    return avg_position, avg_orientation
            

average_initial_position, average_initial_orientation = average_cam_poses(cam_pos, cam_ori)
# Set initial values. These are taken from what the camera sees
p_est[0] = average_initial_position
v_est[0] = np.zeros(3)
q_est[0] = average_initial_orientation
p_cov[0] = np.eye(9)  # covariance of estimate

#### 4. Measurement Update #####################################################################

################################################################################################
# Since we'll need a measurement update for both the GNSS and the LIDAR data, let's make
# a function for it.
################################################################################################
def measurement_update(sensor_var, p_cov_check, y_k, p_check, v_check, q_check):
    # 3.1 Compute Kalman Gain
    R_cov = sensor_var * np.eye(3)
    K = p_cov_check.dot(h_jac.T.dot(np.linalg.inv(h_jac.dot(p_cov_check.dot(h_jac.T)) + R_cov)))

    # 3.2 Compute error state
    delta_x = K.dot(y_k - p_check)

    # 3.3 Correct predicted state
    p_check = p_check + delta_x[:3]
    v_check = v_check + delta_x[3:6]
    q_check = Quaternion(axis_angle = delta_x[6:]).quat_mult(q_check)
    q_check /= np.linalg.norm(q_check)

    # 3.4 Compute corrected covariance
    p_cov_check = (np.eye(9) - K.dot(h_jac)).dot(p_cov_check)

    return p_check, v_check, q_check, p_cov_check


#### 5. Main Filter Loop #######################################################################

################################################################################################
# Now that everything is set up, we can start taking in the sensor data and creating estimates
# for our state in a loop.
################################################################################################
for k in range(1, imu_f.data.shape[0]):  # start at 1 b/c we have initial prediction from gt
    delta_t = imu_f.t[k] - imu_f.t[k - 1]

    # 1. Update nominal state with IMU inputs
    Rotation_Mat = Quaternion(*q_est[k - 1]).to_mat()
    if k<10:
        print("Rotation_Mat")
        print(Rotation_Mat)
        print("imu_f")
        print(imu_f.data[k - 1])
        print("Rotation_Mat.dot(imu_f.data[k - 1])")
        print(Rotation_Mat.dot(imu_f.data[k - 1]))
        print("Rotation_Mat.dot(imu_f.data[k - 1]) + g")
        print(Rotation_Mat.dot(imu_f.data[k - 1]) + g)
    p_est[k] = p_est[k - 1] + delta_t * v_est[k - 1] + 0.5 * (delta_t ** 2) * (Rotation_Mat.dot(imu_f.data[k - 1]) + g)
    v_est[k] = v_est[k - 1] + delta_t * (Rotation_Mat.dot(imu_f.data[k - 1]) + g)
    q_est[k] = Quaternion(axis_angle = delta_t * imu_w.data[k - 1]).quat_mult(q_est[k - 1])
    q_est[k] /= np.linalg.norm(q_est[k])

    # 1.1 Linearize Motion Model and compute Jacobians
    F = np.eye(9)
    imu = imu_f.data[k - 1].reshape((3, 1))
    F[0:3, 3:6] = delta_t * np.eye(3)
    F[3:6, 6:9] = Rotation_Mat.dot(-skew_symmetric(imu)) * delta_t

    # 2. Propagate uncertainty
    Q = np.eye(6)
    Q[0:3, 0:3] = var_imu_f * Q[0:3, 0:3]
    Q[3:6, 3:6] = var_imu_w * Q[3:6, 3:6]
    Q = (delta_t ** 2) * Q #Integration acceleration to obstain Position
    p_cov[k] = F.dot(p_cov[k - 1]).dot(F.T) + l_jac.dot(Q).dot(l_jac.T)

    # 3. Check availability of GNSS and LIDAR measurements
    for j in range(len(cam_pos)):
        for i in range(len(cam_pos[j].t)):
            if abs(cam_pos[j].t[i] - imu_f.t[k]) < 0.01:
                p_est[k], v_est[k], q_est[k], p_cov[k] = measurement_update(var_lidar, p_cov[k],
                                                        cam_pos[j].data[i], p_est[k], v_est[k], q_est[k])


#### 6. Results and Analysis ###################################################################

################################################################################################
# Now that we have state estimates for all of our sensor data, let's plot the results. This plot
# will show the ground truth and the estimated trajectories on the same plot. Notice that the
# estimated trajectory continues past the ground truth. This is because we will be evaluating
# your estimated poses from the part of the trajectory where you don't have ground truth!
################################################################################################
est_traj_fig = plt.figure()
ax = est_traj_fig.add_subplot(111, projection='3d')
ax.plot(p_est[:,0], p_est[:,1], p_est[:,2], label='Estimated')
ax.plot(cam_pos[0].data[:,0], cam_pos[0].data[:,1], cam_pos[0].data[:,2], label='Cam_pos')
ax.set_xlabel('x [m]')
ax.set_ylabel('y [m]')
ax.set_zlabel('z [m]')
ax.set_title('Estimated Trajectory')
ax.legend()
plt.show()

################################################################################################
# We can also plot the error for each of the 6 DOF, with estimates for our uncertainty
# included. The error estimates are in blue, and the uncertainty bounds are red and dashed.
# The uncertainty bounds are +/- 3 standard deviations based on our uncertainty.
################################################################################################
# error_fig, ax = plt.subplots(2, 3)
# error_fig.suptitle('Error plots')
# # num_gt = gt.p.shape[0]
# p_est_euler = []

# # Convert estimated quaternions to euler angles
# for q in q_est:
#     p_est_euler.append(Quaternion(*q).to_euler())
# p_est_euler = np.array(p_est_euler)

# # Get uncertainty estimates from P matrix
# p_cov_diag_std = np.sqrt(np.diagonal(p_cov, axis1=1, axis2=2))

# titles = ['x', 'y', 'z', 'x rot', 'y rot', 'z rot']
# for i in range(3):
#     ax[0, i].plot(range(num_gt), gt.p[:, i] - p_est[:num_gt, i])
#     ax[0, i].plot(range(num_gt), 3 * p_cov_diag_std[:num_gt, i], 'r--')
#     ax[0, i].plot(range(num_gt), -3 * p_cov_diag_std[:num_gt, i], 'r--')
#     ax[0, i].set_title(titles[i])

# for i in range(3):
#     ax[1, i].plot(range(num_gt), gt.r[:, i] - p_est_euler[:num_gt, i])
#     ax[1, i].plot(range(num_gt), 3 * p_cov_diag_std[:num_gt, i+6], 'r--')
#     ax[1, i].plot(range(num_gt), -3 * p_cov_diag_std[:num_gt, i+6], 'r--')
#     ax[1, i].set_title(titles[i+3])
# plt.show()
>>>>>>> 5723963 (Some last eskf trials, but I cannot get it to work, so I am moving away from it):manus_ros2/client_scripts/ESKF_trials/ESKF_repo/es_ekf.py
