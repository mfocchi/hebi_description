# -*- coding: utf-8 -*-
"""
Created on Fri Nov  2 16:52:08 2018

@author: mfocchi, AlexBarbi, Moska002, Adasm02
"""

from __future__ import print_function
import sys
import rospy as ros
from base_controllers.utils.math_tools import *
np.set_printoptions(threshold=np.inf, precision = 5, linewidth = 1000, suppress = True)
from base_controllers.base_controller import BaseController
from base_controllers.utils.common_functions import plotFrameLinear, plotFrame,  plotJoint, sendStaticTransform, launchFileGeneric
import params as conf
from gazebo_msgs.srv import SetModelConfigurationRequest
from matplotlib import pyplot as plt
from  base_controllers.tracked_robot.environment.trajectory import Trajectory, ModelsList
from termcolor import colored
import numpy as np
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelStateRequest

import time
import math

from pygame_controls import MovementController

import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

robotName = "hebi" # needs to inherit BaseController

def plane_from_three_points(P1, P2, P3):
    """
    Ritorna l'unit‑normal n e lo scalare d del piano che passa per
    i tre punti P1, P2, P3 in forma   n·x + d = 0
    """
    import numpy as np
    v1 = P2 - P1
    v2 = P3 - P1
    n  = np.cross(v1, v2)
    n  = n / np.linalg.norm(n)
    d  = -np.dot(n, P1)
    return n, d

class HebiSimulator(BaseController):
    
    def __init__(self, robot_name="hebi"):
        super().__init__(robot_name=robot_name, external_conf = conf)
        self.torque_control = True
        print("Initialized hebi controller---------------------------------------------------------------")

        # initial pose
        self.p0 = np.array([0., 0., 0.])
        self.joint_names = conf.robot_params[self.robot_name]['joint_names']
        # This is just to repeat
        self.wheel_joints = [5, 6]
        self.suspention_joints = [2]
        # Number of legs
        self.n_leg = 4
        # Joint per leg
        self.joints_per_leg = 7   # TODO Non sono sicuro del numero 7
        # Generate repeated indices
        self.wheel_indexes = [i + self.joints_per_leg * k for k in range(self.n_leg) for i in self.wheel_joints]

        self.suspention_indexes = [i + self.joints_per_leg * k for k in range(self.n_leg) for i in self.suspention_joints]
        self.normals = []  # Will be set later

        self.fig = plt.figure()
        self.ax = self.fig.add_subplot(111, projection='3d')

        # Plot the normals
        for i in enumerate(self.normals):
            self.ax.quiver(0, 0, 0, 0, 0, 0, length=1, normalize=True, label=f'Normal {i+1}')

        self.ax.set_xlabel('X')
        self.ax.set_ylabel('Y')
        self.ax.set_zlabel('Z')
        self.ax.legend()
        plt.title('3D Plot of Normals')
        plt.show()

    def initVars(self):
        super().initVars()
        # load model
        self.q_des_q0 = conf.robot_params[self.robot_name]['q_0']

        self.des_x = 0.
        self.des_y = 0.
        self.des_theta = 0.
        self.basePoseW_des = np.zeros(6) * np.nan
        self.state_log = np.full((3, conf.robot_params[self.robot_name]['buffer_size']), np.nan)
        self.des_state_log = np.full((3, conf.robot_params[self.robot_name]['buffer_size']), np.nan)
        self.basePoseW_des_log = np.full((6, conf.robot_params[self.robot_name]['buffer_size']),  np.nan)
        self.b_base_vel_log = np.full((2, conf.robot_params[self.robot_name]['buffer_size']),  np.nan)
        
        self.w_R_des = np.zeros((3,3))
        
        self.basePoseW_pitch_log = np.full((1, conf.robot_params[self.robot_name]['buffer_size']), np.nan)
        self.basePoseW_pitch_des_log = np.full((1, conf.robot_params[self.robot_name]['buffer_size']), np.nan)
        self.basePoseW_roll_log = np.full((1, conf.robot_params[self.robot_name]['buffer_size']), np.nan)
        self.basePoseW_roll_des_log = np.full((1, conf.robot_params[self.robot_name]['buffer_size']), np.nan)

        self.numberOfJointsPerLeg = 7

    def reset_joints(self, q0, joint_names = None):
        # create the message
        req_reset_joints = SetModelConfigurationRequest()
        req_reset_joints.model_name = self.robot_name
        req_reset_joints.urdf_param_name = 'robot_description'
        if joint_names == None:
            req_reset_joints.joint_names = self.joint_names
        else:
            req_reset_joints.joint_names = joint_names
        req_reset_joints.joint_positions = q0
        self.reset_joints_client(req_reset_joints)
        print(colored(f"---------Resetting Joints to: "+str(q0), "blue"))

    def setModelState(self, model_name='', position=np.zeros(3), orientation=np.array([0,0,0,1])):
        # create the message
        set_position = SetModelStateRequest()
        # create model state
        model_state = ModelState()
        model_state.model_name = model_name
        model_state.pose.position.x = position[0]
        model_state.pose.position.y = position[1]
        model_state.pose.position.z = position[2]
        model_state.pose.orientation.x = orientation[0]
        model_state.pose.orientation.y = orientation[1]
        model_state.pose.orientation.z = orientation[2]
        model_state.pose.orientation.w = orientation[3]
        set_position.model_state = model_state
        # send request and get response (in this case none)
        self.set_state(set_position)

    def logData(self):
        if (self.log_counter<conf.robot_params[self.robot_name]['buffer_size'] ):
            ## add your logs here
            self.des_state_log[0, self.log_counter] = self.des_x
            self.des_state_log[1, self.log_counter] = self.des_y
            self.des_state_log[2, self.log_counter] = self.des_theta
            self.state_log[0, self.log_counter] = self.basePoseW[self.u.sp_crd["LX"]]
            self.state_log[1, self.log_counter] = self.basePoseW[self.u.sp_crd["LY"]]
            self.state_log[2, self.log_counter] =  self.basePoseW[self.u.sp_crd["AZ"]]
            self.basePoseW_des_log[:, self.log_counter] = self.basePoseW_des #basepose is logged in base controller
            
            roll = self.basePoseW[3]  # Roll
            pitch = self.basePoseW[4]  # Pitch
            pitch_des = np.arctan2(-self.w_R_des[2, 0], np.sqrt(self.w_R_des[2, 1]**2 + self.w_R_des[2, 2]**2))
            roll_des = np.arctan2(self.w_R_des[2, 1], self.w_R_des[2, 2])

            self.basePoseW_pitch_log[0, self.log_counter] = pitch
            self.basePoseW_pitch_des_log[0, self.log_counter] = pitch_des
            self.basePoseW_roll_log[0, self.log_counter] = roll
            self.basePoseW_roll_des_log[0, self.log_counter] = roll_des
        super().logData()


    def plotData(self):
        # xy plot
        plt.figure()
        plt.plot(self.des_state_log[0, :], self.des_state_log[1, :], "-r", label="desired")
        plt.plot(self.state_log[0, :], self.state_log[1, :], "-b", label="real")
        plt.legend()
        plt.xlabel("x[m]")
        plt.ylabel("y[m]")
        plt.axis("equal")
        plt.grid(True)

        # joint position
        plotJoint('position', self.time_log, q_log=self.q_log, q_des_log=self.q_des_log, joint_names=['lf_hip_joint', 'lf_shoulder_joint', 'lf_extension_joint'])
        plotJoint('position', self.time_log, q_log=self.q_log, q_des_log=self.q_des_log, joint_names=['lr_hip_joint', 'lr_shoulder_joint', 'lr_extension_joint'])
        plotJoint('position', self.time_log, q_log=self.q_log, q_des_log=self.q_des_log, joint_names=['fr_hip_joint', 'fr_shoulder_joint', 'fr_extension_joint'])
        plotJoint('position', self.time_log, q_log=self.q_log, q_des_log=self.q_des_log, joint_names=['rr_hip_joint', 'rr_shoulder_joint', 'rr_extension_joint'])

        # Griglia per Pitch e Roll
        fig, axs = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

        # Pitch
        axs[0].plot(self.time_log, self.basePoseW_pitch_log[0, :], label="Pitch", color="blue")
        axs[0].plot(self.time_log, self.basePoseW_pitch_des_log[0, :], label="Pitch des", color="red", linestyle="--")
        axs[0].set_ylabel("Pitch [rad]")
        axs[0].legend()
        axs[0].grid(True)

        # Roll
        axs[1].plot(self.time_log, self.basePoseW_roll_log[0, :], label="Roll", color="green")
        axs[1].plot(self.time_log, self.basePoseW_roll_des_log[0, :], label="Roll des", color="orange", linestyle="--")
        axs[1].set_xlabel("Time [s]")
        axs[1].set_ylabel("Roll [rad]")
        axs[1].legend()
        axs[1].grid(True)

        fig.suptitle("Baselink Pitch and Roll")
        plt.tight_layout()
        plt.show()
        # joint velocity
        #plotJoint('velocity', p.time_log, qd_log=p.qd_log, qd_des_log=p.qd_des_log, joint_names=p.joint_names)
        #plotFrame('position', time_log=p.time_log, des_Pose_log=p.basePoseW_des_log, Pose_log=p.basePoseW_log, title='states', frame='W')

    def mapFromWheels(self, wheel_l, wheel_r):
        if not np.isscalar(wheel_l):
            v = np.zeros_like(wheel_l)
            omega = np.zeros_like(wheel_l)
            for i in range(len(wheel_l)):
                v[i] = constants.SPROCKET_RADIUS*(wheel_l[i] + wheel_r[i])/2
                omega[i] = constants.SPROCKET_RADIUS/constants.TRACK_WIDTH*(wheel_r[i] -wheel_l[i])
            return v, omega

    def mapToWheels(self, v_des, omega_des):
        # R = 30mm; H = 40mm
        w_wheels = np.zeros(4)
        arr_des = np.array([v_des, omega_des]).reshape((2, 1))

        R = 0.030

        width_index = 0 # Y
        W_contacts = self.W_contacts
        B_front = abs(W_contacts[0][width_index] - W_contacts[2][width_index])
        B_rear  = abs(W_contacts[1][width_index] - W_contacts[3][width_index])
        B = (B_front + B_rear) / 2

        if B_front > 0 and B_rear > 0:
            J_w = np.array([
                [R/4.0,    R/4.0,    R/4.0,   R/4.0], 
                [-R/2.0*B_front, -R/2.0*B_rear, R/2.0*B_front, R/2.0*B_rear]
            ])
            J_w_pinv = np.linalg.pinv(J_w)
            w_wheels = J_w_pinv @ arr_des

        return w_wheels.reshape(-1)

    def plot_link_frames(self):
        self.fig = plt.figure()
        self.ax = self.fig.add_subplot(111, projection='3d')

        # Plot the normals
        self.ax.quiver(0, 0, 0, 0, 0, 0, length=1, normalize=True, label=f'Normal init')

        self.ax.set_xlabel('X')
        self.ax.set_ylabel('Y')
        self.ax.set_zlabel('Z')
        self.ax.legend()
        plt.title('3D Plot of Normals')
        plt.show()

    def compute_ground_normal(self):
        """
        Calcola la normale del terreno usando 4 punti di contatto (uno per gamba).
        """
        contact_points = self.W_contacts

        points = np.array(contact_points)  # [P1,P2,P3,P4]
        mean_point = np.mean(points, axis=0) # Get Pm from 1/4*(P1,P2,P3,P4)
        A = points - mean_point
        _, _, Vt = np.linalg.svd(A)
        normal = Vt[-1]
        normal = normal / np.linalg.norm(normal) # Makes vector unitary

        return mean_point,np.abs(normal)
    
def Rx(roll):
    """
    Create rotation matrix for x.
    """
    return np.array([
        [1, 0, 0],
        [0, np.cos(roll), -np.sin(roll)],
        [0, np.sin(roll),  np.cos(roll)]
    ])

def Ry(pitch):
    """
    Create rotation matrix for y.
    """
    return np.array([
        [np.cos(pitch), 0, np.sin(pitch)],
        [0,             1, 0],
        [-np.sin(pitch), 0, np.cos(pitch)]
    ])

def Rz(yaw):
    """
    Create rotation matrix for z.
    """
    return np.array([
        [np.cos(yaw), -np.sin(yaw), 0],
        [np.sin(yaw),  np.cos(yaw), 0],
        [0, 0, 1]
    ])

def compute_orientation_error(n, R_base):
    """
    Given a ground normal `n` and the current base rotation `R_base`,
    this function computes:

        - the yaw angle (from normal)
        - a tilt-compensated normal (n_tilde) with yaw removed
        - roll and pitch from n_tilde
        - desired pitch limited between 0 and 0.6
        - desired orientation R_des = Rx * Ry * Rz
        - rotation error matrix e_R = R_base.T @ R_des

    Returns:
        e_R         : rotation error matrix (3x3)
    """
    # Normalize the normal vector
    n = n / np.linalg.norm(n)

    # Step 1: Compute yaw from the ground normal
    yaw = np.arctan2(n[1], n[0])

    # Step 2: Rotate normal to remove yaw influence
    n_tilde = Rz(yaw).T @ n

    # Step 3: Compute pitch and roll from yaw-compensated normal
    pitch = np.arctan2(n_tilde[0], n_tilde[2])
    roll  = np.arctan2(-n_tilde[1] * np.sin(pitch), n_tilde[2])

    # Step 4: Limit the desired pitch between 0 and 0.6
    pitch_des = np.clip(pitch, 0, 0.6)

    # Step 5: Get the actual yaw from R_base
    yaw_actual = np.arctan2(R_base[1, 0], R_base[0, 0])

    # Step 6: Construct the desired rotation matrix
    R_des = Rx(roll) @ Ry(pitch_des) @ Rz(yaw_actual)

    # Step 7: Compute rotation error matrix 
    e_R = R_base @ R_des

    return e_R

def skew(vector):
    """
    Create a skew-symmetric matrix from a 3D vector.
    Works for shape (3,) and (3,1).
    """
    v = np.asarray(vector).reshape(-1)  # flatten to shape (3,)
    if v.shape[0] != 3:
        raise ValueError("Input must be a 3D vector")
    return np.array([
        [0, -v[2], v[1]],
        [v[2], 0, -v[0]],
        [-v[1], v[0], 0]
    ])

def postural_task(B_front, B_rear, L_left, L_right, diag_12, diag_03):
    # Leg 1 to Leg 2

    # TODO Rombo, controllare /2
    
    dx_f0 = [np.nan] * 4
    
    # Leg 0
    dist_01 = p.W_contacts[0] - p.W_contacts[1]
    dist_02 = p.W_contacts[0] - p.W_contacts[2]
    dist_03 = p.W_contacts[0] - p.W_contacts[3]
    n_01 = dist_01 / np.linalg.norm(dist_01)
    n_02 = dist_02 / np.linalg.norm(dist_02)
    n_03 = dist_03 / np.linalg.norm(dist_03)
    dx_f_01_y = n_01 * (L_left - np.linalg.norm(dist_01))
    dx_f_02_x = n_02 * (B_front - np.linalg.norm(dist_02))
    dx_f_03 = n_03 * (diag_03 - np.linalg.norm(dist_03))
    dx_f0[0] = dx_f_01_y + dx_f_02_x + dx_f_03
    
    # Leg 1
    dist_10 = p.W_contacts[1] - p.W_contacts[0]
    dist_13 = p.W_contacts[3] - p.W_contacts[1]
    dist_12 = p.W_contacts[1] - p.W_contacts[2]
    n_10 = dist_10 / np.linalg.norm(dist_10)
    n_13 = dist_13 / np.linalg.norm(dist_13)
    n_12 = dist_12 / np.linalg.norm(dist_12)
    dx_f_10_y = n_10 * (L_left - np.linalg.norm(dist_10))
    dx_f_13_x = n_13 * (B_rear - np.linalg.norm(dist_13))
    dx_f_12 = n_12 * (diag_12 - np.linalg.norm(dist_12))
    dx_f0[1] = dx_f_10_y + dx_f_13_x + dx_f_12

    # Leg 2
    dist_20 = p.W_contacts[2] - p.W_contacts[0]
    dist_23 = p.W_contacts[2] - p.W_contacts[3]
    dist_21 = p.W_contacts[2] - p.W_contacts[1]
    n_20 = dist_20 / np.linalg.norm(dist_20)
    n_23 = dist_23 / np.linalg.norm(dist_23)
    n_21 = dist_21 / np.linalg.norm(dist_21)
    dx_f_20_y = n_20 * (L_right - np.linalg.norm(dist_20))
    dx_f_23_x = n_23 * (B_rear - np.linalg.norm(dist_23))
    dx_f_21 = n_21 * (diag_12 - np.linalg.norm(dist_21))
    dx_f0[2] = dx_f_20_y + dx_f_23_x + dx_f_21

    # Leg 3
    dist_32 = p.W_contacts[3] - p.W_contacts[2]
    dist_31 = p.W_contacts[3] - p.W_contacts[1]
    dist_30 = p.W_contacts[3] - p.W_contacts[0]
    n_32 = dist_32 / np.linalg.norm(dist_32)
    n_31 = dist_31 / np.linalg.norm(dist_31)
    n_30 = dist_30 / np.linalg.norm(dist_30)
    dx_f_32_y = n_31 * (L_right - np.linalg.norm(dist_31))
    dx_f_31_x = n_32 * (B_rear - np.linalg.norm(dist_32))
    dx_f_30 = n_30 * (diag_03 - np.linalg.norm(dist_30))
    dx_f0[3] = dx_f_32_y + dx_f_31_x + dx_f_30

    for i in range(4):
        dx_f0[i][2] = 0  # No vertical movement

    #print(f"dx_f0[0]: ", dx_f0[0])
    #print(f"dx_f0[1]: ", dx_f0[1])
    #print(f"dx_f0[2]: ", dx_f0[2])
    #print(f"dx_f0[3]: ", dx_f0[3])
    #print("---------------------------------------")

    return dx_f0

def compute_null_space_velocity(J_b, w_dx_b_des, dx_f0):
    # Compute the pseudo-inverse of J_b
    J_b_pinv = np.linalg.pinv(J_b)

    # Compute the null space projector
    I = np.eye(J_b.shape[0])  # Identity matrix of size 12x12

    null_space_projector = I - J_b @ J_b_pinv

    # Compute the velocity in the null space
    w_dx_f = J_b @ w_dx_b_des + null_space_projector @ dx_f0

    return w_dx_f

def talker(p):
    p.start()
    additional_args = 'gui:=false'
    p.startSimulator(world_name="bumps.world", additional_args=additional_args)
    p.loadModelAndPublishers()
    p.initVars()
    p.initSubscribers()
    p.startupProcedure()

    p.height_task_flag = True
    p.orient_task_flag = True

    # loop frequency
    p.rate = ros.Rate(1 / conf.robot_params[p.robot_name]['dt'])

    #init joints
    p.q_des = np.copy(p.q_des_q0)
    #p.recorder.start_recording_srv()

    #generate reference
    v_ol = np.linspace(0.4, 0.4, np.int32(200. / conf.robot_params[p.robot_name]['dt']))
    omega_ol = np.linspace(0.2, 0.2, np.int32(200. / conf.robot_params[p.robot_name]['dt']))
    p.des_x = p.p0[0]  # +0.1
    p.des_y = p.p0[1]  # +0.1
    p.des_theta = p.p0[2]  # +0.1
    # p.traj = Trajectory(ModelsList.UNICYCLE, p.des_x, p.des_y, p.des_theta, DT=conf.robot_params[p.robot_name]['dt'], v=v_ol, omega=omega_ol)

    for i in range(len(p.joint_names)):
        print(f"{i}: {p.joint_names[i]}")
    for i in range(len(p.wheel_indexes)):
        print(f"{i}: {p.wheel_indexes[i]}")
    for i in range(len(p.suspention_indexes)):
        print(f"{i}: {p.suspention_indexes[i]}")

    skip_first = True
    init_postural = False
    h_prec = 0
    while not ros.is_shutdown():
        p.updateKinematics()

        p.qd_des = np.zeros(p.robot.na)

        p.v_d = p.joy.target_speed
        p.omega_d = p.joy.target_rotation

        p.application_point, normal_vector = p.compute_ground_normal()
        h = abs(p.basePoseW[2] - p.application_point[2])

        if not skip_first:
            if not init_postural:
                init_postural = True
                B_front = abs(p.W_contacts[0][0] - p.W_contacts[2][0])
                B_rear = abs(p.W_contacts[1][0] - p.W_contacts[3][0])
                L_left = abs(p.W_contacts[0][1] - p.W_contacts[1][1])
                L_right = abs(p.W_contacts[2][1] - p.W_contacts[3][1])
                diag_12 = np.linalg.norm(p.W_contacts[1] - p.W_contacts[2])
                diag_03 = np.linalg.norm(p.W_contacts[0] - p.W_contacts[3])

            # Controller 1
            w_wheels = p.mapToWheels(p.v_d, p.omega_d)
            w_wheels = np.repeat(w_wheels, 2)

            # p.normals, ds = p.get_leg_wheel_plane_normals()

            # if p.joy.snapshot_request == True:
            #     print("Snapshot requested, plotting link frames...")
            #     p.plot_link_frames()

            p.qd_des[p.wheel_indexes] = w_wheels
            # print(p.W_contacts)

            # Controller 2
            # Start of w_dx_b_des
            h_des = p.joy.h_des
            dh = (h - h_prec) / conf.robot_params[p.robot_name]['dt']

            # print(f"desired height: {h_des}")
            # print(f"actual height: {h}")

            # A) height control task
            K_p_h = p.joy.K_p_h
            K_d_h = p.joy.K_d_h
            p.w_height_task = np.array([0, 0, K_p_h * (h_des - h) - K_d_h * (dh)]).reshape(-1, 1)

            # print(w_dx_b_des)

            # B) orientation control task
            # Start of w_w_b_des
            K_p_w = p.joy.K_p_w
            K_d_w = p.joy.K_d_w
            SK_p = np.diag([K_p_w, K_p_w, 0])
            SK_d = np.diag([K_d_w, K_d_w, 0])
            #debug orientation controller
            #w_R_des = p.math_utils.eul2Rot(np.array([0.1,0 ,0.]))

            p.w_R_des = np.diag([normal_vector[0], normal_vector[1], normal_vector[2]])  # TO FIX with rodriguez formula

            ground_angle = np.arctan2(normal_vector[1], normal_vector[0])
            if ground_angle <= np.pi/12:
                p.w_R_des = np.diag([1.0, 1.0, 1.0])

            e = p.b_R_w @ p.w_R_des
            # p.b_R_W or basePoseW[:3]
            b_e = (1./2.) * np.array([e[2, 1] - e[1, 2], e[0, 2] - e[2, 0], e[1, 0] - e[0, 1]]).reshape(-1, 1)
            w_e =p.b_R_w.T @ b_e
            p.w_orient_task = SK_p @ w_e - SK_d @ p.baseTwistW[3:6].reshape(-1, 1)
            # print("w_dx_b_des: ", w_dx_b_des, "w_w_b_des: ", w_w_b_des)



            # Start of w_dx_bf
            w_x_bf = []

            J_b = np.zeros((12,6))
            # desired base twist
            p.baseTwist_des = np.concatenate((p.height_task_flag * p.w_height_task, p.orient_task_flag * p.w_orient_task))

            # compute the mapping jacobian from base twist to feet velocitier
            for i in range(len(p.W_contacts)):
                J_b[3*i:(3*i)+3, :] =np.hstack((-np.eye(3) , skew(p.W_contacts[i] - p.basePoseW[0:3]) ))
            # compute des feet velocities
            w_dx_bf = J_b @ p.baseTwist_des

            # Compute the desired feet velocities in the null space
            dx_f0 = postural_task(B_front, B_rear, L_left, L_right, diag_12, diag_03)
            dx_f0 = np.concatenate(dx_f0).reshape(-1, 1)
            
            

            w_dx_b_des = p.baseTwist_des  # Desired base twist
            w_dx_f = compute_null_space_velocity(J_b, w_dx_b_des, dx_f0)
            
            # Add the null space velocity to the primary task velocity
            w_dx_bf += w_dx_f
            
            J_bT = np.zeros((6, 12))
            # jacobian to map force
            for i in range(len(p.W_contacts)):
                J_bT[:,3*i:(3*i)+3] =np.vstack((np.eye(3) , skew(p.W_contacts[i] - p.basePoseW[0:3]) ))

            # map gravity compensation into ground reaction forces (f_g is 12 dim)
            f_g =  np.linalg.pinv(J_bT) @ np.array([0., 0., p.robot.robotMass*9.81, 0,0,0])

            dq_leg    = [None] * 4
            tau_ffwd  = [np.zeros(3) for _ in range(4)]


            for i in range(4):
                #print("W_contacts:", p.W_contacts)
                #print("Number of J:", len(p.J))
                #print("Shape of each J[i]:", [Ji.shape for Ji in p.J])
                #print(f"J[{i}]: {p.J[i]}")
                J_f_menouno_i = np.linalg.pinv(p.J[i])
               

                range_start = i * 3
                range_end   = (i + 1) * 3

                # dq = {hip, shoulder, extension}
                dq_leg[i] = J_f_menouno_i @ w_dx_bf[range_start:range_end]
                
                #print(f"the i is {i} and dq_leg[i]: {dq_leg[i]}")
                dq_leg[i] = dq_leg[i].reshape(-1, 1)
                #print(f"dq_leg[{i}]: {dq_leg[i].shape}")
                #print("i: ", i, "dq_leg[i]: ", dq_leg[i])
                # Check if is 9.81 or -9.81
                # compute gravity compensation
                h_leg = p.h_joints[i*7:(i+1)*7]

                # better approx
                tau_ffwd[i] = -(p.J[i].T @ f_g[range_start:range_end]).reshape(-1, 1) + p.h_joints[i * 7:(i + 1) * 7].reshape(-1, 1)

                # rude approx valid only for flat terrain
                # f_g = np.array([0, 0, p.robot.robotMass * 9.81 / 4]).reshape(-1, 1)
                # tau_ffwd[i] = -(p.J[i].T @ f_g/4).reshape(-1, 1) + p.h_joints[i * 7:(i + 1) * 7].reshape(-1, 1)

            # Update desired joint velocities


            for i in range(4):
                p.qd_des[0 + i * p.joints_per_leg] = dq_leg[i][0] # Hip
                p.qd_des[1 + i * p.joints_per_leg] = dq_leg[i][1] # Shoulder
                p.qd_des[2 + i * p.joints_per_leg] = dq_leg[i][2] # Extension

                p.tau_ffwd[0 + i * p.joints_per_leg] = tau_ffwd[i][0] # Hip
                p.tau_ffwd[1 + i * p.joints_per_leg] = tau_ffwd[i][1] # Shoulder
                p.tau_ffwd[2 + i * p.joints_per_leg] = tau_ffwd[i][2] # Extension
                
        else:
            skip_first = False

        h_prec = h


        #integrate position
        # p.qd_des = np.zeros(p.robot.na)
        p.q_des = p.q_des + p.qd_des * conf.robot_params[p.robot_name]['dt']

        p.send_des_jstate(p.q_des, p.qd_des, p.tau_ffwd)
        p.ros_pub.publishVisual(delete_markers=False)

        # log variables
        p.logData()

        # wait for synconization of the control loop
        p.rate.sleep()
        p.time = np.round(p.time + np.array([conf.robot_params[p.robot_name]['dt']]), 4)  # to avoid issues of dt 0.0009999

    joy.stop()
    #if p.SAVE_BAGS:
    #p.recorder.stop_recording_srv()


if __name__ == '__main__':
    joy = MovementController()

    p = HebiSimulator(robotName)
    p.joy = joy

    joy.start()
    
    try:
        talker(p)
    except (ros.ROSInterruptException, ros.service.ServiceException):
        print("EXCEPTION RAISED")
    ros.signal_shutdown("killed")
    p.deregister_node()

    joy.stop()

    if conf.plotting:
        print("Plotting")
        p.plotData()
        _ = input("Press Enter to close the plots...")