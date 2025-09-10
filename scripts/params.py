# -*- coding: utf-8 -*-
"""
Created on Thu Apr 18 09:47:07 2019

@author: student
"""

import numpy as np
import math

robot_params = {}

per_leg_kp = [300, 200, 8000, 30, 20, 5, 5]
per_leg_kd = [  30, 25, 100, 1.0, 0.7, 0.3, 0.3]
per_leg_ki = [  0, 0, 0, 0.0, 0.0, 0.0, 0.0]

robot_params['hebi'] = {
    'dt': 0.005,
    'kp': np.array(28*[30.]),
    'kd':  np.array(28*[1.]),
    'q_0':  np.array([0.3,  0, 0.05,0,0,0,0, #lf
                      0.3,  0, 0.05,0,0,0,0, #lh
                      -0.3, 0, 0.05,0,0,0,0, #rf
                      -0.3, 0, 0.05,0,0,0,0, #rh
                       ]),
    'joint_names': [
        'lf_hip_joint',
        'lf_shoulder_joint',
        'lf_extension_joint',
        'lf_foot_pitch_joint',
        'lf_foot_roll_joint',
        'lf_wheel_front_joint',
        'lf_wheel_rear_joint',
        'lr_hip_joint',
        'lr_shoulder_joint',
        'lr_extension_joint',
        'lr_foot_pitch_joint',
        'lr_foot_roll_joint',
        'lr_wheel_front_joint',
        'lr_wheel_rear_joint',
        'rf_hip_joint',
        'rf_shoulder_joint',
        'rf_extension_joint',
        'rf_foot_pitch_joint',
        'rf_foot_roll_joint',
        'rf_wheel_front_joint',
        'rf_wheel_rear_joint',
        'rr_hip_joint',
        'rr_shoulder_joint',
        'rr_extension_joint',
        'rr_foot_pitch_joint',
        'rr_foot_roll_joint',
        'rr_wheel_front_joint',
        'rr_wheel_rear_joint'
    ],
    'ee_frames': ['lf_foot', 'lr_foot', 'rf_foot',  'rr_foot'],
    'force_th': 10,
    'spawn_x': -0.,
    'spawn_y': 0.0,
    'spawn_z': 0.6,
    'buffer_size': 7000,

    'n_legs': 4,
    'leg': {
        'n_joints': 7,
        'hip_joints': [0],
        'shoulder_joints': [1],
        'suspension_joints': [2],
        'wheel_joints': [5, 6],
    }
}

robot_params['hebi']['kp'] = np.array(per_leg_kp * 4, dtype=float)
robot_params['hebi']['kd'] = np.array(per_leg_kd * 4, dtype=float)
robot_params['hebi']['ki'] = np.array(per_leg_ki * 4, dtype=float)

verbose = True
plotting = True