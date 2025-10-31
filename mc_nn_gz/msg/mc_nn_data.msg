# Required datas for neural network controller tuning 

uint64 timestamp # [us] Time since system start.

float64 pos_err_x 	# Position error in roll axis (trajectory_setpoint.position[0] - local_position.x)
float64 pos_err_y 	# Position error in pitch axis (trajectory_setpoint.position[1] - local_position.y)
float64 pos_err_z 	# Position error in vertical axis (trajectory_setpoint.position[2] - local_position.z)
float64 yaw_err     # Position error in yaw axis (trajectory_setpoint.yaw - local_position.heading)

# First 2 rows of rotation matrix which is converted from attitude quaternions.
float64 rot_mat_00 	# Rotation matrix element (0,0)
float64 rot_mat_01 	# Rotation matrix element (0,1)
float64 rot_mat_02 	# Rotation matrix element (0,2)
float64 rot_mat_10 	# Rotation matrix element (1,0)
float64 rot_mat_11 	# Rotation matrix element (1,1)
float64 rot_mat_12 	# Rotation matrpix element (1,2)

float64 lin_vel_x 	# Linear velocity in roll axis
float64 lin_vel_y 	# Linear velocity in pitch axis
float64 lin_vel_z 	# Linear velocity in vertical axis

float64 ang_vel_x 	# Angular velocity in roll axis
float64 ang_vel_y 	# Angular velocity in pitch axis
float64 ang_vel_z 	# Angular velocity in yaw axis

float32 actuator_0 	# Actuator command 0
float32 actuator_1 	# Actuator command 1
float32 actuator_2 	# Actuator command 2
float32 actuator_3 	# Actuator command 3

# TOPICS mc_nn_data
