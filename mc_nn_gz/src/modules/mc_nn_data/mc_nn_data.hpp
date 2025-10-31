/****************************************************************************
 *
 *   Copyright (c) 2012-2019 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file mc_nn_data.hpp
 *
 * @author kmert <kamilmertzin@gmail.com>
 */

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <lib/parameters/param.h>
#include <lib/matrix/matrix/math.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include <uORB/topics/mc_nn_data.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/actuator_motors.h>

#include <uORB/topics/vehicle_status.h>



class MCNeuralData : public ModuleBase<MCNeuralData>, public ModuleParams, public px4::ScheduledWorkItem
{
public:

    MCNeuralData();

    /** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase */
	int print_status() override;

    bool Init();

private:
    void Run() override;

    // Functions
    void check_neural_data_log();
    void update_last_msg();
    void transform_ned_body();
    void publish_last_msg();

    // Subscriptions
    uORB::Subscription _trajectory_setpoint_sub{ORB_ID(trajectory_setpoint)};
    uORB::Subscription _local_position_sub{ORB_ID(vehicle_local_position)};
    uORB::Subscription _angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
    uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
    uORB::Subscription _actuator_motors_sub{ORB_ID(actuator_motors)};

    uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

    // Publications
    uORB::Publication<mc_nn_data_s> _mc_nn_data_pub{ORB_ID(mc_nn_data)};

    // Variables
    int _p_log_mc_nn_data;
    bool log_mc_nn_data;
    int _vehicle_mode;

    float _last_pos_err_x{0.0f};
    float _last_pos_err_y{0.0f};
    float _last_pos_err_z{0.0f};
    float _last_yaw_err{0.0f};

    float _last_rot_mat_00{0.0f};
    float _last_rot_mat_01{0.0f};
    float _last_rot_mat_02{0.0f};
    float _last_rot_mat_10{0.0f};
    float _last_rot_mat_11{0.0f};
    float _last_rot_mat_12{0.0f};

    float _last_lin_vel_x{0.0f};
    float _last_lin_vel_y{0.0f};
    float _last_lin_vel_z{0.0f};

    float _last_ang_vel_x{0.0f};
    float _last_ang_vel_y{0.0f};
    float _last_ang_vel_z{0.0f};

    float _last_actuator_0{0.0f};
    float _last_actuator_1{0.0f};
    float _last_actuator_2{0.0f};
    float _last_actuator_3{0.0f};

    matrix::Vector3f    pos_err_body{};
    matrix::Vector3f    lin_vel_body{};

    // Structs
    trajectory_setpoint_s _trajectory_setpoint;
    vehicle_local_position_s _local_position;
    vehicle_angular_velocity_s _angular_velocity;
    vehicle_attitude_s _attitude;
    actuator_motors_s _actuator_motors;

    vehicle_status_s _vehicle_status;

    // Parameters
    DEFINE_PARAMETERS(
		(ParamInt<px4::params::LOG_MC_NN_DATA>) _param_log_mc_nn_data
	)
};
