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
 * @file mc_nn_data.cpp
 *
 * @author kmert <kamilmertzin@gmail.com>
 */

#include "mc_nn_data.hpp"

using namespace time_literals;

MCNeuralData::MCNeuralData():
	ModuleParams(nullptr),
    ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
}

void MCNeuralData::check_neural_data_log()
{
    _vehicle_status_sub.update(&_vehicle_status);

    _param_log_mc_nn_data.update();
    _p_log_mc_nn_data = _param_log_mc_nn_data.get();

    if (_p_log_mc_nn_data == 2)
    {
	log_mc_nn_data = true;
	return;
    }


    else if (_p_log_mc_nn_data == 1)
    {
	if (_vehicle_status.nav_state == 24)
	{
	    log_mc_nn_data = true;
	    return;
	}
    }

    log_mc_nn_data = false;
}

void MCNeuralData::transform_ned_body()
{
	_trajectory_setpoint_sub.update(&_trajectory_setpoint);
	_local_position_sub.update(&_local_position);

	matrix::Vector3f pos_err_ned(
	_trajectory_setpoint.position[0] - _local_position.x,
	_trajectory_setpoint.position[1] - _local_position.y,
	_trajectory_setpoint.position[2] - _local_position.z
	);


	matrix::Vector3f lin_vel_ned(
	_local_position.vx,
	_local_position.vy,
	_local_position.vz
	);

	matrix::Quatf attitude_q(_attitude.q);
	matrix::Dcmf R_body_to_world(attitude_q);
	matrix::Dcmf R_world_to_body = R_body_to_world.transpose();

	pos_err_body = R_world_to_body * pos_err_ned;
	lin_vel_body = R_world_to_body * lin_vel_ned;
}

void MCNeuralData::update_last_msg()
{
    _local_position_sub.update(&_local_position);
    _angular_velocity_sub.update(&_angular_velocity);
    _attitude_sub.update(&_attitude);
    _actuator_motors_sub.update(&_actuator_motors);

    _last_pos_err_x = pos_err_body(0);
    _last_pos_err_y = pos_err_body(1);
    _last_pos_err_z = pos_err_body(2);
    _last_yaw_err = matrix::wrap_pi(_trajectory_setpoint.yaw - _local_position.heading);

    _last_lin_vel_x = lin_vel_body(0);
    _last_lin_vel_y = lin_vel_body(1);
    _last_lin_vel_z = lin_vel_body(2);

    _last_ang_vel_x = _angular_velocity.xyz[0];
    _last_ang_vel_y = _angular_velocity.xyz[1];
    _last_ang_vel_z = _angular_velocity.xyz[2];

    _last_actuator_0 = _actuator_motors.control[0];
    _last_actuator_1 = _actuator_motors.control[1];
    _last_actuator_2 = _actuator_motors.control[2];
    _last_actuator_3 = _actuator_motors.control[3];


    matrix::Quatf q(_attitude.q[0], _attitude.q[1], _attitude.q[2], _attitude.q[3]);
    matrix::Dcmf R(q);

    _last_rot_mat_00 = R(0,0);
    _last_rot_mat_01 = R(0,1);
    _last_rot_mat_02 = R(0,2);
    _last_rot_mat_10 = R(1,0);
    _last_rot_mat_11 = R(1,1);
    _last_rot_mat_12 = R(1,2);
}

void MCNeuralData::publish_last_msg()
{
    mc_nn_data_s msg{};

    msg.timestamp = hrt_absolute_time();

    msg.pos_err_x = _last_pos_err_x;
    msg.pos_err_y = _last_pos_err_y;
    msg.pos_err_z = _last_pos_err_z;
    msg.yaw_err = _last_yaw_err;

    msg.rot_mat_00 = _last_rot_mat_00;
    msg.rot_mat_01 = _last_rot_mat_01;
    msg.rot_mat_02 = _last_rot_mat_02;
    msg.rot_mat_10 = _last_rot_mat_10;
    msg.rot_mat_11 = _last_rot_mat_11;
    msg.rot_mat_12 = _last_rot_mat_12;

    msg.lin_vel_x = _last_lin_vel_x;
    msg.lin_vel_y = _last_lin_vel_y;
    msg.lin_vel_z = _last_lin_vel_z;

    msg.ang_vel_x = _last_ang_vel_x;
    msg.ang_vel_y = _last_ang_vel_y;
    msg.ang_vel_z = _last_ang_vel_z;

    msg.actuator_0 = _last_actuator_0;
    msg.actuator_1 = _last_actuator_1;
    msg.actuator_2 = _last_actuator_2;
    msg.actuator_3 = _last_actuator_3;

    _mc_nn_data_pub.publish(msg);
}

bool MCNeuralData::Init()
{
    ScheduleNow();
    return true;
}

int MCNeuralData::task_spawn(int argc, char *argv[])
{
    MCNeuralData*instance = new MCNeuralData();

    if (!instance) {
	PX4_ERR("Allocation failed");
	return PX4_ERROR;
    }

    _object.store(instance);
    _task_id = task_id_is_work_queue;

    if (instance->Init()) {
	return PX4_OK;
    }

    delete instance;
    _object.store(nullptr);
    _task_id = -1;
    return PX4_ERROR;
}

void MCNeuralData::Run()
{
    if (should_exit())
    {
		exit_and_cleanup();
		return;
	}

    check_neural_data_log();

    if (!log_mc_nn_data)
    {
		ScheduleDelayed(1_s);
		return;
    }

    transform_ned_body();
    update_last_msg();
    publish_last_msg();

    ScheduleDelayed(20_ms);
}

int MCNeuralData::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}


int MCNeuralData::print_status()
{
	if (!log_mc_nn_data) {
		PX4_INFO("Publishing neural data is disabled");

	} else {
		PX4_INFO("Publishing neural data");
	}

	return 0;
}

int MCNeuralData::print_usage(const char *reason)
{
	if (reason) {
		PX4_ERR("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Multicopter Data Publisher Module for Neural Network Tuning.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_nn_data", "publisher");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}



extern "C" __EXPORT int mc_nn_data_main(int argc, char *argv[])
{
	return MCNeuralData::main(argc, argv);
}

