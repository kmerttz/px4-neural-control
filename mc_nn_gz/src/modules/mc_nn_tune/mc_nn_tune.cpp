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
 * @file mc_nn_tune.cpp
 *
 * @author kmert <kamilmertzin@gmail.com>
 */
#include "mc_nn_tune.hpp"

#ifdef __PX4_NUTTX
#include <drivers/drv_hrt.h>
#else
#include <chrono>
#endif

using namespace time_literals;

MCNeuralTune::MCNeuralTune() :
ModuleParams(nullptr),
ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{

}

MCNeuralTune::~MCNeuralTune()
{

}


void
MCNeuralTune::RegisterFlightMode()
{

	register_ext_component_request_s register_ext_component_request{};

	register_ext_component_request.timestamp = hrt_absolute_time();

	register_ext_component_request.request_id = _mode_request_id;
	strncpy(register_ext_component_request.name, "Neural Tune", sizeof(register_ext_component_request.name) - 1);

	register_ext_component_request.px4_ros2_api_version = 1;

	register_ext_component_request.register_arming_check = true;
	register_ext_component_request.register_mode = true;

	_register_ext_component_request_pub.publish(register_ext_component_request);
}

void
MCNeuralTune::UnregisterFlightMode(int8_t arming_check_id, int8_t mode_id)
{
	unregister_ext_component_s unregister_ext_component{};

	unregister_ext_component.timestamp = hrt_absolute_time();

	unregister_ext_component.arming_check_id = arming_check_id;
	strncpy(unregister_ext_component.name, "Neural Tune", sizeof(unregister_ext_component.name) - 1);

	unregister_ext_component.mode_id = mode_id;

	_unregister_ext_component_pub.publish(unregister_ext_component);
}

void
MCNeuralTune::ConfigureFlightMode(int8_t mode_id)
{
	vehicle_control_mode_s config_control_setpoints{};

	config_control_setpoints.source_id = mode_id;

	config_control_setpoints.flag_control_position_enabled = true;
	config_control_setpoints.flag_control_manual_enabled = false;
	config_control_setpoints.flag_control_climb_rate_enabled = true;

	config_control_setpoints.flag_multicopter_position_control_enabled = true;

	config_control_setpoints.flag_control_termination_enabled = true;

	config_control_setpoints.flag_control_attitude_enabled = true;
	config_control_setpoints.flag_control_rates_enabled = true;
	config_control_setpoints.flag_control_allocation_enabled = true;
	_config_control_setpoints_pub.publish(config_control_setpoints);
}

void
MCNeuralTune::CheckModeRegistration()
{
	register_ext_component_reply_s register_ext_component_reply;
	int tries = register_ext_component_reply.ORB_QUEUE_LENGTH;

	while (_register_ext_component_reply_sub.update(&register_ext_component_reply) && --tries >= 0) {
		if (register_ext_component_reply.request_id == _mode_request_id && register_ext_component_reply.success) {
			_arming_check_id = register_ext_component_reply.arming_check_id;
			_mode_id = register_ext_component_reply.mode_id;
			PX4_INFO("Flight mode registration successful, arming_check_id: %d, mode_id: %d", _arming_check_id, _mode_id);
			ConfigureFlightMode(_mode_id);
			break;
		}
	}
}

void
MCNeuralTune::ReplyToArmingCheck(int8_t request_id)
{
	arming_check_reply_s arming_check_reply;
	arming_check_reply.timestamp = hrt_absolute_time();
	arming_check_reply.request_id = request_id;
	arming_check_reply.registration_id = _arming_check_id;
	arming_check_reply.health_component_index = arming_check_reply.HEALTH_COMPONENT_INDEX_NONE;
	arming_check_reply.num_events = 0;
	arming_check_reply.can_arm_and_run = true;
	arming_check_reply.mode_req_angular_velocity = false;
	arming_check_reply.mode_req_local_position = false;
	arming_check_reply.mode_req_attitude = false;
	arming_check_reply.mode_req_local_alt = false;
	arming_check_reply.mode_req_home_position = false;
	arming_check_reply.mode_req_mission = false;
	arming_check_reply.mode_req_global_position = false;
	arming_check_reply.mode_req_prevent_arming = false;
	arming_check_reply.mode_req_manual_control = false;
	_arming_check_reply_pub.publish(arming_check_reply);
}

void
MCNeuralTune::get_parameters()
{

	updateParams();

	neural_tuning_dist = _param_mc_nn_tune_dist.get();
	neural_tuning_step = _param_mc_nn_tune_step.get();
	neural_tuning_yaw_step = _param_mc_nn_tune_yaw_step.get();
}

void
MCNeuralTune::get_reference_location()
{
    _local_position_sub.update(&_local_position);

    _reference_location.x = _local_position.x;
    _reference_location.y = _local_position.y;
    _reference_location.z = _local_position.z;
    _reference_location.yaw = 2.3;

    _target_location.x = _reference_location.x;
    _target_location.y = _reference_location.y;
    _target_location.z = _reference_location.z;
    _target_location.yaw = _reference_location.yaw;
}

void
MCNeuralTune::populate_next_sp()
{
    if (!xyz_setpoints_finished)
    {
        _target_location.z -= neural_tuning_step;
        if (_target_location.z < _reference_location.z - neural_tuning_dist)
        {
            _target_location.z = _reference_location.z;
            _target_location.y += neural_tuning_step;
            PX4_INFO("Z axis finished");
            if (_target_location.y > _reference_location.y + neural_tuning_dist)
            {
                _target_location.y = _reference_location.y;
                _target_location.x += neural_tuning_step;
                PX4_INFO("YZ axis finished");

                if (_target_location.x > _reference_location.x + neural_tuning_dist)
                {
                    _target_location.x = _reference_location.x;
                    xyz_setpoints_finished = true;
                //     _target_location.yaw += neural_tuning_yaw_step;
                    PX4_INFO("XYZ axis finished");
                //     if (_target_location.yaw > _reference_location.yaw + 1.5f)
                //     {
                //         _target_location.yaw = _reference_location.yaw;
                //         xyz_setpoints_finished = true;
                //         PX4_INFO("XYZ-YAW axis finished");
		//     }
                }
            }
        }
	_trajectory_setpoint = {};
        _trajectory_setpoint.position[0] = _target_location.x;
        _trajectory_setpoint.position[1] = _target_location.y;
        _trajectory_setpoint.position[2] = _target_location.z;
        _trajectory_setpoint.yaw = _target_location.yaw;
    } else
    {
        if (!yaw_setpoints_finished)
        {
            _target_location.yaw += neural_tuning_yaw_step;
            if (_target_location.yaw > _reference_location.yaw + 3.14f)
            {
                _target_location.yaw = _reference_location.yaw;
                yaw_setpoints_finished = true;
            }

            _trajectory_setpoint.position[0] = _reference_location.x;
            _trajectory_setpoint.position[1] = _reference_location.y;
            _trajectory_setpoint.position[2] = _reference_location.z;
            _trajectory_setpoint.yaw = _target_location.yaw;
        }
    }
}

void
MCNeuralTune::populate_ref_sp()
{
    _trajectory_setpoint = {};

    _trajectory_setpoint.position[0] = _reference_location.x;
    _trajectory_setpoint.position[1] = _reference_location.y;
    _trajectory_setpoint.position[2] = _reference_location.z;
    _trajectory_setpoint.yaw = 2.3;

}

void
MCNeuralTune::check_for_arrival()
{
    _local_position_sub.update(&_local_position);

    const float dx = fabsf(_local_position.x - _trajectory_setpoint.position[0]);
    const float dy = fabsf(_local_position.y - _trajectory_setpoint.position[1]);
    const float dz = fabsf(_local_position.z - _trajectory_setpoint.position[2]);
    const float dyaw = fabsf(_local_position.heading - _trajectory_setpoint.yaw);

    if (dx < 0.1f && dy < 0.1f && dz < 0.1f && dyaw < 0.05f)
    {
        waiting_for_arrival = false;
    } else
    {
        waiting_for_arrival = true;
    }
}

bool
MCNeuralTune::Init()
{
	ScheduleNow();
	return true;
}


int
MCNeuralTune::task_spawn(int argc, char *argv[])
{
    MCNeuralTune*instance = new MCNeuralTune();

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

void
MCNeuralTune::Run()
{
        if (should_exit()) {
                if (_sent_mode_registration) {
                        UnregisterFlightMode(_arming_check_id, _mode_id);
                }
                exit_and_cleanup();
                return;
        }

        if (!_sent_mode_registration) {
                RegisterFlightMode();
                _sent_mode_registration = true;
                ScheduleDelayed(100_ms);
                return;
        }

        if (_mode_id == -1) {
                CheckModeRegistration();
                ScheduleDelayed(100_ms);
                return;
        }

        if (_arming_check_request_sub.updated()) {
                arming_check_request_s arming_check_request;
                _arming_check_request_sub.copy(&arming_check_request);
                ReplyToArmingCheck(arming_check_request.request_id);
        }

        _vehicle_status_sub.update(&_vehicle_status);

        if (_vehicle_status.nav_state != _mode_id)
        {
                _got_reference_location = false;
                ScheduleDelayed(250_ms);
                return;
        }

	if (!_got_reference_location)
	{
		get_parameters();
		get_reference_location();
		_got_reference_location = true;
	}

	if (!xyz_setpoints_finished)
	{
		if (waiting_for_arrival)
		{
			check_for_arrival();
			_trajectory_setpoint.timestamp = hrt_absolute_time();
			_trajectory_setpoint_pub.publish(_trajectory_setpoint);
			ScheduleDelayed(10_ms);
			return;
		}

		arrival_loc_is_target = !arrival_loc_is_target;

		if (arrival_loc_is_target == true)
		{
			populate_next_sp();
			waiting_for_arrival = true;
		} else
		{
			populate_ref_sp();
			waiting_for_arrival = true;
		}

		ScheduleDelayed(10_ms);
		return;
	}
	else {
		if (!yaw_setpoints_finished)
		{
			if (waiting_for_arrival)
			{
				check_for_arrival();
				_trajectory_setpoint.timestamp = hrt_absolute_time();
				_trajectory_setpoint_pub.publish(_trajectory_setpoint);
				ScheduleDelayed(10_ms);
				return;
			}

			arrival_loc_is_target = !arrival_loc_is_target;
			if (arrival_loc_is_target)
			{
				populate_next_sp();
				waiting_for_arrival = true;

			} else
			{
				populate_ref_sp();
				waiting_for_arrival = true;
			}
			ScheduleDelayed(10_ms);
			return;

		}else
		{
			_vehicle_status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
			_vehicle_status.timestamp = hrt_absolute_time();
			_vehicle_status_pub.publish(_vehicle_status);
			ScheduleDelayed(10_ms);
			return;
		}

	}
	ScheduleDelayed(10_ms);
	return;
}

int
MCNeuralTune::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int
MCNeuralTune::print_usage(const char *reason)
{
	if (reason) {
		PX4_ERR("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Custom Mode
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_nn_tune", "mode");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}



extern "C" __EXPORT int mc_nn_tune_main(int argc, char *argv[])
{
	return MCNeuralTune::main(argc, argv);
}
