/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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


#pragma once

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/register_ext_component_request.h>
#include <uORB/topics/unregister_ext_component.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/arming_check_reply.h>
#include <uORB/topics/arming_check_request.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/parameter_update.h>

#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>



class MCNeuralTune : public ModuleBase<MCNeuralTune>, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:

	MCNeuralTune();
	~MCNeuralTune() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool Init();

private:
	void Run() override;

	// Functions
	void RegisterFlightMode();
	void UnregisterFlightMode(int8_t arming_check_id, int8_t mode_id);
	void ConfigureFlightMode(int8_t mode_id);
	void ReplyToArmingCheck(int8_t request_id);
	void CheckModeRegistration();
	void get_parameters();
        void populate_next_sp();
        void populate_ref_sp();
        void check_for_arrival();
        void get_reference_location();


	// Subscriptions
	uORB::Subscription _register_ext_component_reply_sub{ORB_ID(register_ext_component_reply)};
	uORB::Subscription _arming_check_request_sub{ORB_ID(arming_check_request)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
        uORB::Subscription _trajectory_setpoint_sub{ORB_ID(trajectory_setpoint)};
        uORB::Subscription _local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};

	// Publications
	uORB::Publication<register_ext_component_request_s> _register_ext_component_request_pub{ORB_ID(register_ext_component_request)};
	uORB::Publication<unregister_ext_component_s> _unregister_ext_component_pub{ORB_ID(unregister_ext_component)};
	uORB::Publication<vehicle_control_mode_s> _config_control_setpoints_pub{ORB_ID(config_control_setpoints)};
	uORB::Publication<arming_check_reply_s> _arming_check_reply_pub{ORB_ID(arming_check_reply)};
        uORB::Publication<trajectory_setpoint_s> _trajectory_setpoint_pub{ORB_ID(trajectory_setpoint)};
        uORB::Publication<vehicle_status_s> _vehicle_status_pub{ORB_ID(vehicle_status)};

	// Variables
	uint8_t _mode_request_id{119};
	int8_t _arming_check_id{-1};
	int8_t _mode_id{-1};
	bool _sent_mode_registration{false};
	bool _got_reference_location{false};
        bool waiting_for_arrival{false};
        float neural_tuning_dist;
        float neural_tuning_step;
        float neural_tuning_yaw_step;
        bool arrival_loc_is_target{true};
        bool xyz_setpoints_finished{false};
        bool yaw_setpoints_finished{false};
        bool z_axis_finished{false};
        bool yz_axis_finished{false};
        bool xyz_axis_finished{false};
        bool xyz_yaw_axis_finished{false};
        bool yaw_axis_finished{false};

	// Structs
        struct _reference_location_s{
                float x;
                float y;
                float z;
                float yaw;
        };

        struct _target_location_s{
                float x;
                float y;
                float z;
                float yaw;
        };

	vehicle_status_s _vehicle_status;
        trajectory_setpoint_s _trajectory_setpoint;
        vehicle_local_position_s _local_position;
        _reference_location_s _reference_location;
        _target_location_s _target_location;

        // Parameters
        DEFINE_PARAMETERS(
		(ParamFloat<px4::params::MC_NN_TUNE_DIST>) _param_mc_nn_tune_dist,
		(ParamFloat<px4::params::MC_NN_TUNE_STEP>) _param_mc_nn_tune_step,
		(ParamFloat<px4::params::MC_NN_TUNE_YWSTP>) _param_mc_nn_tune_yaw_step
	)

};
