# px4-neural-control

Neural network flight control for PX4 multicopters.

The network learns from PX4's own controller. Flight data is logged while PX4 flies the vehicle, a small network is trained on that data, and the trained network then drives the motors directly from inside PX4.

> **Experimental.** Intended for simulation (Gazebo). The network commands the motors directly, so do not fly it on a real vehicle without your own safety checks.

## How it works

```
 1. Fly              2. Log               3. Train            4. Control
 mc_nn_tune   --->   mc_nn_data   --->   neural_train.py  --->  mc_nn_control
 visits a grid       publishes state     TensorFlow model       runs the model
 of setpoints        and motor output    exported to TFLite     and drives motors
```

## Repository layout

| Path | What it is |
|---|---|
| `mc_nn_gz/` | PX4 external modules (`mc_nn_tune`, `mc_nn_data`) and the `mc_nn_data` uORB message |
| `model_training/` | Training script, exports a `.tflite` model |
| `mc_nn_control/` | Modified version of PX4's `mc_nn_control` module, which runs the model |

## Modules

### `mc_nn_tune`: data collection flight mode

Registers a flight mode called **Neural Tune**. It takes the position where the mode was entered as a reference, then flies to a grid of setpoints around it, returning to the reference after each one. Once the position grid is finished it does the same for yaw.

| Parameter | Default | Meaning |
|---|---|---|
| `MC_NN_TUNE_DIST` | 3.0 m | How far the grid extends from the reference on each axis |
| `MC_NN_TUNE_STEP` | 0.2 m | Distance between setpoints |
| `MC_NN_TUNE_YWSTP` | 0.1 rad | Yaw step |

The vehicle only moves up, and towards positive X and Y, from the reference. The defaults create a dense grid of thousands of points, so use a larger step for a quick test.

### `mc_nn_data`: training data publisher

Publishes the `mc_nn_data` topic at about 50 Hz.

| `LOG_MC_NN_DATA` | Behaviour |
|---|---|
| 0 (default) | Off |
| 1 | Only in the Neural Tune mode |
| 2 | Always |

Option 1 checks for navigation state 24 (`EXTERNAL2`), so it only works if Neural Tune is the second external mode to register. Use option 2 if nothing is being published.

### `mc_nn_control`: neural controller

Registers a flight mode called **Neural Control** and runs the network on every angular velocity update. With `MC_NN_MANL_CTRL` set to 1 (default) the sticks move the position setpoint. With 0 it follows the `trajectory_setpoint` topic.

## Network

| | |
|---|---|
| Inputs (16) | Position error in body frame (3), yaw error (1), first two rows of the rotation matrix (6), linear velocity in body frame (3), angular velocity (3) |
| Layers | Dense 64, Dense 32, Dense 4 with `tanh` |
| Outputs (4) | Motor commands in [-1, 1], rescaled to [0, 1] before being sent to the motors |

## Usage

You need a working [PX4 development environment](https://docs.px4.io/main/en/dev_setup/dev_env.html). PX4's neural control module requires Ubuntu 24.04 or newer.

### 1. Build PX4 with the modules

Copy the files in `mc_nn_control/` over the ones in `PX4-Autopilot/src/modules/mc_nn_control/`, then from the PX4 directory:

```sh
make px4_sitl_neural gz_x500 EXTERNAL_MODULES_LOCATION=/path/to/px4-neural-control/mc_nn_gz
```

### 2. Collect data

In the PX4 console:

```sh
param set LOG_MC_NN_DATA 2
mc_nn_data start
mc_nn_tune start
```

Take off, then switch to the **Neural Tune** mode. The `mc_nn_data` topic has to be added to the [logged topics](https://docs.px4.io/main/en/dev_log/logging.html) to end up in the flight log.

### 3. Train

Convert the logged `mc_nn_data` topic to a CSV file, set its path at the top of `neural_train.py`, then:

```sh
pip install tensorflow pandas scikit-learn matplotlib
python model_training/neural_train.py
```

This writes `df_neuraltune_nn.tflite`.

> The network output is in [-1, 1], while logged motor commands are in [0, 1]. Scale the `actuator_*` columns with `2 * u - 1` before training, so that they match the rescaling done in `mc_nn_control`.

### 4. Put the model in PX4

```sh
xxd -i df_neuraltune_nn.tflite > model_data.cc
```

Copy the array into `control_net.cpp` and its size into `control_net.hpp`, then rebuild. See the [PX4 TFLM guide](https://docs.px4.io/main/en/neural_networks/tflm.html) for details.

### 5. Fly

Start `mc_nn_control` if it is not already running, take off, and switch to the **Neural Control** mode.

## Credits

`mc_nn_control` is based on the [PX4 module](https://docs.px4.io/main/en/neural_networks/mc_neural_network_control.html) by Sindre Meyer Hegre and Welf Rehberg (NTNU). `mc_nn_tune`, `mc_nn_data` and the training script are by Kamil Mert.

The PX4 modules carry the BSD 3-Clause license in their file headers.
