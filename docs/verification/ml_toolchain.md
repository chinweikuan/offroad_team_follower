# Training on macOS, inference in the container

Status: passed (2026-12-03)

## Question

Policies are trained on the macOS host, where PyTorch can use the Apple GPU (MPS), and
run inside the container next to the simulator, on the CPU. Does that path work, do the
outputs match, and is inference fast enough for a 10 Hz control loop while Gazebo runs?

Acceptance:
- Training runs on MPS and the loss falls.
- The container loads the weights trained on macOS, and its outputs differ from the
  host's by less than 1e-4.
- With the simulator running, p99 inference latency at batch 1 is below 20 ms. A 10 Hz
  loop has 100 ms per step, and most of it belongs to perception and ROS.

This checks the toolchain only. The model is a stand-in, the data is synthetic, and the
loss says nothing about learning the task.

## Setup

| Item | macOS host | Container |
|---|---|---|
| Hardware | Apple M4 Pro, 24 GB | arm64 container on the same host, shared with Gazebo |
| Python | 3.12 (conda env `offroad_ml`, `tools/ml_smoke/environment.yml`) | 3.12 (system) |
| PyTorch | 2.14.1 | 2.14.1+cpu in the virtual environment `/opt/ml` |

The container installs PyTorch into a virtual environment created with
`--system-site-packages`. Installing it into the system Python would upgrade
setuptools (68.1.2 to 78.1.0) and sympy (1.12 to 1.14.0), which ROS and colcon depend
on. The environment still sees `rclpy` and the other ROS packages, and the system
Python keeps its original packages.

The stand-in model (`tools/ml_smoke/model.py`) takes a 3 × 96 × 96 image and a
16-value vector and returns two velocity commands. Two sizes bracket a first policy:

| Size | Parameters |
|---|---|
| small | 50,722 |
| large | 344,258 |

## Training on macOS

`tools/ml_smoke/train_mac.py`, 4096 synthetic samples, batch 64, 5 epochs:

| Size | MPS, s per epoch | CPU, s per epoch | Speed-up | Loss (MPS) |
|---|---|---|---|---|
| small | 0.33 | 4.06 | 12× | 0.336 → 0.053 |
| large | 0.64 | 9.35 | 15× | 0.280 → 0.007 |

## Same outputs on both sides

The weights trained on MPS are saved with `torch.save` and loaded in the container.
For 8 fixed inputs, the largest output difference is:

| Size | Container vs host CPU | Container vs host MPS |
|---|---|---|
| small | 1.8e-07 | 3.6e-07 |
| large | 1.8e-07 | 6.0e-07 |

## Inference latency in the container

`tools/ml_smoke/infer_check.py`, batch 1, 1000 runs after 50 warm-up runs.

"With simulation" means the tiled 200 × 40 m world from large_map_rtf.md was running
with four people moving and all four sensor topics subscribed through `ros_gz_bridge`.

| Size | Threads | Idle p50 / p99 (ms) | With simulation p50 / p99 (ms) |
|---|---|---|---|
| small | 1 | 1.52 / 2.56 | 1.94 / 5.14 |
| small | 2 | 2.58 / 7.30 | 3.24 / 9.19 |
| large | 1 | 2.02 / 3.07 | 3.04 / 6.91 |
| large | 2 | 3.15 / 5.98 | 4.66 / 8.90 |

The worst case, p99 9.19 ms, is under the 20 ms threshold. One thread is faster than
two for models this small: splitting the work costs more than it saves. Use
`torch.set_num_threads(1)` for the policy unless a larger model shows otherwise.

The simulator ran at 2.12× real time during this test, with 0 stalls.

## Conclusion

Training on MPS, moving the weights with `torch.save`, and running them on the
container's CPU works. The outputs match to within 1e-6, and inference with the
simulator running takes under 10 ms at p99. The container uses the PyTorch virtual
environment at `/opt/ml`.

## Limits

- The model is a stand-in. The real observation and action format comes with the
  observation ADR (phase 0.7). A much larger image encoder needs this check again.
- Latency was measured in a loop, not inside a ROS node. Message conversion and the
  executor add time that is not included here.
- The effect of inference on the simulator's speed was not isolated. In this test the
  simulator ran at 2.12× real time, while large_map_rtf.md measured 1.73× in another
  session. The two runs differ by session as well, so this does not show that inference
  is free.
- Weights are moved through the shared repository folder. Versioned storage for real
  models comes with phase 2.
