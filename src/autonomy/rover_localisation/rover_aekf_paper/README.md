# rover_aekf_paper

The rover's estimate from its four steered wheels, the IMU and optionally GPS, with an extended Kalman filter
that adapts its own noise with the laws of arXiv 1702.00884. It is written for this package, not taken from
`robot_localization`, and carries its own copy of the filter core (the same as `rover_aekf`) so that it
depends on no other filter.

| Part | Does |
|---|---|
| wheel chain | `rover_localization_base`: wheel velocities, the body velocity fit and the IMU covariances |
| `aekf_paper_node` | the filter: measurements in, `odometry/filtered` and `odom` to `base_footprint` out, `/diagnostics` with what it adapted |
| `navsat_transform_node` | GPS conversion of `robot_localization`, with `use_gps` |

The maths is in plain modules that import no ROS: `model.py` (motion model), `ekf_core.py` (predict, update,
guards), `paper_law.py` (the adaptation), `estimator.py` (sensors, time order, the adaptation applied),
`measurements.py` (what a message gives a sensor) and `settings.py` (the file and the node's parameters).

## Run

```bash
./rover build
./rover sim                                    # in one terminal
ros2 launch rover_aekf_paper aekf_paper.launch.py use_sim_time:=true   # in another
```

Every setting of the filter is in [`config/localization.yaml`](config/localization.yaml): the switches, the
frames, Q and P0, what each sensor fuses, the adaptation and the GPS conversion. The wheel chain and the wheel
noise are in `rover_localization_base/config/wheel_odometry.yaml`. A launch argument wins over the file, an
empty one does not: `use_imu`, `use_gps`, `gps_topic`, `publish_tf`, `wheel_chain`, `noisy_wheels`, `high_rate`,
`use_sim_time`, `odom_topic` and `config_file`.

## The filter

State, in the body frame for the velocities: `x y z  roll pitch yaw  vx vy vz  wroll wpitch wyaw`. The
velocities are constant over a step. In `two_d_mode` (no IMU) the height, roll, pitch and their rates stay zero.
Each measurement is a direct reading of some of these states: a wheel gives `vx vy vz`, the fitted body velocity
`wyaw`, the IMU `roll pitch` and the three rates, GPS `x y`. Measurements are applied one by one in the order
of their time stamps. One older than the state is dropped and counted.

## The adaptation (`paper_law.py`)

Eq. 11 and Eq. 15 of [Akhlaghi, Zhou, Huang, arXiv 1702.00884](https://arxiv.org/abs/1702.00884), with the
innovation `d = z - h(x-)`, the residual `e = z - h(x+)`, the gain `K` and `alpha` (0.3 in the paper):

```
R_k = alpha R_{k-1} + (1 - alpha) (e e' + H P- H')
Q_k = alpha Q_{k-1} + (1 - alpha) (K d d' K')
```

Every term is positive semi-definite, so nothing is subtracted and R and Q cannot become indefinite, which
is the weakness of the Sage-Husa form in [`rover_aekf`](../rover_aekf/README.md). The order of the paper's
Fig. 1 is kept: predict with `Q_{k-1}`, correct with `R_{k-1}`, then update R and Q. The paper is a
power-system model, only these two laws are taken from it, the rover model is the one of `rover_aekf`.

Two points the paper leaves open, and what is done:

| Point | Here |
|---|---|
| Fig. 1 draws R_k before the gain, which needs the posterior | the gain uses `R_{k-1}` |
| `K d d' K'` has low rank and is small when the filter is right, so Q falls and the filter stops listening | `q_min_ratio` (default 0.1) keeps each Q above that fraction of its start. `0.0` is the paper exactly |

The second is not hypothetical: here the law runs after every accepted measurement, five or six per time
step, and with `q_min_ratio: 0` Q was at the floor within a second and the IMU roll no longer followed.
Other settings: `alpha`, `adapt_r`, `adapt_q`, `diagonal_only` (the paper keeps full matrices), `r_min_ratio`
(default 0.01, `0.0` is the paper) and `max_dt` (a gap in the data freezes the adaptation of that update). A non-finite
value, a refused (gated) measurement and a step without time change nothing.

## Limits

- R and Q cannot both be found from the innovations alone, so the pair can drift. `q_min_ratio` is the only
  bound on Q here, there is no upper one.
- Two sensors that disagree on the same state are not told apart from noise.
- Not run on the real rover. GPS is tested only in the simulator. See
  [`rover_localization_base`](../rover_localization_base/README.md) for the wheel chain.
