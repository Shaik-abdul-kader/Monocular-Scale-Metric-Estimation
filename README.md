# Monocular-Scale-Metric-Estimation

# Monocular Visual Odometry Metric Scale Estimation Using IMU

## 1. Overview

This repository implements an IMU-assisted metric scale estimation algorithm for monocular Visual Odometry (VO).

Monocular Visual Odometry estimates the camera trajectory up to an unknown scale. Consequently, the translation estimated by a monocular VO system is expressed in arbitrary units rather than physical metric units.

This project addresses the scale ambiguity by combining:

- Monocular Visual Odometry (VO)
- Inertial Measurement Unit (IMU)
- IMU orientation measurements
- Gravity compensation
- Bias-compensated displacement estimation
- SVD-based scale and rotation estimation

The algorithm estimates the metric scale of monocular VO without requiring GPS, external motion-capture systems, or known initial velocity.

The implementation is developed as a ROS 2 node and publishes metric-scaled odometry.

---

## 2. System Architecture

The algorithm receives two primary inputs:

1. Monocular VO odometry containing position estimates in arbitrary scale.
2. IMU measurements containing linear acceleration and orientation.

The processing pipeline is:

```text
              Monocular Visual Odometry
                        |
                        |
                 VO Position (p_vo)
                        |
                        |
                        v
                Second Difference
                        |
                        |
                        +-------------------+
                                            |
                                            |
                                            v
                                      Scale Estimator
                                            ^
                                            |
                                            |
              IMU Measurements              |
              (Acceleration + Orientation)  |
                        |                   |
                        v                   |
                Gravity Compensation       |
                        |                   |
                        v                   |
                IMU Integration             |
                        |                   |
                        v                   |
                 Second Difference --------+
                                            |
                                            v
                                  Bias Elimination
                                            |
                                            v
                                  SVD / Procrustes
                                            |
                                  +---------+---------+
                                  |         |         |
                                  v         v         v
                                Scale    Rotation    Bias
                                  |
                                  v
                           Metric Odometry
                                  |
                                  v
                         ROS 2 Odometry Topic
```

---

## 3. Mathematical Formulation

### 3.1 Monocular Scale Ambiguity

The relationship between VO displacement and metric displacement is:

$$
\Delta \mathbf{p}_{\mathrm{metric}}
=
\lambda R \Delta \mathbf{p}_{\mathrm{vo}}
$$

where:

- $\lambda$ is the unknown metric scale.
- $R$ is the rotation from the VO world frame to the gravity-aligned IMU world frame.

The objective is to estimate both $\lambda$ and $R$.


## 3.2 Velocity-Independent Second Differences

Consider three odometry timestamps:

$$
t_0 < t_1 < t_2
$$

Define:

$$
T_{01}=t_1-t_0
$$

$$
T_{02}=t_2-t_0
$$

$$
T_{12}=t_2-t_1
$$

The time ratio is:

$$
r=\frac{T_{02}}{T_{01}}
$$

The VO second difference is:

$$
\boxed{
\mathbf{d}_{vo}
=
(\mathbf{p}_2-\mathbf{p}_0)
-
r(\mathbf{p}_1-\mathbf{p}_0)
}
$$

For the IMU, acceleration is integrated twice from $t_0$, assuming zero initial velocity and position.

Let the resulting positions at $t_1$ and $t_2$ be:

$$
\mathbf{P}_1,\quad \mathbf{P}_2
$$

The IMU second difference becomes:

$$
\boxed{
\mathbf{d}_{imu}
=
\mathbf{P}_2-r\mathbf{P}_1
}
$$

The initial velocity contribution cancels:

$$
\mathbf{v}_0T_{02}
-
r\mathbf{v}_0T_{01}
=0
$$

Therefore, the method does not require knowledge of the initial velocity.

## 3.3 Bias Compensation

The IMU displacement can contain errors due to accelerometer bias and attitude errors.

The estimation model is:

$$
\boxed{
\mathbf{d}_{imu,k}
=
\lambda R\mathbf{d}_{vo,k}
+
c_k\mathbf{b}
}
$$

where:

$$
\boxed{
c_k=\frac{1}{2}T_{02}T_{12}
}
$$

- $\mathbf{b}$ is a constant world-frame acceleration bias.
- $c_k$ represents the second-difference response to constant acceleration.
- $k$ represents the estimation window.

The bias term is eliminated by projecting the measurements onto the subspace orthogonal to the bias regressor.

## 3.4 Bias-Eliminated Procrustes Estimation

The estimator maintains the following running sums:

$$
S_{cc}=\sum_k c_k^2
$$

$$
S_{ca}=\sum_k c_k\mathbf{d}_{imu,k}
$$

$$
S_{cb}=\sum_k c_k\mathbf{d}_{vo,k}
$$

$$
S_{ab}
=
\sum_k
\mathbf{d}_{imu,k}
\mathbf{d}_{vo,k}^{T}
$$

$$
S_{bb}
=
\sum_k
\left\|\mathbf{d}_{vo,k}\right\|^2
$$

The projected cross-covariance matrix is:

$$
\boxed{
H=
S_{ab}
-
\frac{S_{ca}S_{cb}^{T}}{S_{cc}}
}
$$

The projected VO energy is:

$$
\boxed{
B=
S_{bb}
-
\frac{\left\|S_{cb}\right\|^2}{S_{cc}}
}
$$

Perform Singular Value Decomposition:

$$
H=U\Sigma V^T
$$

The rotation is estimated using:

$$
\boxed{
R=USV^T
}
$$

where:

$$
S=
\begin{bmatrix}
1&0&0\\
0&1&0\\
0&0&\det(UV^T)
\end{bmatrix}
$$

ensures a proper rotation with determinant $+1$.

The metric scale is:

$$
\boxed{
\lambda=
\frac{\mathrm{tr}(\Sigma S)}{B}
}
$$

Finally, the acceleration bias is recovered as:

$$
\boxed{
\mathbf{b}
=
\frac{
S_{ca}-\lambda R S_{cb}
}{
S_{cc}
}
}
$$

This provides a closed-form solution for metric scale, rotation, and constant acceleration bias.

## 4. IMU Processing

### 4.1 Gravity Compensation

The IMU acceleration is transformed into the gravity-aligned world frame using the IMU orientation.

$$
\boxed{
\mathbf{a}_w(t)
=
R_{wb}(t)\mathbf{a}_b(t)
-
\begin{bmatrix}
0\\
0\\
g
\end{bmatrix}
}
$$

where:

- $R_{wb}$ is the body-to-world rotation.
- $\mathbf{a}_b$ is the measured accelerometer acceleration.
- $g=9.80665\ \text{m/s}^2$.

The implementation assumes a world frame with positive Z pointing upwards and an IMU orientation quaternion that rotates body-frame vectors into the world frame.

### 4.2 IMU Integration

The IMU acceleration is integrated using midpoint integration.

For two consecutive samples:

$$
\mathbf{a}_m
=
\frac{
\mathbf{a}_{i-1}+\mathbf{a}_i
}{2}
$$

Velocity update:

$$
\boxed{
\mathbf{v}_i
=
\mathbf{v}_{i-1}
+
\mathbf{a}_m\Delta t
}
$$

Position update:

$$
\boxed{
\mathbf{P}_i
=
\mathbf{P}_{i-1}
+
\mathbf{v}_{i-1}\Delta t
+
\frac{1}{2}\mathbf{a}_m\Delta t^2
}
$$

Linear interpolation is used to obtain IMU measurements at the exact VO timestamps. Quaternion SLERP is used for orientation interpolation.

IMU integration windows containing gaps larger than the configured maximum are rejected.

## 5. Scale Estimation

The estimator processes VO odometry using a sliding window.

For a window containing $N$ odometry intervals, three positions are selected:

$$
\mathbf{p}_0,\quad
\mathbf{p}_1,\quad
\mathbf{p}_2
$$

The algorithm calculates the VO and IMU second differences and adds valid measurement pairs to the estimator.

The estimator uses running sums instead of storing all previous measurement pairs.

This makes each estimation update computationally efficient.

A forgetting factor can optionally discount older measurements:

$$
0 < f \leq 1
$$

- $f=1$: All historical measurements have equal weight.
- $f<1$: Older measurements gradually lose influence.

The estimator reports scale only after collecting the minimum required number of valid measurement pairs.

## 6. Scale Stability

The implementation maintains a history of recent scale estimates.

Scale stability is evaluated using the relative spread of the estimates:

$$
\boxed{
\mathrm{Spread}
=
\frac{
\lambda_{\max}-\lambda_{\min}
}{
\lambda
}
}
$$

The scale is considered stable when:

$$
\mathrm{Spread}
<
\mathrm{stability\ threshold}
$$

The node can optionally publish metric odometry only after the scale becomes stable.

## 7. Metric Odometry Generation

Once a valid scale estimate is available, the VO translation is converted into metric units.

For consecutive VO positions:

$$
\boxed{
\Delta\mathbf{p}_{vo}
=
\mathbf{p}_{vo,k}
-
\mathbf{p}_{vo,k-1}
}
$$

Metric position is updated as:

$$
\boxed{
\mathbf{p}_{metric,k}
=
\mathbf{p}_{metric,k-1}
+
\lambda R\Delta\mathbf{p}_{vo}
}
$$

The rotation can optionally be applied to express the metric trajectory in the gravity-aligned IMU world frame.

Metric velocity is calculated as:

$$
\boxed{
\mathbf{v}_{metric}
=
\frac{
\lambda R\Delta\mathbf{p}_{vo}
}{
\Delta t
}
}
$$

The velocity is converted into the child/body frame before publishing the ROS 2 odometry message.

The angular velocity is passed through from the input odometry.

## 8. ROS 2 Interfaces

### Subscribed Topics

| Topic | Message Type | Description |
|---|---|---|
| `/cube/imu` | `sensor_msgs/msg/Imu` | IMU acceleration and orientation |
| `/monocular/odom` | `nav_msgs/msg/Odometry` | Monocular VO odometry |

### Published Topics

| Topic | Message Type | Description |
|---|---|---|
| `/metric_odom` | `nav_msgs/msg/Odometry` | Metric-scaled odometry |

The input topics can be changed using ROS 2 parameters.

## 9. ROS 2 Parameters

| Parameter | Default | Description |
|---|---|---|
| `imu_topic` | `/cube/imu` | IMU input topic |
| `odom_topic` | `/monocular/odom` | Monocular VO input topic |
| `metric_odom_topic` | `/metric_odom` | Metric odometry output topic |
| `window_frames` | `36` | Number of odometry intervals used to construct each window |
| `min_imu_displacement` | `0.005` | Minimum accepted IMU second-difference magnitude |
| `gravity` | `9.80665` | Gravitational acceleration |
| `forgetting` | `1.0` | Forgetting factor for historical measurements |
| `stability_threshold` | `0.02` | Relative scale spread threshold |
| `publish_only_when_stable` | `false` | Publish only after scale stability |
| `rotate_to_gravity_frame` | `false` | Rotate output into the gravity-aligned world frame |
| `frame_id` | Empty | Optional output parent frame override |
| `child_frame_id` | Empty | Optional output child frame override |

## 10. Building

Make sure ROS 2 and the required dependencies are installed.

Required dependencies include:

- ROS 2
- Eigen3
- rclcpp
- sensor_msgs
- nav_msgs
- builtin_interfaces

## 11. Monitoring

Check the published metric odometry:

```bash
ros2 topic echo /metric_odom
```

Check the topic frequency:

```bash
ros2 topic hz /metric_odom
```

Check the available input topics:

```bash
ros2 topic list
```

The estimator reports:

- Current metric scale.
- Number of valid estimation pairs.
- Scale stability percentage.
- Estimated world-frame acceleration bias.

Example log format:

```text
Scale 6.6437 (pairs 25, spread 1.25 % STABLE)
bias [0.0123 -0.0045 0.0182] m/s^2
```

## 12. Important Assumptions and Limitations

- The IMU orientation must be valid and correctly represent the body-to-world rotation.
- Gravity compensation assumes a gravity-aligned world frame with positive Z upwards.
- IMU and VO timestamps must be synchronized.
- The IMU integration assumes sufficiently high sampling frequency and limited measurement gaps.
- The current bias model assumes a constant world-frame acceleration bias.
- Camera-IMU lever-arm displacement is neglected.
- The estimator requires sufficient translational acceleration excitation.
- Pure rotation and constant-velocity motion do not provide sufficient information for reliable scale estimation.
- The VO trajectory must remain consistent and should not undergo unhandled map resets or coordinate-frame discontinuities.

## 13. Future Improvements

Potential extensions include:

- Estimating body-frame accelerometer bias instead of assuming constant world-frame bias.
- Camera-IMU lever-arm compensation.
- Robust outlier rejection for invalid VO/IMU windows.
- Improved scale stability detection using robust statistical methods.
- Adaptive window selection based on motion excitation.
- Integration into an Error-State Extended Kalman Filter (ES-EKF).
- Fusion with barometer and GPS measurements for additional metric constraints.

## 14. Author

**Shaik Abdul Kader**

Repository: [Monocular Scale Metric Estimation](https://github.com/Shaik-abdul-kader/Monocular-Scale-Metric-Estimation)

