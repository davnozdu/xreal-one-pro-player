# Pilot 3DoF: what the original firmware uses

Extracted 2026-11-30 from the One Pro firmware dump (Pilot 2.0, `/usrdata/pilot`).

## Virtual screen (pilot/conf/pilot_default_config.json)

- Canvas depth 1–10 m, default 4 m, step 1 m (fine step 0.1 m).
- Size = factor of the 50° diagonal FOV (`marketing_diagonal_fov_degree`):
  normal [0.8, 0.9, 0.95, 1.0, 1.3], default index 3 (1.0); 3D/real_3D default 0.95.
- normal: `maintain_fov_on_depth_change = false` -> a farther canvas looks smaller.
  3D/real_3D/ultra_wide: `true` (size kept on depth change).
- Transitions: depth 500 ms, FOV factor 500 ms, recenter 500 ms (tracking.recenter_duration_ms 800).
- Follow: `osd.follow_rotation_degree_threshold = 5.0` deg, check every 30 ms.
- Saved user values: pilot_data/flinger_user_config_normal.json (canvas_depth_saved,
  canvas_size_factor_saved, offset_yaw/pitch/roll_degree_saved).
- Refresh in 3DoF: 60 Hz DP is shown at 120 Hz (`dp_oled_refresh_rate_map.3dof`).

## Sensor fusion (libnr_perception.so, perception_3dof, section "SensorFusion")

An EKF over gyro + accelerometer (+ magnetometer). Each default is a table of 5 values,
one per device variant (Pilot picks the column; the One Pro column is not confirmed,
variants 1–3 run the IMU at 1 kHz, 0 and 4 at ~416 Hz). Decoded from the loader at
0x1f8c00..0x1fb200 (key string + 5-double default table + field offset).

| Parameter | v0 | v1 | v2 | v3 | v4 |
|---|---|---|---|---|---|
| DefaultGyroscopeTimestep_s | 0.0024 | 0.001 | 0.001 | 0.001 | 0.0024 |
| SmoothingFactor | 0.05 | 0.05 | 0.05 | 0.05 | 0.05 |
| Accelerometer/Gyroscope/MagneticLowPassCutOffFrequencyHz | 200 | 50 | 50 | 50 | 200 |
| MinAccelNoiseSigma | 0.2 | 0.2 | 0.2 | 0.2 | 0.2 |
| MaxAccelNoiseSigma | 10 | 20 | 20 | 20 | 10 |
| MaxAccelNormChange | 0.2 | 0.2 | 0.2 | 0.2 | 0.2 |
| InitialStateCovariancePitchRoll | 0.04 | 0.04 | 0.04 | 0.04 | 0.04 |
| InitialStateCovarianceGyroBias | 2.5e-5 | 1e-5 | 1e-5 | 1e-5 | 2.5e-5 |
| InitialProcessCovarianceValueAngularRate | 1e-5 | 1e-5 | 1e-5 | 1e-5 | 1e-5 |
| InitialProcessCovarianceValueRandomWalk | 0 | 0 | 0 | 0 | 0 |
| ZeroVelocityGyroMeasurementCovariance | 0.03 | 0.03 | 0.03 | 0.03 | 0.03 |
| FakeHeadingNoiseCovariance | 0.003 | 0.003 | 0.003 | 0.003 | 0.003 |
| AbsoluteStaticPeakPeakThreshold | 0.03 | 0.03 | 0.03 | 0.03 | 0.03 |
| EkfUpdateGyroVariance_1 / _2 / _3 | 3e-5 / 0.003 / 0.1 | same | same | same | 1e-4 / 0.009 / 0.1 |
| EkfUpdateAccVariance_1 / _2 / _3 | 0.003 / 0.04 / 1.0 | 0.003 / 0.01 / 1.0 | same as v1 | same as v1 | 0.01 / 0.08 / 1.0 |
| EkfUpdateCovariance2dAccelemeterCoefficient | 5 | 5 | 5 | 5 | 5 |
| EkfUpdateCovariance2dGyroscope / AccNormDiffCoefficient | 0 | 0 | 0 | 0 | 0 |
| ZeroAngularRateUpdateGyroBiasDiffThreshold | 0.01 | 0.001 | 0.001 | 0.001 | 0.01 |
| EkfUpdateWithOnlyGravityThreshold | 0.004 | 0.004 | 0.004 | 0.004 | 0.004 |
| GravityNorm | 9.81 | 9.81 | 9.81 | 9.81 | 9.81 |
| GravityStartNormDiffThreshold | -1 | 2 | 2 | 2 | -1 |
| StartGyroNormThreshold | -1 | 0.2 | 0.2 | 0.2 | -1 |
| GravityUpdateBiasThreshold / CheckTime | 4e-4 / 1 s | same | same | same | same |
| TempratureBiasCorrectionLambda | 0.01 | 0 | 0 | 0 | 0.01 |
| EkfUpdateCovarianceMultplier_Magnetic_1 / _2 | 8000 / 10 | 5000 / 1 | 5000 / 1 | 5000 / 1 | 8000 / 10 |
| EkfMagneticOutlierCountThreshold | 3000 | 300 | 300 | 750 | 3000 |
| MagUpdateAngleThreshold / CheckTime | 1° / 10 s | same | same | same | same |

Not decoded (ints/bools read without a table): UsingGravityUpdate, UsingZeroAngularRateUpdate,
Gyroscope/Accelemeter/MagneticSensorFilterSize, AbsoluteStaticWindowSize, UseMagnetic,
WaitCountToAlignWithGravity, UseVisualUpdateFlag. Units: rad, rad/s, m/s^2, seconds/ns.
