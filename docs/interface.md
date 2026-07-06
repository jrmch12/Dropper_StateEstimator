# EKF Estimator — Interface Specification

This document defines the **inputs, outputs, and parameters** of the DropperOS EKF estimator. 

Hardware: **3 IMU, 2 Magnetometer, 3 Lidar, 2 GPS. No barometer.**

---

## 1. Inputs — Sensor Data Structs

The estimator consumes raw sensor data organized in DropperOS structs. Each struct maps to a FreeRTOS task that produces it.

### 1.1 IMUData

| Field | Type | Unit | Notes |
|---|---|---|---|
| `timestamp_us` | `uint32_t` | µs | Sample timestamp |
| `acceleration_G[3]` | `Eigen::Vector3d[3]` | G | 3 IMUs, body-frame accel |
| `gyroscope_rad_s[3]` | `Eigen::Vector3d[3]` | rad/s | 3 IMUs, body-frame angular rate |
| `temperature_cDeg[3]` | `int16_t[3]` | 0.01 °C | Sensor temperature (diagnostic) |

- **Rate**: 200 Hz (drives the EKF update cycle)
- **All 3 IMUs must be populated** — the multi-instance EKF assigns one per instance
- The estimator internally converts rates to delta-angle/delta-velocity (integrated samples) as the EKF core requires

### 1.2 GPSData

| Field | Type | Unit | Notes |
|---|---|---|---|
| `timestamp` | `uint32_t` | µs | Sample timestamp |
| `latitude` | `double` | deg | WGS84 |
| `longitude` | `double` | deg | WGS84 |
| `altitude` | `double` | m | Above MSL |
| `vel_n` | `float` | m/s | North velocity |
| `vel_e` | `float` | m/s | East velocity |
| `vel_d` | `float` | m/s | Down velocity |
| `hacc` | `float` | m | 1-σ horizontal position accuracy |
| `vacc` | `float` | m | 1-σ vertical position accuracy |
| `sacc` | `float` | m/s | 1-σ speed accuracy |
| `fix_type` | `uint8_t` | — | 0–1: no fix, 2: 2D, 3: 3D, 4: DGPS, 5: RTK |
| `nsats` | `uint8_t` | — | Satellites used |
| `pdop` | `float` | — | Position dilution of precision |

- **Rate**: ~5–10 Hz (typical u-blox M8/M9)
- **Required fields** not currently in the DropperOS struct: `vel_n`, `vel_e`, `vel_d`, `hacc`, `vacc`, `sacc`, `fix_type`, `nsats`, `pdop`. These have been added to the estimator's copy and need to be propagated to the OS struct by the GPS task.
- The GPS provides the primary position and velocity aiding, and serves as the height reference (no barometer)

### 1.3 MagData

| Field | Type | Unit | Notes |
|---|---|---|---|
| `timestamp` | `uint32_t` | µs | Sample timestamp |
| `magneticField` | `Eigen::Vector3d` | µT | 3-axis magnetic field (sensor-averaged) |

- **Rate**: ~50–100 Hz
- Currently a single averaged reading from 2 sensors. If per-sensor readings become available, each could feed a separate EKF instance.
- The estimator converts µT → Gauss internally (EKFcore expects Gauss)

### 1.4 LidarData

| Field | Type | Unit | Notes |
|---|---|---|---|
| `timestamp_us` | `uint32_t` | µs | Sample timestamp |
| `distance_to_ground_cm` | `double` | cm | Fused/selected ground distance |
| `distances_cm[3]` | `int16_t[3]` | cm | Per-sensor raw readings |
| `angle_deg` | `Eigen::Vector3d` | deg | Sensor orientation (info only) |

- **Rate**: ~50 Hz (TF-Luna)
- The estimator uses `distance_to_ground_cm` and converts cm → m internally
- Lidar is used for range-finder height aiding during low-altitude flight and landing

### 1.5 BarometerData (NOT USED)

The Dropper vehicle has **no barometer**. The estimator disables baro fusion via `EkfConfig::baro_enabled = false`. The `updateBarometer()` method is present in the interface for API completeness but is a no-op when baro is disabled in EKFcore.

---

## 2. Output — StateEstimationData

The estimator produces the  `StateEstimationData` data struct.

### 2.1 Primary State

| Field | Type | Unit | Notes |
|---|---|---|---|
| `orientation` | `Eigen::Quaterniond` | — | Attitude quaternion (NED→body), w-first |
| `position` | `Eigen::Vector3d` | m | NED position relative to origin |
| `velocity` | `Eigen::Vector3d` | m/s | NED velocity |
| `angularVelocity` | `Eigen::Vector3d` | rad/s | Body-frame angular rate (bias-corrected) |

### 2.2 Bias Estimates

| Field | Type | Unit | Notes |
|---|---|---|---|
| `gyroBias` | `Eigen::Vector3d` | rad/s | Estimated gyroscope bias |
| `accelBias` | `Eigen::Vector3d` | m/s² | Estimated accelerometer bias |

### 2.3 Uncertainty (1-σ standard deviations)

| Field | Type | Unit | Notes |
|---|---|---|---|
| `positionStd` | `Eigen::Vector3d` | m | NED position σ |
| `velocityStd` | `Eigen::Vector3d` | m/s | NED velocity σ |
| `headingStd` | `float` | rad | Yaw σ |
| `tiltStd` | `float` | rad | Tilt (roll+pitch) σ |

### 2.4 Validity and Health

| Field | Type | Notes |
|---|---|---|
| `attitudeValid` | `bool` | Filter tilt alignment complete |
| `positionValid` | `bool` | Horizontal position estimate is valid |
| `velocityValid` | `bool` | Velocity estimate is valid |
| `faultFlags` | `uint32_t` | Bitmask — see EKFcore `fault_status_u` |
| `selectedInstance` | `int8_t` | Which EKF instance (0–2) is active |
| `instanceHealthy[3]` | `bool[3]` | Per-instance health status |

### 2.5 Timestamp

| Field | Type | Unit | Notes |
|---|---|---|---|
| `timeStamp` | `uint32_t` | µs | Time of the estimate (delayed by filter lag) |

---

## 3. Simulink Block Interface


### 3.1 Input Ports

| Port | Label | Width | DropperOS struct | Bus object |
|---|---|---|---|---|
| 0 | IMU | 19 | `IMUData` | `IMUBus` |
| 1 | GPS | 13 | `GPSData` | `GPSBus` |
| 2 | Mag | 4 | `MagData` | `MagBus` |
| 3 | Lidar | 2 | `LidarData` | `LidarBus` |

**Port 0 — IMU (indices 0–18)**

| idx | signal | struct field |
|---|---|---|
| 0 | `timestamp_us` | `IMUData.timestamp_us` |
| 1–3 | `acc_x0, acc_y0, acc_z0` | `IMUData.acceleration_G[0]` (G) |
| 4–6 | `gyr_x0, gyr_y0, gyr_z0` | `IMUData.gyroscope_rad_s[0]` (rad/s) |
| 7–9 | `acc_x1, acc_y1, acc_z1` | `IMUData.acceleration_G[1]` |
| 10–12 | `gyr_x1, gyr_y1, gyr_z1` | `IMUData.gyroscope_rad_s[1]` |
| 13–15 | `acc_x2, acc_y2, acc_z2` | `IMUData.acceleration_G[2]` |
| 16–18 | `gyr_x2, gyr_y2, gyr_z2` | `IMUData.gyroscope_rad_s[2]` |

**Port 1 — GPS (indices 0–12)**

| idx | signal | struct field |
|---|---|---|
| 0 | `valid` | 1.0 = fuse this step, 0.0 = skip |
| 1 | `lat` | `GPSData.latitude` (deg) |
| 2 | `lon` | `GPSData.longitude` (deg) |
| 3 | `alt` | `GPSData.altitude` (m MSL) |
| 4 | `vel_n` | `GPSData.vel_n` (m/s) |
| 5 | `vel_e` | `GPSData.vel_e` (m/s) |
| 6 | `vel_d` | `GPSData.vel_d` (m/s) |
| 7 | `hacc` | `GPSData.hacc` (m) |
| 8 | `vacc` | `GPSData.vacc` (m) |
| 9 | `sacc` | `GPSData.sacc` (m/s) |
| 10 | `fix_type` | `GPSData.fix_type` |
| 11 | `nsats` | `GPSData.nsats` |
| 12 | `pdop` | `GPSData.pdop` |

When `valid = 1`, the block sets `GPSData.timestamp = IMUData.timestamp_us`.

**Port 2 — Mag (indices 0–3)**

| idx | signal | struct field |
|---|---|---|
| 0 | `valid` | 1.0 = fuse this step, 0.0 = skip |
| 1 | `mag_x` | `MagData.magneticField.x()` (µT) |
| 2 | `mag_y` | `MagData.magneticField.y()` (µT) |
| 3 | `mag_z` | `MagData.magneticField.z()` (µT) |

**Port 3 — Lidar (indices 0–1)**

| idx | signal | struct field |
|---|---|---|
| 0 | `valid` | 1.0 = fuse this step, 0.0 = skip |
| 1 | `distance_to_ground_cm` | `LidarData.distance_to_ground_cm` (cm) |

### 3.2 Output Ports

Output ports map to groups within `StateEstimationData` (see §2).

| Port | Label | Width | Bus object |
|---|---|---|---|
| 0 | Attitude | 4 | `AttitudeBus` |
| 1 | Position | 3 | `PositionBus` |
| 2 | Velocity | 3 | `VelocityBus` |
| 3 | BodyRates | 3 | `BodyRatesBus` |
| 4 | Biases | 6 | `BiasesBus` |
| 5 | Uncertainty | 8 | `UncertaintyBus` |
| 6 | Health | 8 | `HealthBus` |

**Port 0 — Attitude (indices 0–3)**

| idx | signal | struct field |
|---|---|---|
| 0–3 | `qw, qx, qy, qz` | `StateEstimationData.orientation` (w-first) |

**Port 1 — Position (indices 0–2)**

| idx | signal | struct field |
|---|---|---|
| 0–2 | `pN, pE, pD` | `StateEstimationData.position` (m, NED) |

**Port 2 — Velocity (indices 0–2)**

| idx | signal | struct field |
|---|---|---|
| 0–2 | `vN, vE, vD` | `StateEstimationData.velocity` (m/s, NED) |

**Port 3 — BodyRates (indices 0–2)**

| idx | signal | struct field |
|---|---|---|
| 0–2 | `wx, wy, wz` | `StateEstimationData.angularVelocity` (rad/s) |

**Port 4 — Biases (indices 0–5)**

| idx | signal | struct field |
|---|---|---|
| 0–2 | `gyro_bias_x/y/z` | `StateEstimationData.gyroBias` (rad/s) |
| 3–5 | `accel_bias_x/y/z` | `StateEstimationData.accelBias` (m/s²) |

**Port 5 — Uncertainty (indices 0–7)**

| idx | signal | struct field |
|---|---|---|
| 0–2 | `pos_std_N/E/D` | `StateEstimationData.positionStd` (m) |
| 3–5 | `vel_std_N/E/D` | `StateEstimationData.velocityStd` (m/s) |
| 6 | `heading_std` | `StateEstimationData.headingStd` (rad) |
| 7 | `tilt_std` | `StateEstimationData.tiltStd` (rad) |

**Port 6 — Health (indices 0–7)**

| idx | signal | struct field |
|---|---|---|
| 0 | `att_valid` | `StateEstimationData.attitudeValid` (0 or 1) |
| 1 | `pos_valid` | `StateEstimationData.positionValid` |
| 2 | `vel_valid` | `StateEstimationData.velocityValid` |
| 3 | `fault_flags` | `StateEstimationData.faultFlags` |
| 4 | `selected_instance` | `StateEstimationData.selectedInstance` (0–2) |
| 5–7 | `health_inst0/1/2` | `StateEstimationData.instanceHealthy[0–2]` |


## 4. EKF Parameters

Parameters are defined in `EkfConfig.h` and applied at the orchestrator level, overriding EKFcore defaults. This list is filtered to the Dropper sensor set.

### 4.1 IMU Parameters

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `predict_us` | 5000 | µs | EKF prediction interval (~200 Hz) | System design |
| `gyro_noise` | 1.5e-2 | rad/s | Gyro measurement noise | IMU datasheet (noise density × √BW) |
| `accel_noise` | 3.5e-1 | m/s² | Accel measurement noise | IMU datasheet |
| `gyro_bias_noise` | 1.0e-3 | rad/s² | Gyro bias random walk | IMU datasheet |
| `accel_bias_noise` | 3.0e-3 | m/s³ | Accel bias random walk | IMU datasheet |

### 4.2 GNSS Parameters

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `gps_vel_noise` | 0.3 | m/s | Min GPS velocity observation noise | GPS datasheet / tuning |
| `gps_pos_noise` | 0.5 | m | Min GPS position observation noise | GPS datasheet / tuning |
| `gps_pos_gate` | 5.0 | STD | Position innovation gate | Tuning |
| `gps_vel_gate` | 5.0 | STD | Velocity innovation gate | Tuning |
| `gps_check_mask` | 1045 | bitmask | GPS quality check enables | PX4 default |
| `gps_req_eph` | 5.0 | m | Max eph for GPS aiding | Mission requirement |
| `gps_req_epv` | 8.0 | m | Max epv for GPS aiding | Mission requirement |
| `gps_req_sacc` | 1.0 | m/s | Max speed accuracy | Mission requirement |
| `gps_req_nsats` | 6 | — | Min satellites | Mission requirement |
| `gps_req_pdop` | 2.0 | — | Max PDOP | Mission requirement |
| `gps_req_fix` | 3 | — | Min fix type (3 = 3D) | Mission requirement |

### 4.3 Magnetometer Parameters

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `mag_noise` | 5.0e-2 | Gauss | Mag measurement noise | Mag datasheet |
| `mag_declination_deg` | 0.0 | deg | Magnetic declination (0 = auto WMM) | Launch site |
| `mag_gate` | 3.0 | STD | Mag innovation gate | Tuning |
| `mag_fusion_type` | 0 | enum | 0=auto, 1=heading, 5=none, 6=init only | GNC decision |
| `mag_decl_handling` | 3 | bitmask | bit0: use geo decl, bit1: save geo decl | GNC decision |
| `mag_delay_ms` | 0.0 | ms | Mag measurement delay relative to IMU | System measurement |

### 4.4 Range Finder (Lidar) Parameters

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `rng_noise` | 0.1 | m | Range finder noise | Lidar datasheet |
| `rng_gate` | 5.0 | STD | Range innovation gate | Tuning |
| `rng_max_height` | 5.0 | m | Max AGL for range fusion | GNC decision |
| `rng_max_velocity` | 1.0 | m/s | Max ground speed for range fusion | GNC decision |
| `rng_min` | 0.1 | m | Minimum valid range reading | Lidar datasheet |
| `rng_delay_ms` | 5.0 | ms | Range measurement delay relative to IMU | System measurement |

### 4.5 Height Reference

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `height_ref` | 1 | enum | Height reference: 0=baro, **1=GNSS**, 2=range, 3=EV | GNC decision (no baro) |

### 4.6 Gravity Fusion

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `gravity_noise` | 1.0 | m/s² | Gravity vector fusion noise | Tuning |

### 4.7 Barometer

| Parameter | Default | Unit | Description | Source |
|---|---|---|---|---|
| `baro_enabled` | **false** | bool | Barometer fusion enable | **No baro on Dropper** |

---

