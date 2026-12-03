# Model erh:viam-unitree:g1-lidar-imu

Movement sensor for the IMU inside the G1's head lidar (Livox Mid-360).

The G1 has another IMU in its torso. This one is inside the lidar, so it moves with the lidar whatever the head does. Use it when something needs to know how the lidar itself is tilted or turning, such as lidar SLAM.

It reports what the unit sends, angular velocity and linear acceleration. The Mid-360 does not compute an orientation and neither does this model, so `Orientation` is unimplemented. Standing still, the acceleration is gravity, about 9.81 m/s² along +z.

## Configuration

```json
{
  "lidar": "lidar"
}
```

| Attribute | Default | Notes |
|-----------|---------|-------|
| `lidar` | (required) | Name of the `g1-lidar` component. It must run with `"source": "livox"`, the default, since the IMU comes over the Livox SDK connection that component opens |
| `max_age_ms` | `500` | A read fails when the newest sample is older than this. The unit sends at 200 Hz |

The lidar component asks the unit to send IMU data each time it connects, so nothing has to be set on the Mid-360 itself.

## Frame

The readings are in the same frame as the lidar's point cloud. With the lidar's default mount correction for the G1's upside-down head mount, `(x, -y, -z)`, the IMU is turned the same way. Give this component a frame with the lidar as its parent and no rotation:

```json
"frame": { "parent": "lidar", "translation": { "x": 0, "y": 0, "z": 0 } }
```

The IMU sits a few centimetres from the origin of the point cloud inside the unit. That offset is not applied here.

## Data

| Method | Source | Notes |
|--------|--------|-------|
| AngularVelocity | gyro | deg/s |
| LinearAcceleration | accelerometer | m/s², includes gravity |
| Readings.sample_age_ms | | How long ago the newest sample arrived |
| Orientation, Position, LinearVelocity, CompassHeading | — | Unimplemented |

Each read returns the newest sample. Samples between two reads are not kept.
