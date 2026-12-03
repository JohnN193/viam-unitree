package main

import (
	"context"
	"fmt"
	"math"
	"time"

	"github.com/golang/geo/r3"
	geo "github.com/kellydunn/golang-geo"

	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

var g1LidarIMUModel = resource.NewModel("erh", "viam-unitree", "g1-lidar-imu")

const (
	standardGravity         = 9.80665
	defaultLidarIMUMaxAgeMs = 500
)

// G1LidarIMUConfig configures the movement sensor for the IMU inside the
// Mid-360.
type G1LidarIMUConfig struct {
	// Lidar is the name of the g1-lidar component. It has to run in its
	// default "livox" mode, since the IMU comes over the same Livox SDK
	// connection the lidar component opens.
	Lidar string `json:"lidar"`

	// MaxAgeMs is how old the newest sample may be before a read fails
	// instead of returning it. Defaults to 500. The unit sends at 200 Hz, so
	// a sample older than this means the stream has stopped.
	MaxAgeMs int `json:"max_age_ms"`
}

func (c *G1LidarIMUConfig) Validate(path string) ([]string, []string, error) {
	if c.Lidar == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "lidar")
	}
	if c.MaxAgeMs < 0 {
		return nil, nil, fmt.Errorf("%s: max_age_ms cannot be negative", path)
	}
	return []string{c.Lidar}, nil, nil
}

func init() {
	resource.RegisterComponent(movementsensor.API, g1LidarIMUModel,
		resource.Registration[movementsensor.MovementSensor, *G1LidarIMUConfig]{
			Constructor: newG1LidarIMU,
		})
}

// g1LidarIMU reports the Mid-360's own IMU. It sits inside the lidar, so it
// moves with the lidar whatever the head does, which the IMU in the torso
// does not. It gives rates and acceleration only. The unit does not compute
// an orientation, and we do not make one up here.
type g1LidarIMU struct {
	resource.Named
	resource.AlwaysRebuild

	logger logging.Logger
	maxAge time.Duration
}

func newG1LidarIMU(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (movementsensor.MovementSensor, error) {
	cfg, err := resource.NativeConfig[*G1LidarIMUConfig](conf)
	if err != nil {
		return nil, err
	}
	// we only need the lidar to exist, since it is what starts the SDK
	if _, err := camera.FromDependencies(deps, cfg.Lidar); err != nil {
		return nil, fmt.Errorf("lidar %q: %w", cfg.Lidar, err)
	}
	if currentLivox() == nil {
		return nil, fmt.Errorf("lidar %q is not running in livox mode, so its IMU is not available", cfg.Lidar)
	}
	maxAgeMs := defaultLidarIMUMaxAgeMs
	if cfg.MaxAgeMs > 0 {
		maxAgeMs = cfg.MaxAgeMs
	}
	return &g1LidarIMU{
		Named:  conf.ResourceName().AsNamed(),
		logger: logger,
		maxAge: time.Duration(maxAgeMs) * time.Millisecond,
	}, nil
}

// latest returns the newest sample in the units the unit sends, rad/s and g.
func (s *g1LidarIMU) latest() (gyro, acc r3.Vector, age time.Duration, err error) {
	livox := currentLivox()
	if livox == nil {
		return r3.Vector{}, r3.Vector{}, 0, fmt.Errorf("the lidar is not running in livox mode")
	}
	gyro, acc, age, err = livox.LatestIMU()
	if err != nil {
		return r3.Vector{}, r3.Vector{}, 0, err
	}
	if age > s.maxAge {
		return r3.Vector{}, r3.Vector{}, age, fmt.Errorf("the newest IMU sample from the lidar is %s old", age)
	}
	return gyro, acc, age, nil
}

func (s *g1LidarIMU) AngularVelocity(ctx context.Context, extra map[string]interface{}) (spatialmath.AngularVelocity, error) {
	gyro, _, _, err := s.latest()
	if err != nil {
		return spatialmath.AngularVelocity{}, err
	}
	return radPerSecToAngularVelocity(gyro), nil
}

func (s *g1LidarIMU) LinearAcceleration(ctx context.Context, extra map[string]interface{}) (r3.Vector, error) {
	_, acc, _, err := s.latest()
	if err != nil {
		return r3.Vector{}, err
	}
	return acc.Mul(standardGravity), nil
}

// radPerSecToAngularVelocity converts to the degrees a second Viam uses.
func radPerSecToAngularVelocity(v r3.Vector) spatialmath.AngularVelocity {
	const toDeg = 180.0 / math.Pi
	return spatialmath.AngularVelocity{X: v.X * toDeg, Y: v.Y * toDeg, Z: v.Z * toDeg}
}

func (s *g1LidarIMU) Position(ctx context.Context, extra map[string]interface{}) (*geo.Point, float64, error) {
	return nil, 0, movementsensor.ErrMethodUnimplementedPosition
}

func (s *g1LidarIMU) LinearVelocity(ctx context.Context, extra map[string]interface{}) (r3.Vector, error) {
	return r3.Vector{}, movementsensor.ErrMethodUnimplementedLinearVelocity
}

func (s *g1LidarIMU) CompassHeading(ctx context.Context, extra map[string]interface{}) (float64, error) {
	return 0, movementsensor.ErrMethodUnimplementedCompassHeading
}

func (s *g1LidarIMU) Orientation(ctx context.Context, extra map[string]interface{}) (spatialmath.Orientation, error) {
	return nil, movementsensor.ErrMethodUnimplementedOrientation
}

func (s *g1LidarIMU) Properties(ctx context.Context, extra map[string]interface{}) (*movementsensor.Properties, error) {
	return &movementsensor.Properties{
		AngularVelocitySupported:    true,
		LinearAccelerationSupported: true,
	}, nil
}

func (s *g1LidarIMU) Accuracy(ctx context.Context, extra map[string]interface{}) (*movementsensor.Accuracy, error) {
	return movementsensor.UnimplementedOptionalAccuracies(), nil
}

func (s *g1LidarIMU) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	readings, err := movementsensor.DefaultAPIReadings(ctx, s, extra)
	if err != nil {
		return nil, err
	}
	if _, _, age, err := s.latest(); err == nil {
		readings["sample_age_ms"] = age.Milliseconds()
	}
	return readings, nil
}

func (s *g1LidarIMU) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

// Close has nothing to release. The lidar component owns the SDK.
func (s *g1LidarIMU) Close(ctx context.Context) error {
	return nil
}
