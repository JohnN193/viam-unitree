package main

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"
)

// The cloud is published turned half way round x when the lidar hangs upside
// down. The IMU has to be turned the same way, so gravity that the unit feels
// along its own -z comes out along +z, the way it would for a lidar the right
// way up.
func TestMountCorrected(t *testing.T) {
	inUnit := r3.Vector{X: 0.1, Y: 0.2, Z: -1}
	near(t, "inverted", mountCorrected(inUnit, true), r3.Vector{X: 0.1, Y: -0.2, Z: 1})
	near(t, "not inverted", mountCorrected(inUnit, false), inUnit)

	// a half turn about x is a rotation, so it must not change the length
	if got, want := mountCorrected(inUnit, true).Norm(), inUnit.Norm(); math.Abs(got-want) > 1e-12 {
		t.Fatalf("length changed from %v to %v", want, got)
	}
}

func TestRadPerSecToAngularVelocity(t *testing.T) {
	av := radPerSecToAngularVelocity(r3.Vector{X: math.Pi, Y: -math.Pi / 2, Z: 0})
	near(t, "deg/s", r3.Vector{X: av.X, Y: av.Y, Z: av.Z}, r3.Vector{X: 180, Y: -90, Z: 0})
}

func TestG1LidarIMUConfigValidate(t *testing.T) {
	if _, _, err := (&G1LidarIMUConfig{}).Validate("components.0"); err == nil {
		t.Fatal("a config with no lidar passed")
	}
	if _, _, err := (&G1LidarIMUConfig{Lidar: "lidar", MaxAgeMs: -1}).Validate("components.0"); err == nil {
		t.Fatal("a negative max_age_ms passed")
	}
	deps, _, err := (&G1LidarIMUConfig{Lidar: "lidar"}).Validate("components.0")
	if err != nil {
		t.Fatal(err)
	}
	if len(deps) != 1 || deps[0] != "lidar" {
		t.Fatalf("depends on %v, want the lidar", deps)
	}
}
