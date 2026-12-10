package jog

import (
	"fmt"
	"math"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

// gripperTip is a gripper frame 248 mm along the flange's z axis.
var gripperTip = spatialmath.NewPoseFromPoint(r3.Vector{Z: 248})

// The tool orientations that the pose tests run in: pointing straight down
// with two turns of the wrist, and tilted 30 degrees off vertical.
func toolOrientations() map[string]spatialmath.Orientation {
	down := &spatialmath.R4AA{Theta: math.Pi, RX: 1}
	turned := spatialmath.Compose(
		spatialmath.NewPoseFromOrientation(down),
		spatialmath.NewPoseFromOrientation(&spatialmath.R4AA{Theta: 2.4, RZ: 1}),
	).Orientation()
	tilted := spatialmath.Compose(
		spatialmath.NewPoseFromOrientation(&spatialmath.R4AA{Theta: math.Pi / 6, RX: 1, RY: 1}),
		spatialmath.NewPoseFromOrientation(turned),
	).Orientation()
	return map[string]spatialmath.Orientation{"down": down, "down, wrist turned": turned, "tilted": tilted}
}

func axisOf(o spatialmath.Orientation, local r3.Vector) r3.Vector {
	return o.RotationMatrix().Mul(local)
}

func TestApplyJog_EachAxisMovesInTheOperatorFrameAndRotatesAboutThePivot(t *testing.T) {
	right := map[operatorPosition]r3.Vector{operatorBehind: {Y: -1}, operatorFront: {Y: 1}}
	forward := map[operatorPosition]r3.Vector{operatorBehind: {X: 1}, operatorFront: {X: -1}}
	up := r3.Vector{Z: 1}
	const step = 2.0

	for _, position := range []operatorPosition{operatorBehind, operatorFront} {
		frames := newJogFrames(spatialmath.NewZeroPose(), position.inBase(), gripperTip)
		for name, toolOri := range toolOrientations() {
			pivot := spatialmath.NewPose(r3.Vector{X: 400, Y: 100, Z: 300}, toolOri)
			end := spatialmath.Compose(pivot, spatialmath.PoseInverse(gripperTip))
			toolZ := axisOf(toolOri, r3.Vector{Z: 1})
			for _, c := range []struct {
				axis     string
				d        poseDeltaStep
				shift    r3.Vector
				rotation r3.Vector // rotation vector in degrees, world frame
			}{
				{"x", poseDeltaStep{X: step}, right[position].Mul(step), r3.Vector{}},
				{"y", poseDeltaStep{Y: step}, forward[position].Mul(step), r3.Vector{}},
				{"z", poseDeltaStep{Z: step}, up.Mul(step), r3.Vector{}},
				// A forward tilt turns about the operator's left, a right tilt
				// about forward, and the twist about the tool's own z axis.
				{"rx", poseDeltaStep{RX: step}, r3.Vector{}, right[position].Mul(-step)},
				{"ry", poseDeltaStep{RY: step}, r3.Vector{}, forward[position].Mul(step)},
				{"rz", poseDeltaStep{RZ: step}, r3.Vector{}, toolZ.Mul(step)},
			} {
				t.Run(fmt.Sprintf("%s/%s/%s", position, name, c.axis), func(t *testing.T) {
					got := spatialmath.Compose(applyJog(end, frames, c.d), gripperTip)
					moved := got.Point().Sub(pivot.Point())
					test.That(t, moved.Sub(c.shift).Norm(), test.ShouldBeLessThan, 1e-9)
					turned := rotationVector(pivot.Orientation(), got.Orientation()).Mul(180 / math.Pi)
					test.That(t, turned.Sub(c.rotation).Norm(), test.ShouldBeLessThan, 1e-9)
				})
			}
		}
	}
}

func TestApplyJog_ForwardTiltSwingsTheFlangeForwardAroundTheTip(t *testing.T) {
	for _, position := range []operatorPosition{operatorBehind, operatorFront} {
		frames := newJogFrames(spatialmath.NewZeroPose(), position.inBase(), gripperTip)
		forward := frames.operator.RotationMatrix().Mul(r3.Vector{Y: 1})
		rightward := frames.operator.RotationMatrix().Mul(r3.Vector{X: 1})
		end := spatialmath.Compose(
			spatialmath.NewPose(r3.Vector{X: 400, Z: 50}, &spatialmath.R4AA{Theta: math.Pi, RX: 1}),
			spatialmath.PoseInverse(gripperTip),
		)

		tiltedForward := applyJog(end, frames, poseDeltaStep{RX: 10})
		test.That(t, tiltedForward.Point().Sub(end.Point()).Dot(forward), test.ShouldBeGreaterThan, 40)
		tiltedRight := applyJog(end, frames, poseDeltaStep{RY: 10})
		test.That(t, tiltedRight.Point().Sub(end.Point()).Dot(rightward), test.ShouldBeGreaterThan, 40)
	}
}

func TestApplyJog_WithoutAGripperPivotsAtTheArmsEnd(t *testing.T) {
	frames := newJogFrames(spatialmath.NewZeroPose(), operatorBehind.inBase(), nil)
	end := spatialmath.NewPose(r3.Vector{X: 400, Z: 300}, &spatialmath.R4AA{Theta: math.Pi, RX: 1})
	for _, d := range []poseDeltaStep{{RX: 5}, {RY: 5}, {RZ: 5}} {
		got := applyJog(end, frames, d)
		test.That(t, got.Point().Sub(end.Point()).Norm(), test.ShouldBeLessThan, 1e-9)
		test.That(t, rotationVector(end.Orientation(), got.Orientation()).Norm(), test.ShouldAlmostEqual, 5*math.Pi/180, 1e-9)
	}
}

func TestApplyJog_OperatorFrameTurnsWithTheBase(t *testing.T) {
	baseInWorld := spatialmath.NewPose(r3.Vector{X: 500}, &spatialmath.R4AA{Theta: math.Pi / 2, RZ: 1})
	frames := newJogFrames(baseInWorld, operatorBehind.inBase(), nil)
	end := spatialmath.NewPose(r3.Vector{X: 400, Z: 300}, &spatialmath.R4AA{Theta: math.Pi, RX: 1})
	// Forward is the base's +x, which is the world's +y.
	got := applyJog(end, frames, poseDeltaStep{Y: 3})
	test.That(t, got.Point().Sub(end.Point()).Sub(r3.Vector{Y: 3}).Norm(), test.ShouldBeLessThan, 1e-9)
}

func TestConfig_OperatorPosition(t *testing.T) {
	for _, value := range []string{"", "behind", "front"} {
		cfg := Config{ArmName: "arm", InputName: "sm", OperatorPosition: value}
		_, _, err := cfg.Validate("jog")
		test.That(t, err, test.ShouldBeNil)
	}
	cfg := Config{ArmName: "arm", InputName: "sm", OperatorPosition: "left"}
	_, _, err := cfg.Validate("jog")
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "operator_position")

	position, err := parseOperatorPosition("")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, position, test.ShouldEqual, operatorBehind)
}
