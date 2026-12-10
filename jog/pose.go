package jog

import (
	"fmt"
	"math"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/spatialmath"
)

// poseDeltaStep is one step of the commanded motion: a translation in mm along
// the operator frame's right, forward and up axes, and rotations in degrees as
// the input controller reports them. RX is a tilt of the cap toward forward, RY
// a tilt toward the right, and RZ a clockwise twist seen from above.
type poseDeltaStep struct {
	X, Y, Z    float64
	RX, RY, RZ float64
}

// operatorPosition is where the operator stands, relative to the arm, which
// faces its base frame's +x.
type operatorPosition string

const (
	// The operator stands behind the arm and looks the way it faces: forward
	// is the base's +x and right is its -y.
	operatorBehind operatorPosition = "behind"
	// The operator faces the arm across its work area: forward is the base's
	// -x and right is its +y.
	operatorFront operatorPosition = "front"

	defaultOperatorPosition = operatorBehind
)

func parseOperatorPosition(s string) (operatorPosition, error) {
	switch p := operatorPosition(s); p {
	case "":
		return defaultOperatorPosition, nil
	case operatorBehind, operatorFront:
		return p, nil
	default:
		return "", fmt.Errorf("operator_position must be %q or %q, not %q", operatorBehind, operatorFront, s)
	}
}

// inBase returns the orientation of the operator frame in the arm's base
// frame. The operator frame's x is the operator's right, y is forward, and z
// is the base's z.
func (p operatorPosition) inBase() spatialmath.Orientation {
	yaw := -math.Pi / 2
	if p == operatorFront {
		yaw = math.Pi / 2
	}
	return &spatialmath.R4AA{Theta: yaw, RZ: 1}
}

// jogFrames are the frames that a step of the commanded motion refers to.
type jogFrames struct {
	// The orientation of the operator frame in the world frame.
	operator spatialmath.Orientation
	// The pose of the pivot in the frame of the arm's end: the gripper's
	// frame, or the zero pose, which pivots at the arm's end.
	pivotInEnd spatialmath.Pose
}

func newJogFrames(baseInWorld spatialmath.Pose, operatorInBase spatialmath.Orientation, pivotInEnd spatialmath.Pose) jogFrames {
	if pivotInEnd == nil {
		pivotInEnd = spatialmath.NewZeroPose()
	}
	operator := spatialmath.Compose(
		spatialmath.NewPoseFromOrientation(baseInWorld.Orientation()),
		spatialmath.NewPoseFromOrientation(operatorInBase),
	).Orientation()
	return jogFrames{operator: operator, pivotInEnd: pivotInEnd}
}

// applyJog returns the pose of the arm's end, in the world frame, after one
// step of the commanded motion from end. The pivot translates along the
// operator frame's axes and turns by jogRotation, and the arm's end moves
// around it.
func applyJog(end spatialmath.Pose, f jogFrames, d poseDeltaStep) spatialmath.Pose {
	pivot := spatialmath.Compose(end, f.pivotInEnd)
	turn := spatialmath.NewPoseFromOrientation(spatialmath.R3ToR4(jogRotation(end, f, d)))
	orientation := spatialmath.Compose(turn, spatialmath.NewPoseFromOrientation(pivot.Orientation())).Orientation()
	shift := f.operator.RotationMatrix().Mul(r3.Vector{X: d.X, Y: d.Y, Z: d.Z})
	moved := spatialmath.NewPose(pivot.Point().Add(shift), orientation)
	return spatialmath.Compose(moved, spatialmath.PoseInverse(f.pivotInEnd))
}

// jogRotation returns the rotation of one step as a rotation vector in the
// world frame, in radians. The cap's tilts turn the tool about the operator
// frame's horizontal axes, the way the cap turns, and the cap's twist turns
// the tool about its own z axis.
func jogRotation(end spatialmath.Pose, f jogFrames, d poseDeltaStep) r3.Vector {
	// The input controller reports a forward tilt as positive RX, which is a
	// rotation about the operator's left, -x, and a right tilt as positive RY,
	// a rotation about forward, +y.
	tilt := f.operator.RotationMatrix().Mul(r3.Vector{X: -d.RX, Y: d.RY})
	toolZ := spatialmath.Compose(end, f.pivotInEnd).Orientation().RotationMatrix().Mul(r3.Vector{Z: 1})
	return tilt.Add(toolZ.Mul(d.RZ)).Mul(math.Pi / 180)
}

func poseDiffExceeds(a, b spatialmath.Pose, posMM, rotDeg float64) bool {
	if a.Point().Sub(b.Point()).Norm() > posMM {
		return true
	}
	angleDeg := math.Abs(spatialmath.OrientationBetween(a.Orientation(), b.Orientation()).AxisAngles().Theta) * 180 / math.Pi
	return angleDeg > rotDeg
}
