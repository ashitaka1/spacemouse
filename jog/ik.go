package jog

import (
	"errors"
	"fmt"
	"math"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"gonum.org/v1/gonum/num/quat"
)

const (
	ikMaxIterations = 6
	// The goal moves by as little as a few micrometers in one step of a slow
	// jog, so the solve has to resolve much less than that.
	ikPosTolMM   = 1e-4
	ikRotTolRads = 1e-7
	// Length that the solve treats as equivalent to one radian, so that one
	// damping factor suits both the position and the rotation error.
	ikLengthScaleMM = 300.0
	// Damping of the least-squares steps, in the scaled units. It bounds the
	// joint motion that a step asks for near a singularity.
	ikLambda = 0.05
	// Share of the error that a solve must remove to count as progress when it
	// does not converge.
	ikMinProgress = 0.5
	// Largest change of any joint that one solve may ask for. A larger change
	// means that the solution lies on another branch of the arm's kinematics.
	ikMaxJointStepRads = 0.3
	// A solve may not move a joint into this margin of its limit, because the
	// arm's client ends a streamed move at the first point outside a limit.
	ikJointLimitMarginRads = 0.01
)

var errIKJump = errors.New("solution jumps away from the seed")

// solveNear returns joint positions near seed whose forward kinematics are, or
// approach, the goal pose, which is in the model's own frame. It iterates
// damped least-squares steps on the model's numerical Jacobian, so the
// solution stays on the seed's branch of the kinematics.
//
// Near a singularity the damping keeps the steps small, and the solve may stop
// short of the goal. solveNear then returns the positions it reached, as long
// as they are at least ikMinProgress of the way there: the arm moves in the
// commanded direction, slower than commanded. It returns an error when the
// solve makes less progress than that, moves a joint by more than
// ikMaxJointStepRads, or moves a joint further outside its limits.
func solveNear(model referenceframe.Model, seed []referenceframe.Input, goal spatialmath.Pose) ([]referenceframe.Input, error) {
	q := append([]referenceframe.Input(nil), seed...)
	var initial float64
	for iter := 0; ; iter++ {
		pose, err := model.Transform(q)
		if err != nil {
			return nil, fmt.Errorf("forward kinematics: %w", err)
		}
		posErr := goal.Point().Sub(pose.Point())
		rotErr := rotationVector(pose.Orientation(), goal.Orientation())
		if posErr.Norm() <= ikPosTolMM && rotErr.Norm() <= ikRotTolRads {
			break
		}
		scaledPos := posErr.Mul(1 / ikLengthScaleMM)
		remaining := math.Hypot(scaledPos.Norm(), rotErr.Norm())
		if iter == 0 {
			initial = remaining
		}
		if iter == ikMaxIterations {
			if remaining <= (1-ikMinProgress)*initial {
				break
			}
			return nil, fmt.Errorf("no solution: %.4f mm and %.6f rad from the goal", posErr.Norm(), rotErr.Norm())
		}

		J, err := jacobianAt(model, q)
		if err != nil {
			return nil, err
		}
		_, cols := J.Dims()
		for row := 0; row < 3; row++ {
			for col := 0; col < cols; col++ {
				J.Set(row, col, J.At(row, col)/ikLengthScaleMM)
			}
		}
		dq, err := solveDLS(J, []float64{scaledPos.X, scaledPos.Y, scaledPos.Z, rotErr.X, rotErr.Y, rotErr.Z}, ikLambda)
		if err != nil {
			return nil, err
		}
		for i := range q {
			q[i] += dq[i]
			if math.Abs(q[i]-seed[i]) > ikMaxJointStepRads {
				return nil, errIKJump
			}
		}
	}

	for i, limit := range model.DoF() {
		lo, hi := limit.Min+ikJointLimitMarginRads, limit.Max-ikJointLimitMarginRads
		if (q[i] < lo && q[i] < seed[i]) || (q[i] > hi && q[i] > seed[i]) {
			return nil, fmt.Errorf("joint %d would pass its limit", i)
		}
	}
	return q, nil
}

// rotationVector returns the rotation that takes from to to, as an axis scaled
// by the angle in radians. It stays accurate for the rotations of well under a
// microradian that one step of a slow jog asks for, which an arccosine of the
// quaternion's real part does not resolve.
func rotationVector(from, to spatialmath.Orientation) r3.Vector {
	q := spatialmath.QuatBetween(from, to)
	if q.Real < 0 {
		q = quat.Scale(-1, q)
	}
	v := r3.Vector{X: q.Imag, Y: q.Jmag, Z: q.Kmag}
	sin := v.Norm()
	if sin < 1e-12 {
		return v.Mul(2)
	}
	return v.Mul(2 * math.Atan2(sin, q.Real) / sin)
}
