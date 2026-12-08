package jog

import "math"

const (
	// Share of the velocity cap that the follower aims for. The rest absorbs
	// rounding, because the arm rejects a point that is over its limit.
	followerVelHeadroom = 0.99
	// Share of the acceleration cap assumed when slowing a joint ahead of its
	// position bound. The rest is headroom for tracking that braking curve.
	followerBrakeFraction = 0.8

	followerRestVelRads = 1e-4
	followerRestAccRads = 1e-2
)

// jointFollower moves the joints at a wanted velocity under a velocity cap and
// an acceleration cap, and produces the position, velocity and acceleration
// of one trajectory point for each step.
//
// The caps scale the whole joint velocity vector, and the whole change of it,
// by one factor. The joints therefore stay in proportion, and the arm's end
// stays on the path that the wanted velocities describe while it speeds up,
// slows down or runs at a cap.
//
// The acceleration varies linearly across a step, so a quintic spline through
// consecutive points reproduces the motion exactly. That integration scheme
// follows the joint chaser in RDK's teleop package
// (go.viam.com/rdk/services/motion/builtin/teleop/chaser.go).
type jointFollower struct {
	pos, vel, acc []float64
	velMax        float64
	accMax        float64
	// Position bounds that no joint may pass. A joint slows ahead of a bound
	// so that it can stop on it.
	lower, upper []float64
}

func newJointFollower(start, lower, upper []float64, velMax, accMax float64) *jointFollower {
	n := len(start)
	return &jointFollower{
		pos:    append([]float64(nil), start...),
		vel:    make([]float64, n),
		acc:    make([]float64, n),
		velMax: velMax,
		accMax: accMax,
		lower:  lower,
		upper:  upper,
	}
}

// step advances every joint by h seconds toward the wanted joint velocities.
func (f *jointFollower) step(want []float64, h float64) {
	// One factor for all joints keeps each within the velocity cap and within
	// the speed from which it can still stop before its bound.
	scale := 1.0
	brake := followerBrakeFraction * f.accMax
	for i, w := range want {
		if w == 0 {
			continue
		}
		room := f.upper[i] - f.pos[i]
		if w < 0 {
			room = f.pos[i] - f.lower[i]
		}
		// The velocity takes two steps to change, so the braking curve is read
		// at the position the joint reaches by then.
		room -= math.Abs(f.vel[i]) * 2 * h
		allowed := math.Min(followerVelHeadroom*f.velMax, math.Sqrt(2*brake*math.Max(0, room)))
		scale = math.Min(scale, allowed/math.Abs(w))
	}

	// With acceleration that varies linearly across a step, this acceleration
	// brings a joint to its wanted velocity with zero acceleration in two
	// steps, without overshoot.
	accWant := make([]float64, len(want))
	accScale := 1.0
	for i, w := range want {
		accWant[i] = (scale*w-f.vel[i])/h - f.acc[i]/2
		if a := math.Abs(accWant[i]); a > f.accMax {
			accScale = math.Min(accScale, f.accMax/a)
		}
	}

	for i := range f.pos {
		prevAcc := f.acc[i]
		acc := accScale * accWant[i]
		vel := f.vel[i] + (prevAcc+acc)/2*h
		if math.Abs(vel) > f.velMax {
			acc = math.Max(-f.accMax, math.Min(f.accMax, 2*(math.Copysign(f.velMax, vel)-f.vel[i])/h-prevAcc))
			vel = f.vel[i] + (prevAcc+acc)/2*h
		}
		f.pos[i] += f.vel[i]*h + (2*prevAcc+acc)/6*h*h
		f.vel[i] = vel
		f.acc[i] = acc
	}
}

func (f *jointFollower) atRest() bool {
	for i := range f.pos {
		if math.Abs(f.vel[i]) > followerRestVelRads || math.Abs(f.acc[i]) > followerRestAccRads {
			return false
		}
	}
	return true
}

// settle sets every joint's velocity and acceleration to zero. Call it only
// when atRest reports true, so that the change is negligibly small.
func (f *jointFollower) settle() {
	for i := range f.pos {
		f.vel[i] = 0
		f.acc[i] = 0
	}
}
