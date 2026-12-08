package jog

import "math"

const (
	// Share of the velocity cap that the follower aims for. The rest absorbs
	// rounding, because the arm rejects a point that is over its limit.
	followerVelHeadroom = 0.99
	// Share of the acceleration cap assumed when slowing a joint ahead of its
	// position bound. The rest is headroom for tracking that braking curve.
	followerBrakeFraction = 0.8
	// Share of the acceleration cap that the follower uses, for the same
	// reason as the velocity headroom.
	followerAccHeadroom = 0.98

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

func (f *jointFollower) clone() *jointFollower {
	c := *f
	c.pos = append([]float64(nil), f.pos...)
	c.vel = append([]float64(nil), f.vel...)
	c.acc = append([]float64(nil), f.acc...)
	return &c
}

// allowedSpeed returns the highest speed at which joint i may move in the
// direction of dir: the velocity cap, or less when the joint is close enough
// to its bound in that direction that it has to slow to stop on it.
func (f *jointFollower) allowedSpeed(i int, dir, h float64) float64 {
	room := f.upper[i] - f.pos[i]
	if dir < 0 {
		room = f.pos[i] - f.lower[i]
	}
	// The velocity takes two steps to change, so the braking curve is read
	// at the position the joint reaches by then.
	room -= math.Abs(f.vel[i]) * 2 * h
	brake := followerBrakeFraction * f.accMax
	return math.Min(followerVelHeadroom*f.velMax, math.Sqrt(2*brake*math.Max(0, room)))
}

// accelerationTo returns the acceleration at the end of the step that brings
// joint i to the velocity want with zero acceleration in two steps, without
// overshoot, given acceleration that varies linearly across a step.
func (f *jointFollower) accelerationTo(i int, want, h float64) float64 {
	return (want-f.vel[i])/h - f.acc[i]/2
}

// step advances every joint by h seconds toward the wanted joint velocities.
func (f *jointFollower) step(want []float64, h float64) {
	accCap := followerAccHeadroom * f.accMax

	// One factor for all joints keeps each within its allowed speed.
	scale := 1.0
	for i, w := range want {
		if w != 0 {
			scale = math.Min(scale, f.allowedSpeed(i, w, h)/math.Abs(w))
		}
	}
	accWant := make([]float64, len(want))
	accScale := 1.0
	for i, w := range want {
		accWant[i] = f.accelerationTo(i, scale*w, h)
		if a := math.Abs(accWant[i]); a > accCap {
			accScale = math.Min(accScale, accCap/a)
		}
	}

	for i := range f.pos {
		prevAcc := f.acc[i]
		acc := accScale * accWant[i]
		vel := f.vel[i] + (prevAcc+acc)/2*h
		// The shared factor can leave a joint with less braking than it needs
		// ahead of its bound, or with a velocity over the cap. Such a joint
		// brakes on its own, out of proportion with the others.
		if allowed := f.allowedSpeed(i, vel, h); math.Abs(vel) > allowed {
			acc = math.Max(-accCap, math.Min(accCap, f.accelerationTo(i, math.Copysign(allowed, vel), h)))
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
