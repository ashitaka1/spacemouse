package jog

import (
	"math"
	"math/rand"
	"testing"

	"go.viam.com/test"
)

const (
	testVelMax = 30 * math.Pi / 180
	testAccMax = 60 * math.Pi / 180
	testStep   = 0.01
)

var (
	noLower = []float64{math.Inf(-1), math.Inf(-1)}
	noUpper = []float64{math.Inf(1), math.Inf(1)}
)

// followerState is the joints' positions, velocities and accelerations after a step.
type followerState struct{ pos, vel, acc []float64 }

func stateOf(f *jointFollower) followerState {
	return followerState{
		pos: append([]float64(nil), f.pos...),
		vel: append([]float64(nil), f.vel...),
		acc: append([]float64(nil), f.acc...),
	}
}

func runFollower(f *jointFollower, steps int, want func(step int) []float64) []followerState {
	out := []followerState{stateOf(f)}
	for k := 0; k < steps; k++ {
		f.step(want(k), testStep)
		out = append(out, stateOf(f))
	}
	return out
}

func constant(want ...float64) func(int) []float64 {
	return func(int) []float64 { return want }
}

func assertWithinLimits(t *testing.T, states []followerState, velMax, accMax float64) {
	t.Helper()
	for k, s := range states {
		for i := range s.pos {
			if math.Abs(s.vel[i]) > velMax*(1+1e-9) {
				t.Fatalf("step %d joint %d: velocity %v exceeds the cap %v", k, i, s.vel[i], velMax)
			}
			if math.Abs(s.acc[i]) > accMax*(1+1e-9) {
				t.Fatalf("step %d joint %d: acceleration %v exceeds the cap %v", k, i, s.acc[i], accMax)
			}
		}
	}
}

func TestFollower_StaysWithinLimits(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	jumps := make([][]float64, 40)
	for i := range jumps {
		jumps[i] = []float64{rng.Float64()*20 - 10, rng.Float64()*20 - 10}
	}
	wants := map[string]func(int) []float64{
		"far over the cap":     constant(50*testVelMax, -3*testVelMax),
		"just under the cap":   constant(0.99*testVelMax, 0.5*testVelMax),
		"fast sine":            func(k int) []float64 { s := math.Sin(8 * float64(k) * testStep); return []float64{2 * s, -s} },
		"random jumps":         func(k int) []float64 { return jumps[(k/7)%len(jumps)] },
		"reversal at the cap":  func(k int) []float64 { return map[bool][]float64{true: {9, 9}, false: {-9, -9}}[k%300 < 150] },
		"alternate every step": func(k int) []float64 { return map[bool][]float64{true: {9, 0}, false: {0, -9}}[k%2 == 0] },
	}
	for name, want := range wants {
		t.Run(name, func(t *testing.T) {
			f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
			assertWithinLimits(t, runFollower(f, 1000, want), testVelMax, testAccMax)
		})
	}
}

func TestFollower_PointsDescribeOneContinuousMotion(t *testing.T) {
	f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
	states := runFollower(f, 600, func(k int) []float64 {
		s := math.Sin(3 * float64(k) * testStep)
		return []float64{s, 0.3 - s}
	})
	h := testStep
	for k := 1; k < len(states); k++ {
		a, b := states[k-1], states[k]
		for i := range a.pos {
			// Acceleration that varies linearly across the step.
			test.That(t, b.vel[i], test.ShouldAlmostEqual, a.vel[i]+(a.acc[i]+b.acc[i])/2*h, 1e-12)
			test.That(t, b.pos[i], test.ShouldAlmostEqual, a.pos[i]+a.vel[i]*h+(2*a.acc[i]+b.acc[i])/6*h*h, 1e-12)
		}
	}
}

func TestFollower_ReachesTheWantedVelocityAndHoldsIt(t *testing.T) {
	want := []float64{0.5 * testVelMax, -0.2 * testVelMax}
	f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
	states := runFollower(f, 200, constant(want...))
	for _, s := range states[100:] {
		for i := range want {
			test.That(t, s.vel[i], test.ShouldAlmostEqual, want[i], 1e-6)
			test.That(t, s.acc[i], test.ShouldAlmostEqual, 0, 1e-4)
		}
	}
}

func TestFollower_KeepsTheJointsInProportion(t *testing.T) {
	// The second joint wants a third of the first's velocity, which is far
	// over the cap. While the joints speed up, run at the cap and brake, the
	// second joint has to stay at a third of the first.
	f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
	states := runFollower(f, 150, constant(6*testVelMax, 2*testVelMax))
	test.That(t, f.vel[0], test.ShouldAlmostEqual, followerVelHeadroom*testVelMax, 1e-6)
	states = append(states, runFollower(f, 150, constant(0, 0))...)
	for k, s := range states {
		if math.Abs(s.pos[1]-s.pos[0]/3) > 1e-9 {
			t.Fatalf("step %d: positions %v are out of proportion", k, s.pos)
		}
	}
	test.That(t, f.atRest(), test.ShouldBeTrue)
}

func TestFollower_BrakesToRestWithoutReversing(t *testing.T) {
	f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
	runFollower(f, 200, constant(testVelMax, -testVelMax))
	from, speed := f.pos[0], f.vel[0]

	states := runFollower(f, 200, constant(0, 0))
	assertWithinLimits(t, states, testVelMax, testAccMax)
	for k, s := range states {
		if s.vel[0] < -1e-9 || s.vel[1] > 1e-9 {
			t.Fatalf("step %d: a joint reverses: %v", k, s.vel)
		}
	}
	test.That(t, f.atRest(), test.ShouldBeTrue)
	shortest := speed * speed / (2 * testAccMax)
	test.That(t, f.pos[0]-from, test.ShouldBeBetween, shortest, 1.35*shortest)
}

func TestFollower_StopsBeforeAPositionBound(t *testing.T) {
	lower, upper := []float64{-0.3, -10}, []float64{0.2, 10}
	for _, dir := range []float64{1, -1} {
		f := newJointFollower([]float64{0, 0}, lower, upper, testVelMax, testAccMax)
		states := runFollower(f, 600, constant(dir*5, dir*5))
		assertWithinLimits(t, states, testVelMax, testAccMax)
		// The planner sets the bounds 0.01 rad inside the joint limits, so a
		// bound may be passed by rounding but not by a visible amount.
		const slack = 1e-4
		for k, s := range states {
			if s.pos[0] > upper[0]+slack || s.pos[0] < lower[0]-slack {
				t.Fatalf("direction %v step %d: joint 0 passes its bound at %v", dir, k, s.pos[0])
			}
		}
		bound := map[bool]float64{true: upper[0], false: lower[0]}[dir > 0]
		test.That(t, f.pos[0], test.ShouldAlmostEqual, bound, 0.005)
		test.That(t, f.vel[0], test.ShouldAlmostEqual, 0, 0.005)
		// The joints stay in proportion, so the second joint stops as well.
		test.That(t, f.pos[1], test.ShouldAlmostEqual, f.pos[0], 1e-9)
	}
}

func TestFollower_StopsBeforeABoundWhileAnotherJointTakesTheAcceleration(t *testing.T) {
	// The second joint's wanted velocity flips sign every step, as a solve
	// next to a singularity can ask, and uses up the shared acceleration.
	lower, upper := []float64{-1, -10}, []float64{0.5, 10}
	for _, flip := range []float64{1, 10, 100} {
		f := newJointFollower([]float64{0, 0}, lower, upper, testVelMax, testAccMax)
		states := runFollower(f, 2000, func(k int) []float64 {
			return []float64{testVelMax, flip * testVelMax * float64(1-2*(k%2))}
		})
		assertWithinLimits(t, states, testVelMax, testAccMax)
		for k, s := range states {
			if s.pos[0] > upper[0]+1e-4 {
				t.Fatalf("flip %v step %d: joint 0 passes its bound at %v", flip, k, s.pos[0])
			}
		}
	}
}

func TestFollower_KeepsHeadroomUnderTheCaps(t *testing.T) {
	f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
	states := runFollower(f, 300, func(k int) []float64 {
		return map[bool][]float64{true: {9, -9}, false: {-9, 9}}[k%200 < 100]
	})
	assertWithinLimits(t, states, followerVelHeadroom*testVelMax, followerAccHeadroom*testAccMax)
}

func TestFollower_SettleEndsExactlyAtRest(t *testing.T) {
	f := newJointFollower([]float64{0, 0}, noLower, noUpper, testVelMax, testAccMax)
	runFollower(f, 50, constant(0.2, 0.1))
	runFollower(f, 100, constant(0, 0))
	test.That(t, f.atRest(), test.ShouldBeTrue)
	at := stateOf(f).pos
	f.settle()
	test.That(t, f.pos, test.ShouldResemble, at)
	test.That(t, f.vel, test.ShouldResemble, []float64{0, 0})
	test.That(t, f.acc, test.ShouldResemble, []float64{0, 0})
}
