package jog

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/input"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

// ur5e is the kinematics of a UR5e, with the geometry of its links, from the
// Universal Robots module.
func ur5e(t *testing.T) referenceframe.Model {
	t.Helper()
	m, err := referenceframe.ParseModelJSONFile("testdata/ur5e.json", "arm")
	test.That(t, err, test.ShouldBeNil)
	return m
}

func deg(angles ...float64) []referenceframe.Input {
	out := make([]referenceframe.Input, len(angles))
	for i, a := range angles {
		out[i] = a * math.Pi / 180
	}
	return out
}

var ur5eReady = deg(0, -90, 90, -90, -90, 0)

// wallAhead returns a frame system with the arm at the world origin and a box
// whose near face is gap millimeters beyond the arm's end along world -X, the
// way the arm reaches in the poses used here.
func wallAhead(t *testing.T, m referenceframe.Model, joints []referenceframe.Input, gap float64) (*referenceframe.FrameSystem, float64) {
	t.Helper()
	end := fk(t, m, joints).Point()
	face := end.X - gap
	box, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{X: face - 100, Y: end.Y, Z: end.Z}),
		r3.Vector{X: 200, Y: 600, Z: 600}, "wall",
	)
	test.That(t, err, test.ShouldBeNil)
	wall, err := referenceframe.NewStaticFrameWithGeometry("wall", spatialmath.NewZeroPose(), box)
	test.That(t, err, test.ShouldBeNil)

	fs := referenceframe.NewEmptyFrameSystem("test")
	test.That(t, fs.AddFrame(m, fs.World()), test.ShouldBeNil)
	test.That(t, fs.AddFrame(wall, fs.World()), test.ShouldBeNil)
	return fs, face
}

func ur5ePlanner(t *testing.T, m referenceframe.Model, joints []referenceframe.Input, transPerSec float64) *streamPlanner {
	t.Helper()
	p, err := newStreamPlanner(m, joints, fk(t, m, joints), testVelMax, testAccMax, transPerSec, testRotPerSec)
	test.That(t, err, test.ShouldBeNil)
	return p
}

// clearance returns the smallest distance in millimeters between the arm's
// geometries and the fixed geometries at the given joint positions.
func clearance(t *testing.T, c *collisionChecker, joints []referenceframe.Input) float64 {
	t.Helper()
	moving, err := c.geometries(c.moving, joints)
	test.That(t, err, test.ShouldBeNil)
	nearest := math.Inf(1)
	for _, g := range moving {
		for _, f := range c.fixed {
			d, err := g.geom.DistanceFrom(f.geom)
			test.That(t, err, test.ShouldBeNil)
			nearest = math.Min(nearest, d)
		}
	}
	return nearest
}

func TestCollision_PlannerBrakesToRestAheadOfABox(t *testing.T) {
	m := ur5e(t)
	fs, _ := wallAhead(t, m, ur5eReady, 150)
	checker, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", ur5eReady)
	test.That(t, err, test.ShouldBeNil)
	startClearance := clearance(t, checker, ur5eReady)
	test.That(t, startClearance, test.ShouldBeGreaterThan, 20)

	p := ur5ePlanner(t, m, ur5eReady, 250)
	p.checker = checker
	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{-1}, 300)...)
	assertTrajectory(t, points, testVelMax, testAccMax)

	test.That(t, p.held, test.ShouldNotBeNil)
	test.That(t, p.held.Error(), test.ShouldContainSubstring, "wall")
	test.That(t, p.atRest(), test.ShouldBeTrue)
	for k, pt := range points {
		if d := clearance(t, checker, pt.Positions); d < collisionBufferMM {
			t.Fatalf("point %d: the arm is %.2f mm from the wall", k, d)
		}
	}
	// The arm closes most of the gap before it stops.
	rest := clearance(t, checker, points[len(points)-1].Positions)
	test.That(t, rest, test.ShouldBeLessThan, 0.2*startClearance)

	// The arm still answers a deflection away from the wall.
	back := jogFor(p, [6]float64{1}, 100)
	test.That(t, p.held, test.ShouldBeNil)
	test.That(t, clearance(t, checker, back[len(back)-1].Positions), test.ShouldBeGreaterThan, rest+30)
}

func TestCollision_PlannerWithoutACheckerRunsIntoTheBox(t *testing.T) {
	m := ur5e(t)
	fs, _ := wallAhead(t, m, ur5eReady, 150)
	checker, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", ur5eReady)
	test.That(t, err, test.ShouldBeNil)

	p := ur5ePlanner(t, m, ur5eReady, 250)
	points := jogFor(p, [6]float64{-1}, 300)
	test.That(t, clearance(t, checker, points[len(points)-1].Positions), test.ShouldBeLessThan, 0)
}

func TestCollision_PlannerRefusesToFoldTheArmIntoItself(t *testing.T) {
	m := ur5e(t)
	fs := referenceframe.NewEmptyFrameSystem("test")
	test.That(t, fs.AddFrame(m, fs.World()), test.ShouldBeNil)
	low := deg(0, -60, 100, -130, -90, 0)
	checker, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", low)
	test.That(t, err, test.ShouldBeNil)

	// Pulling the arm's end in folds the wrist onto the upper arm.
	p := ur5ePlanner(t, m, low, 250)
	p.checker = checker
	points := jogFor(p, [6]float64{1}, 600)
	test.That(t, p.held, test.ShouldNotBeNil)
	test.That(t, p.held.Error(), test.ShouldContainSubstring, "upper_arm_link would collide with arm/arm:wrist_2_link")
	test.That(t, p.atRest(), test.ShouldBeTrue)

	// The checker exempts only the pairs that touch at the start, so it
	// accepts the rest position only if no other pair touches there.
	last := points[len(points)-1].Positions
	test.That(t, checker.check(last, last), test.ShouldBeNil)
}

func TestCollision_PairThatTouchesAtTheStartIsExempt(t *testing.T) {
	m := ur5e(t)
	fs, _ := wallAhead(t, m, ur5eReady, -20)
	checker, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", ur5eReady)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, clearance(t, checker, ur5eReady), test.ShouldBeLessThan, 0)

	p := ur5ePlanner(t, m, ur5eReady, 60)
	p.checker = checker
	jogFor(p, [6]float64{1}, 50)
	test.That(t, p.held, test.ShouldBeNil)
}

func TestCollision_ArmWithoutAFrameIsAnError(t *testing.T) {
	fs := referenceframe.NewEmptyFrameSystem("test")
	_, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", ur5eReady)
	test.That(t, err, test.ShouldNotBeNil)
}

// toolAndWall returns frame system parts for a ball mounted on the arm's end
// and a box whose near face is gap millimeters beyond the ball along world X.
func toolAndWall(t *testing.T, m referenceframe.Model, gap float64) []*referenceframe.FrameSystemPart {
	t.Helper()
	const radius = 30.0
	ball, err := spatialmath.NewSphere(spatialmath.NewZeroPose(), radius, "ball")
	test.That(t, err, test.ShouldBeNil)
	end := fk(t, m, sixJointHome).Point()
	box, err := spatialmath.NewBox(
		spatialmath.NewPoseFromPoint(r3.Vector{X: end.X + radius + gap + 100, Y: end.Y, Z: end.Z}),
		r3.Vector{X: 200, Y: 600, Z: 600}, "wall",
	)
	test.That(t, err, test.ShouldBeNil)
	return []*referenceframe.FrameSystemPart{
		{FrameConfig: referenceframe.NewLinkInFrame("arm", spatialmath.NewZeroPose(), "tool", ball)},
		{FrameConfig: referenceframe.NewLinkInFrame(referenceframe.World, spatialmath.NewZeroPose(), "wall", box)},
	}
}

func TestStreamed_HoldsTheToolClearOfAnObstacle(t *testing.T) {
	const gap = 60.0
	j, a, in := streamedJog(t, nil)
	a.extraParts = toolAndWall(t, j.kinematic, gap)
	startX := fk(t, j.kinematic, sixJointHome).Point().X

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	// Long enough to cover the gap twice over at the commanded speed.
	sleepFor(t, 1000)
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])
	farthest := 0.0
	for _, pt := range streams[0] {
		farthest = math.Max(farthest, fk(t, j.kinematic, pt.Positions).Point().X-startX)
	}
	test.That(t, farthest, test.ShouldBeLessThanOrEqualTo, gap-collisionBufferMM)
	test.That(t, farthest, test.ShouldBeGreaterThan, gap/2)
}

func TestStreamed_CollisionCheckOffRunsIntoTheObstacle(t *testing.T) {
	const gap = 60.0
	j, a, in := streamedJog(t, func(c *Config) {
		off := false
		c.StreamedCollisionCheck = &off
	})
	a.extraParts = toolAndWall(t, j.kinematic, gap)
	startX := fk(t, j.kinematic, sixJointHome).Point().X

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	sleepFor(t, 1000)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, _, _, _ := a.snapshot()
	last := streams[0][len(streams[0])-1]
	test.That(t, fk(t, j.kinematic, last.Positions).Point().X-startX, test.ShouldBeGreaterThan, gap)
}

func BenchmarkCollisionCheck(b *testing.B) {
	m, err := referenceframe.ParseModelJSONFile("testdata/ur5e.json", "arm")
	if err != nil {
		b.Fatal(err)
	}
	fs := referenceframe.NewEmptyFrameSystem("test")
	if err := fs.AddFrame(m, fs.World()); err != nil {
		b.Fatal(err)
	}
	for i, name := range []string{"table", "partition", "post"} {
		box, _ := spatialmath.NewBox(
			spatialmath.NewPoseFromPoint(r3.Vector{X: 900 + 300*float64(i), Z: -400}),
			r3.Vector{X: 200, Y: 600, Z: 600}, name,
		)
		frame, _ := referenceframe.NewStaticFrameWithGeometry(name, spatialmath.NewZeroPose(), box)
		if err := fs.AddFrame(frame, fs.World()); err != nil {
			b.Fatal(err)
		}
	}
	checker, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", ur5eReady)
	if err != nil {
		b.Fatal(err)
	}
	to := deg(1, -89, 91, -90, -90, 0)
	b.ResetTimer()
	for range b.N {
		if err := checker.check(ur5eReady, to); err != nil {
			b.Fatal(err)
		}
	}
}
