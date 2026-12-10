package jog

import (
	"context"
	"errors"
	"math"
	"math/rand"
	"sync"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/input"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/testutils/inject"
	injectmotion "go.viam.com/rdk/testutils/inject/motion"
	"go.viam.com/test"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/status"
)

// A pose clear of the model's singularities, with room to move on every axis.
var sixJointHome = []referenceframe.Input{0.3, -1.0, 1.5, -0.6, 1.2, 0.4}

// sixJointModel is a six-revolute-joint arm with link lengths close to those
// of a UR5e.
func sixJointModel(t *testing.T) referenceframe.Model {
	t.Helper()
	limit := referenceframe.Limit{Min: -2 * math.Pi, Max: 2 * math.Pi}
	var frames []referenceframe.Frame
	for i, part := range []struct {
		axis spatialmath.R4AA
		link r3.Vector
	}{
		{spatialmath.R4AA{RZ: 1}, r3.Vector{Z: 162.5}},
		{spatialmath.R4AA{RY: 1}, r3.Vector{X: 425}},
		{spatialmath.R4AA{RY: 1}, r3.Vector{X: 392.2}},
		{spatialmath.R4AA{RY: 1}, r3.Vector{Y: 133.3}},
		{spatialmath.R4AA{RZ: 1}, r3.Vector{Z: -99.7}},
		{spatialmath.R4AA{RY: 1}, r3.Vector{Y: 99.6}},
	} {
		name := string(rune('a' + i))
		joint, err := referenceframe.NewRotationalFrame("j"+name, part.axis, limit)
		test.That(t, err, test.ShouldBeNil)
		link, err := referenceframe.NewStaticFrame("l"+name, spatialmath.NewPoseFromPoint(part.link))
		test.That(t, err, test.ShouldBeNil)
		frames = append(frames, joint, link)
	}
	m, err := referenceframe.NewSerialModel("six", frames)
	test.That(t, err, test.ShouldBeNil)
	return m
}

func fk(t *testing.T, m referenceframe.Model, q []referenceframe.Input) spatialmath.Pose {
	t.Helper()
	pose, err := m.Transform(q)
	test.That(t, err, test.ShouldBeNil)
	return pose
}

func TestSolveNear_FindsNearbyGoal(t *testing.T) {
	m := sixJointModel(t)
	start := fk(t, m, sixJointHome)
	goal := applyJog(start, newJogFrames(spatialmath.NewZeroPose(), baseAlignedOperator, nil),
		poseDeltaStep{X: 2, Y: -1.5, Z: 1, RX: 0.3, RZ: -0.2})

	q, err := solveNear(m, sixJointHome, goal)
	test.That(t, err, test.ShouldBeNil)
	reached := fk(t, m, q)
	test.That(t, reached.Point().Sub(goal.Point()).Norm(), test.ShouldBeLessThan, ikPosTolMM)
	test.That(t, rotationVector(reached.Orientation(), goal.Orientation()).Norm(), test.ShouldBeLessThan, ikRotTolRads)
	for i := range q {
		test.That(t, math.Abs(q[i]-sixJointHome[i]), test.ShouldBeLessThan, 0.02)
	}
}

func TestSolveNear_RejectsGoalThatJumpsJoints(t *testing.T) {
	m := sixJointModel(t)
	goal := applyJog(fk(t, m, sixJointHome), newJogFrames(spatialmath.NewZeroPose(), baseAlignedOperator, nil), poseDeltaStep{X: 150})
	_, err := solveNear(m, sixJointHome, goal)
	test.That(t, err, test.ShouldNotBeNil)
}

func TestSolveNear_RejectsGoalPastJointLimit(t *testing.T) {
	m := sixJointModel(t)
	seed := append([]referenceframe.Input(nil), sixJointHome...)
	seed[0] = 2*math.Pi - ikJointLimitMarginRads
	away := append([]referenceframe.Input(nil), seed...)
	away[0] += 0.005
	_, err := solveNear(m, seed, fk(t, m, away))
	test.That(t, err, test.ShouldNotBeNil)

	back := append([]referenceframe.Input(nil), seed...)
	back[0] -= 0.005
	_, err = solveNear(m, seed, fk(t, m, back))
	test.That(t, err, test.ShouldBeNil)
}

// baseAlignedOperator is an operator frame aligned with the arm's base frame,
// so that the tests of the streamed path can command motion along the base's
// axes.
var baseAlignedOperator = spatialmath.NewZeroOrientation()

const (
	testTransPerSec = 60.0
	testRotPerSec   = 15.0
)

func testPlanner(t *testing.T, m referenceframe.Model, baseInWorld spatialmath.Pose, transPerSec float64) *streamPlanner {
	t.Helper()
	endInWorld := spatialmath.Compose(baseInWorld, fk(t, m, sixJointHome))
	p, err := newStreamPlanner(m, sixJointHome, endInWorld, baseAlignedOperator, nil, testVelMax, testAccMax, transPerSec, testRotPerSec)
	test.That(t, err, test.ShouldBeNil)
	return p
}

// assertTrajectory fails when the points are not a trajectory that the arm
// accepts: evenly timed from zero, and within the joint caps at every point.
func assertTrajectory(t *testing.T, points []arm.TrajectoryPoint, velMax, accMax float64) {
	t.Helper()
	for k, pt := range points {
		if pt.Time != time.Duration(k)*streamStep {
			t.Fatalf("point %d: time %v, want %v", k, pt.Time, time.Duration(k)*streamStep)
		}
		for i := range pt.Positions {
			if v := pt.Constraints.Velocities[i]; math.Abs(v) > velMax*(1+1e-9) {
				t.Fatalf("point %d joint %d: velocity %v exceeds the cap %v", k, i, v, velMax)
			}
			if a := pt.Constraints.Accelerations[i]; math.Abs(a) > accMax*(1+1e-9) {
				t.Fatalf("point %d joint %d: acceleration %v exceeds the cap %v", k, i, a, accMax)
			}
			if k > 0 {
				if d := math.Abs(pt.Positions[i] - points[k-1].Positions[i]); d > velMax*streamStep.Seconds()*1.001 {
					t.Fatalf("point %d joint %d: moves %v rad in one step, faster than the cap", k, i, d)
				}
			}
		}
	}
}

func assertEndsAtRest(t *testing.T, points []arm.TrajectoryPoint) {
	t.Helper()
	last, before := points[len(points)-1], points[len(points)-2]
	zero := make([]float64, len(last.Positions))
	test.That(t, last.Constraints.Velocities, test.ShouldResemble, zero)
	test.That(t, last.Constraints.Accelerations, test.ShouldResemble, zero)
	test.That(t, last.Positions, test.ShouldResemble, before.Positions)
}

// tcpSpeeds returns the translation speed in mm/s and the rotation speed in
// deg/s of the arm's end between consecutive points.
func tcpSpeeds(t *testing.T, m referenceframe.Model, points []arm.TrajectoryPoint) (trans, rot []float64) {
	t.Helper()
	h := streamStep.Seconds()
	prev := fk(t, m, points[0].Positions)
	for _, pt := range points[1:] {
		pose := fk(t, m, pt.Positions)
		trans = append(trans, pose.Point().Sub(prev.Point()).Norm()/h)
		rot = append(rot, rotationVector(prev.Orientation(), pose.Orientation()).Norm()*180/math.Pi/h)
		prev = pose
	}
	return trans, rot
}

func maxOf(xs []float64) float64 {
	m := 0.0
	for _, x := range xs {
		m = math.Max(m, x)
	}
	return m
}

func jogFor(p *streamPlanner, vel [6]float64, steps int) []arm.TrajectoryPoint {
	var points []arm.TrajectoryPoint
	for k := 0; k < steps; k++ {
		points = append(points, p.step(vel, true))
	}
	return points
}

func brakeToRest(t *testing.T, p *streamPlanner) []arm.TrajectoryPoint {
	t.Helper()
	var points []arm.TrajectoryPoint
	for k := 0; !p.atRest(); k++ {
		if k > 300 {
			t.Fatal("the trajectory did not come to rest within 3 s of the input going idle")
		}
		points = append(points, p.step([6]float64{}, false))
	}
	return append(points, p.finalPoint())
}

func TestPlanner_FirstPointIsTheSeedAtRest(t *testing.T) {
	p := testPlanner(t, sixJointModel(t), spatialmath.NewZeroPose(), testTransPerSec)
	first := p.point()
	test.That(t, first.Time, test.ShouldEqual, time.Duration(0))
	test.That(t, first.Positions, test.ShouldResemble, sixJointHome)
	test.That(t, first.Constraints.Velocities, test.ShouldResemble, make([]float64, 6))
	test.That(t, first.Constraints.Accelerations, test.ShouldResemble, make([]float64, 6))
}

func TestPlanner_JogsInAStraightLineAtTheConfiguredSpeed(t *testing.T) {
	m := sixJointModel(t)
	p := testPlanner(t, m, spatialmath.NewZeroPose(), testTransPerSec)
	start := fk(t, m, sixJointHome).Point()

	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{1}, 150)...)
	points = append(points, brakeToRest(t, p)...)
	assertTrajectory(t, points, testVelMax, testAccMax)
	assertEndsAtRest(t, points)

	trans, rot := tcpSpeeds(t, m, points)
	test.That(t, maxOf(trans), test.ShouldBeLessThanOrEqualTo, testTransPerSec*1.005)
	test.That(t, trans[140], test.ShouldAlmostEqual, testTransPerSec, 0.005*testTransPerSec)
	test.That(t, maxOf(rot), test.ShouldBeLessThan, 0.05)

	for k, pt := range points {
		moved := fk(t, m, pt.Positions).Point().Sub(start)
		if off := math.Hypot(moved.Y, moved.Z); off > 0.25 {
			t.Fatalf("point %d: the arm's end is %v mm off the commanded line", k, off)
		}
	}
	test.That(t, fk(t, m, points[len(points)-1].Positions).Point().X-start.X, test.ShouldBeGreaterThan, 80)
}

func TestPlanner_SpeedFollowsDeflection(t *testing.T) {
	m := sixJointModel(t)
	for _, deflection := range []float64{0.5, 0.06, 0.01} {
		p := testPlanner(t, m, spatialmath.NewZeroPose(), testTransPerSec)
		points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{0, 0, deflection}, 100)...)
		trans, _ := tcpSpeeds(t, m, points)
		want := deflection * testTransPerSec
		test.That(t, trans[len(trans)-1], test.ShouldAlmostEqual, want, 0.01*want)
	}
}

func TestPlanner_RotatesAboutTheToolAtTheConfiguredSpeed(t *testing.T) {
	m := sixJointModel(t)
	p := testPlanner(t, m, spatialmath.NewZeroPose(), testTransPerSec)
	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{0, 0, 0, 0, 0, 1}, 150)...)
	points = append(points, brakeToRest(t, p)...)
	assertTrajectory(t, points, testVelMax, testAccMax)
	trans, rot := tcpSpeeds(t, m, points)
	test.That(t, maxOf(rot), test.ShouldBeLessThanOrEqualTo, testRotPerSec*1.005)
	test.That(t, rot[140], test.ShouldAlmostEqual, testRotPerSec, 0.005*testRotPerSec)
	test.That(t, maxOf(trans), test.ShouldBeLessThan, 1.0)
}

func TestPlanner_DeflectionOnSeveralAxesStaysUnderTheSpeedCaps(t *testing.T) {
	m := sixJointModel(t)
	p := testPlanner(t, m, spatialmath.NewZeroPose(), testTransPerSec)
	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{1, 1, -1, 1, -1, 1}, 100)...)
	points = append(points, brakeToRest(t, p)...)
	assertTrajectory(t, points, testVelMax, testAccMax)
	trans, rot := tcpSpeeds(t, m, points)
	test.That(t, maxOf(trans), test.ShouldBeLessThanOrEqualTo, testTransPerSec*1.01)
	test.That(t, maxOf(rot), test.ShouldBeLessThanOrEqualTo, testRotPerSec*1.01)
	test.That(t, trans[90], test.ShouldBeGreaterThan, 0.95*testTransPerSec)
}

func TestPlanner_SlowsAlongTheLineWhenAJointCapBinds(t *testing.T) {
	m := sixJointModel(t)
	const commanded = 400.0
	p := testPlanner(t, m, spatialmath.NewZeroPose(), commanded)
	start := fk(t, m, sixJointHome).Point()

	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{0, 1}, 100)...)
	assertTrajectory(t, points, testVelMax, testAccMax)

	fastest := 0.0
	for _, v := range points[len(points)-1].Constraints.Velocities {
		fastest = math.Max(fastest, math.Abs(v))
	}
	test.That(t, fastest, test.ShouldAlmostEqual, followerVelHeadroom*testVelMax, 1e-6)
	trans, _ := tcpSpeeds(t, m, points)
	test.That(t, maxOf(trans), test.ShouldBeLessThan, 0.9*commanded)

	moved := fk(t, m, points[len(points)-1].Positions).Point().Sub(start)
	test.That(t, moved.Y, test.ShouldBeGreaterThan, 100)
	test.That(t, math.Hypot(moved.X, moved.Z), test.ShouldBeLessThan, 3.0)
}

func TestPlanner_JogsAlongTheBaseAxesWhenTheBaseIsRotated(t *testing.T) {
	m := sixJointModel(t)
	baseInWorld := spatialmath.NewPose(r3.Vector{X: 500, Y: -200}, &spatialmath.R4AA{Theta: math.Pi / 2, RZ: 1})
	p := testPlanner(t, m, baseInWorld, testTransPerSec)
	points := jogFor(p, [6]float64{1}, 100)

	moved := fk(t, m, points[len(points)-1].Positions).Point().Sub(fk(t, m, sixJointHome).Point())
	test.That(t, moved.X, test.ShouldBeGreaterThan, 40)
	test.That(t, math.Hypot(moved.Y, moved.Z), test.ShouldBeLessThan, 0.25)
}

func TestPlanner_BrakesToRestWhenTheMotionHasNoSolution(t *testing.T) {
	m := sixJointModel(t)
	p := testPlanner(t, m, spatialmath.NewZeroPose(), 150)
	// Straight up runs the arm out of reach.
	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{0, 0, 1}, 1500)...)
	assertTrajectory(t, points, testVelMax, testAccMax)
	test.That(t, p.held, test.ShouldNotBeNil)
	test.That(t, p.atRest(), test.ShouldBeTrue)
	top := fk(t, m, points[len(points)-1].Positions).Point()
	test.That(t, top.Z-fk(t, m, sixJointHome).Point().Z, test.ShouldBeGreaterThan, 100)

	// The arm still answers a deflection back the way it came. It is next to
	// a singularity there, so the joint caps keep it well under the commanded
	// speed at first.
	back := jogFor(p, [6]float64{0, 0, -1}, 100)
	assertTrajectory(t, append(points, back...), testVelMax, testAccMax)
	test.That(t, p.held, test.ShouldBeNil)
	test.That(t, top.Z-fk(t, m, back[len(back)-1].Positions).Point().Z, test.ShouldBeGreaterThan, 10)
}

func TestPlanner_ResumesFromABrakeWithoutReversing(t *testing.T) {
	m := sixJointModel(t)
	p := testPlanner(t, m, spatialmath.NewZeroPose(), testTransPerSec)
	points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{1}, 100)...)
	for k := 0; k < 5; k++ {
		points = append(points, p.step([6]float64{}, false))
	}
	points = append(points, jogFor(p, [6]float64{1}, 100)...)
	assertTrajectory(t, points, testVelMax, testAccMax)

	prevX := fk(t, m, points[0].Positions).Point().X
	for k, pt := range points[1:] {
		x := fk(t, m, pt.Positions).Point().X
		if x < prevX-1e-9 {
			t.Fatalf("point %d: the arm's end moves back from x=%v to x=%v", k+1, prevX, x)
		}
		prevX = x
	}
}

// streamArm is an arm that accepts streamed moves under the contract of the
// Universal Robots module: the first point of a stream is at time zero and at
// the arm's joint positions, and the arm faults when it has executed every
// point it holds while the stream is still open.
type streamArm struct {
	*inject.Arm

	mu      sync.Mutex
	joints  []referenceframe.Input
	streams [][]arm.TrajectoryPoint
	// When the arm started on the stream it is executing; zero when idle.
	started time.Time
	closed  int
	faults  []error
	stops   int
	failAt  int
	// The error of the fault at failAt; nil means a generic fault.
	failErr error
	// When set, the arm refuses the next stream with this error after its
	// first batch, without moving, as an arm does while another client's
	// move is running.
	refuseErr error
	// When set, the arm takes the next stream's points without moving and,
	// when the stream is closed, refuses it with this error, as an arm does
	// whose refusal arrives after a short stream has been closed.
	refuseAtClose error
	// When set, the arm runs the next stream as usual and, when the stream
	// is closed, ends it with this error, as an arm does that rejects the
	// stream after running it.
	failAtClose error
	// When set, another client's move holds the arm: on the next stream's
	// first batch the arm moves joint 0 by otherMoveRads, and it refuses the
	// stream with refuseErr after otherMoveRefuseAfter, or with refuseErr as
	// soon as the stream is cancelled when otherMoveRefuseAfter is zero.
	otherMoveRads        float64
	otherMoveRefuseAfter time.Duration
	// When set, the arm refuses the next stream with refuseErr this long
	// after the stream opens, without taking a batch, as an arm does that
	// refuses at the stream's Init message.
	refuseUnreadAfter time.Duration
	// When the arm last received Stop.
	stoppedAt time.Time
	// Share of real time at which the arm executes a trajectory.
	speed float64
	// The most trajectory time that the arm has held unexecuted.
	maxQueued time.Duration
	// When set, reading the joint positions fails.
	readErr error
	// Frame system parts beside the arm's own.
	extraParts []*referenceframe.FrameSystemPart
	onStream   chan struct{}
}

func newStreamArm(model referenceframe.Model) *streamArm {
	a := &streamArm{
		Arm:      inject.NewArm("arm"),
		joints:   append([]referenceframe.Input(nil), sixJointHome...),
		speed:    1,
		onStream: make(chan struct{}, 16),
	}
	a.KinematicsFunc = func(context.Context) (referenceframe.Model, error) { return model, nil }
	a.JointPositionsFunc = func(context.Context, map[string]interface{}) ([]referenceframe.Input, error) {
		a.mu.Lock()
		defer a.mu.Unlock()
		if a.readErr != nil {
			return nil, a.readErr
		}
		return a.jointsNow(), nil
	}
	a.StopFunc = func(context.Context, map[string]interface{}) error {
		a.mu.Lock()
		defer a.mu.Unlock()
		a.stops++
		a.stoppedAt = time.Now()
		return nil
	}
	a.MoveThroughJointPositionsStreamedFunc = a.runStream
	return a
}

// jointsNow returns the joint positions that the arm has reached. Hold mu.
func (a *streamArm) jointsNow() []referenceframe.Input {
	joints := a.joints
	if !a.started.IsZero() {
		executed := time.Duration(float64(time.Since(a.started)) * a.speed)
		for _, pt := range a.streams[len(a.streams)-1] {
			if pt.Time > executed {
				break
			}
			joints = pt.Positions
		}
	}
	return append([]referenceframe.Input(nil), joints...)
}

// endStream leaves the arm at the given joint positions with no stream.
func (a *streamArm) endStream(joints []referenceframe.Input) {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.joints = joints
	a.started = time.Time{}
}

func (a *streamArm) fault(err error) error {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.faults = append(a.faults, err)
	return err
}

func (a *streamArm) runStream(
	ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, _ map[string]interface{},
) (err error) {
	a.mu.Lock()
	a.streams = append(a.streams, nil)
	index := len(a.streams) - 1
	a.mu.Unlock()
	a.onStream <- struct{}{}

	a.mu.Lock()
	unread, refuseErr := a.refuseUnreadAfter, a.refuseErr
	if unread > 0 {
		a.refuseUnreadAfter, a.refuseErr = 0, nil
	}
	a.mu.Unlock()
	if unread > 0 {
		select {
		case <-time.After(unread):
			return refuseErr
		case <-ctx.Done():
			return ctx.Err()
		}
	}

	// However the stream ends, the arm stays where it has got to.
	defer func() {
		a.mu.Lock()
		reached := a.jointsNow()
		a.mu.Unlock()
		a.endStream(reached)
	}()

	var started time.Time
	var last arm.TrajectoryPoint
	for {
		var ranOut <-chan time.Time
		if !started.IsZero() {
			ranOut = time.After(time.Until(started.Add(time.Duration(float64(last.Time) / a.speed))))
		}
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-ranOut:
			return a.fault(errors.New("ran out of points while the stream was open"))
		case batch, ok := <-batches:
			if !ok {
				a.mu.Lock()
				refuseAtClose := a.refuseAtClose
				a.refuseAtClose = nil
				a.mu.Unlock()
				if refuseAtClose != nil {
					return refuseAtClose
				}
				// The arm finishes the points it holds before it reports the end.
				if !started.IsZero() {
					select {
					case <-ranOut:
					case <-ctx.Done():
						return ctx.Err()
					}
				}
				a.mu.Lock()
				failAtClose := a.failAtClose
				a.failAtClose = nil
				if failAtClose == nil {
					a.closed++
				}
				a.mu.Unlock()
				return failAtClose
			}
			a.mu.Lock()
			if a.otherMoveRads != 0 || a.otherMoveRefuseAfter != 0 {
				refuseErr := a.refuseErr
				a.refuseErr = nil
				a.joints = append([]referenceframe.Input(nil), a.joints...)
				a.joints[0] += a.otherMoveRads
				wait := a.otherMoveRefuseAfter
				a.otherMoveRads, a.otherMoveRefuseAfter = 0, 0
				a.mu.Unlock()
				// The arm keeps taking batches until the refusal arrives, as a
				// gRPC client sends them before the server's answer.
				var refuse <-chan time.Time
				if wait > 0 {
					refuse = time.After(wait)
				}
				for {
					select {
					case <-refuse:
						return refuseErr
					case <-ctx.Done():
						if refuseErr == nil {
							return ctx.Err()
						}
						return refuseErr
					case <-batches:
					}
				}
			}
			if refuseErr := a.refuseErr; refuseErr != nil {
				a.refuseErr = nil
				a.mu.Unlock()
				return refuseErr
			}
			if a.refuseAtClose != nil {
				a.streams[index] = append(a.streams[index], batch...)
				a.mu.Unlock()
				continue
			}
			if len(a.streams[index]) == 0 {
				first := batch[0]
				for i := range a.joints {
					if first.Time != 0 || math.Abs(first.Positions[i]-a.joints[i]) > 1e-9 {
						a.mu.Unlock()
						return a.fault(errors.New("first point is not at time zero at the current joint positions"))
					}
				}
				started = time.Now()
				a.started = started
			}
			a.streams[index] = append(a.streams[index], batch...)
			executed := time.Duration(float64(time.Since(started)) * a.speed)
			a.maxQueued = max(a.maxQueued, batch[len(batch)-1].Time-executed)
			received := len(a.streams[index])
			failAt, failErr := a.failAt, a.failErr
			a.mu.Unlock()
			last = batch[len(batch)-1]
			if failAt > 0 && received >= failAt {
				if failErr == nil {
					failErr = errors.New("injected arm fault")
				}
				return a.fault(failErr)
			}
			select {
			case responses <- arm.Response{}:
			case <-ctx.Done():
				return ctx.Err()
			}
		}
	}
}

func (a *streamArm) snapshot() (streams [][]arm.TrajectoryPoint, closed, stops int, faults []error) {
	a.mu.Lock()
	defer a.mu.Unlock()
	for _, s := range a.streams {
		streams = append(streams, append([]arm.TrajectoryPoint(nil), s...))
	}
	return streams, a.closed, a.stops, append([]error(nil), a.faults...)
}

func (a *streamArm) waitForStream(t *testing.T) {
	t.Helper()
	select {
	case <-a.onStream:
	case <-time.After(2 * time.Second):
		t.Fatal("no streamed move was opened")
	}
}

// streamedJog builds the service through newJog with streamed set and a drain
// loop too slow to tick during the test, so the test drives tick() itself.
func streamedJog(t *testing.T, mutate func(*Config)) (*jog, *streamArm, *fakeInput) {
	t.Helper()
	model := sixJointModel(t)
	a := newStreamArm(model)
	in := &fakeInput{callbacks: map[axisKey]input.ControlFunction{}}
	ms := injectmotion.NewMotionService("motion")
	ms.GetPoseFunc = func(context.Context, string, string, []*referenceframe.LinkInFrame, map[string]interface{}) (*referenceframe.PoseInFrame, error) {
		joints, _ := a.JointPositions(context.Background(), nil)
		pose, err := model.Transform(joints)
		return referenceframe.NewPoseInFrame(referenceframe.World, pose), err
	}
	ms.DoCommandFunc = func(context.Context, map[string]interface{}) (map[string]interface{}, error) {
		t.Error("the streamed path sent a command to the motion service")
		return nil, nil
	}
	// The tests fire an axis event once and hold it, so the input timeout is
	// off unless a test turns it on.
	slow, on, never := 0.001, true, 0.0
	cfg := &Config{
		ArmName: "arm", InputName: "sm", TickHz: &slow, Streamed: &on, AutoStart: &on, InputTimeoutMs: &never,
	}
	if mutate != nil {
		mutate(cfg)
	}
	// A tool on the arm and a wall out of reach, so that the collision check
	// has geometry to check.
	a.extraParts = toolAndWall(t, model, 2000)
	fsSvc := inject.NewFrameSystemService("$framesystem")
	fsSvc.FrameSystemConfigFunc = func(context.Context) (*framesystem.Config, error) {
		return &framesystem.Config{Parts: append([]*referenceframe.FrameSystemPart{{
			FrameConfig: referenceframe.NewLinkInFrame(referenceframe.World, spatialmath.NewZeroPose(), "arm", nil),
			ModelFrame:  model,
		}}, a.extraParts...)}, nil
	}
	fsSvc.CurrentInputsFunc = func(ctx context.Context) (referenceframe.FrameSystemInputs, error) {
		joints, err := a.JointPositions(ctx, nil)
		return referenceframe.FrameSystemInputs{"arm": joints}, err
	}
	deps := resource.Dependencies{
		arm.Named("arm"):              a,
		input.Named("sm"):             in,
		motion.Named("motion"):        ms,
		framesystem.PublicServiceName: fsSvc,
	}
	conf := resource.Config{Name: "jog", API: generic.API, Model: Model, ConvertedAttributes: cfg}
	res, err := newJog(context.Background(), deps, conf, logging.NewTestLogger(t))
	test.That(t, err, test.ShouldBeNil)
	j := res.(*jog)
	j.operatorInBase = baseAlignedOperator
	t.Cleanup(func() { test.That(t, j.Close(context.Background()), test.ShouldBeNil) })
	// The input is neutral, and this tick sees it so.
	j.moveMu.Lock()
	j.neutralAfter = time.Time{}
	j.moveMu.Unlock()
	j.tick()
	return j, a, in
}

func (j *jog) sessionRunning() bool {
	j.moveMu.Lock()
	defer j.moveMu.Unlock()
	return j.session != nil
}

func waitForNoSession(t *testing.T, j *jog) {
	t.Helper()
	deadline := time.Now().Add(3 * time.Second)
	for j.sessionRunning() {
		if time.Now().After(deadline) {
			t.Fatal("the streamed move did not end")
		}
		time.Sleep(5 * time.Millisecond)
	}
}

// assertCleanStream fails unless the stream is a trajectory within the default
// caps that starts and ends at rest.
func assertCleanStream(t *testing.T, points []arm.TrajectoryPoint) {
	t.Helper()
	velMax := defaultStreamedMaxJointVelDegsPerSec * math.Pi / 180
	accMax := defaultStreamedMaxJointAccDegsPerSec2 * math.Pi / 180
	assertTrajectory(t, points, velMax, accMax)
	assertEndsAtRest(t, points)
}

func TestStreamed_JogStreamsOneMoveAndClosesItAtRest(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(400 * time.Millisecond)
	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, len(streams), test.ShouldEqual, 1)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])
	test.That(t, streams[0][0].Positions, test.ShouldResemble, sixJointHome)

	moved := fk(t, j.kinematic, streams[0][len(streams[0])-1].Positions).Point().Sub(fk(t, j.kinematic, sixJointHome).Point())
	test.That(t, moved.X, test.ShouldBeGreaterThan, 30)
}

func TestStreamed_SecondJogStartsAtTheJointsTheFirstEndedOn(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	for range 2 {
		in.fire(input.AbsoluteY, input.PositionChangeAbs, -1)
		j.tick()
		a.waitForStream(t)
		time.Sleep(150 * time.Millisecond)
		in.fire(input.AbsoluteY, input.PositionChangeAbs, 0)
		waitForNoSession(t, j)
	}
	streams, closed, _, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 2)
	first, second := streams[0], streams[1]
	test.That(t, second[0].Time, test.ShouldEqual, time.Duration(0))
	test.That(t, second[0].Positions, test.ShouldResemble, first[len(first)-1].Positions)
	test.That(t, second[0].Positions, test.ShouldNotResemble, sixJointHome)
}

func TestStreamed_HoldsTheStreamOpenWhileTheGoalIsHeld(t *testing.T) {
	// The arm faults if points stop arriving, so the service must keep
	// sending them while the deflection is held and the goal cannot advance.
	j, a, in := streamedJog(t, func(c *Config) {
		fast := 5000.0
		c.TranslationMMPerSec = &fast
	})
	in.fire(input.AbsoluteZ, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(600 * time.Millisecond)
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)
	in.fire(input.AbsoluteZ, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])
}

func TestStreamed_StopBrakesToRestAndClosesTheStream(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(300 * time.Millisecond)

	resp, err := j.DoCommand(context.Background(), map[string]interface{}{"command": "stop"})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, resp["running"], test.ShouldEqual, false)

	// stop returns only after the arm has finished the move.
	test.That(t, j.sessionRunning(), test.ShouldBeFalse)
	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])

	// The deflection is still held, and the stopped service ignores it.
	j.tick()
	time.Sleep(50 * time.Millisecond)
	streams, _, _, _ = a.snapshot()
	test.That(t, len(streams), test.ShouldEqual, 1)

	// Nor does start move the arm while the deflection is held.
	_, err = j.DoCommand(context.Background(), map[string]interface{}{"command": "start"})
	test.That(t, err, test.ShouldBeNil)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 1)

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
}

func TestStreamed_AutoStartFalseWaitsForStart(t *testing.T) {
	off := false
	j, a, in := streamedJog(t, func(c *Config) { c.AutoStart = &off })
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 0)
	test.That(t, j.status()["running"], test.ShouldEqual, false)

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	_, err := j.DoCommand(context.Background(), map[string]interface{}{"command": "start"})
	test.That(t, err, test.ShouldBeNil)
	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
}

func TestStreamed_DoesNotStartItselfUnlessConfigured(t *testing.T) {
	j, _, _ := streamedJog(t, func(c *Config) { c.AutoStart = nil })
	test.That(t, j.status()["running"], test.ShouldEqual, false)
}

func TestStreamed_DeflectionHeldThroughConstructionMovesNothing(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	// As at construction: the service has not yet seen the input neutral.
	j.moveMu.Lock()
	j.needNeutral = true
	j.neutralAfter = time.Now().Add(streamNeutralSettle)
	j.moveMu.Unlock()

	// The service has seen no event yet, so the input looks neutral. A held
	// deflection shows up with the controller's next repeat.
	j.tick()
	time.Sleep(100 * time.Millisecond)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	time.Sleep(streamNeutralSettle)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 0)

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
}

func TestStreamed_NoMoveStartsRightAfterConstruction(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	j.moveMu.Lock()
	j.needNeutral = true
	j.neutralAfter = time.Now().Add(streamNeutralSettle)
	j.moveMu.Unlock()

	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 0)
}

func TestStreamed_InputDisconnectBrakesToRestAndClosesTheStream(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(300 * time.Millisecond)
	in.fire(input.AbsoluteX, input.Disconnect, 0)
	waitForNoSession(t, j)

	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])
}

// endCooldown ends the pause that follows a failed move.
func endCooldown(j *jog) {
	j.moveMu.Lock()
	j.errorUntil = time.Time{}
	j.moveMu.Unlock()
}

func streamCount(a *streamArm) int {
	streams, _, _, _ := a.snapshot()
	return len(streams)
}

func TestStreamed_ArmFaultStopsTheArmAndLeavesTheServiceStarted(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.failAt = 20
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	_, closed, stops, _ := a.snapshot()
	test.That(t, closed, test.ShouldEqual, 0)
	test.That(t, stops, test.ShouldEqual, 1)
	status := j.status()
	test.That(t, status["running"], test.ShouldEqual, true)
	test.That(t, status["last_error"], test.ShouldContainSubstring, "injected arm fault")

	// The deflection is still held, so the end of the cooldown moves nothing.
	a.failAt = 0
	endCooldown(j)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 1)

	// Back to neutral, then deflected again: the arm moves without a start
	// command.
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	test.That(t, streamCount(a), test.ShouldEqual, 2)
}

// An arm that rejects the stream as invalid, as a UR arm does when the
// stream's joint acceleration exceeds the arm's own limit, leaves the
// operator a reason that names the settings to change.
func TestStreamed_ArmThatRejectsTheStreamsLimitsNamesTheSettings(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.failAt = 20
	a.failErr = status.Error(codes.InvalidArgument, "joint 3 acceleration -58.8 exceeds limit 45.45")
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	lastError, _ := j.status()["last_error"].(string)
	test.That(t, lastError, test.ShouldContainSubstring, "exceeds limit 45.45")
	test.That(t, lastError, test.ShouldContainSubstring, "streamed_max_joint_acc_degs_per_sec2 (now 60)")
	test.That(t, lastError, test.ShouldContainSubstring, "acceleration_degs_per_sec2")
}

// The arm's rejection can arrive after the service has closed the stream, as
// the answer to the close; the reason still names the settings.
func TestStreamed_ArmThatRejectsTheStreamsLimitsAfterTheCloseNamesTheSettings(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.failAtClose = status.Error(codes.InvalidArgument, "joint 3 acceleration -58.8 exceeds limit 45.45")
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(100 * time.Millisecond)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	lastError, _ := j.status()["last_error"].(string)
	test.That(t, lastError, test.ShouldContainSubstring, "exceeds limit 45.45")
	test.That(t, lastError, test.ShouldContainSubstring, "streamed_max_joint_acc_degs_per_sec2 (now 60)")
	test.That(t, lastError, test.ShouldContainSubstring, "acceleration_degs_per_sec2")
}

// Any other fault of the arm says nothing about the limits.
func TestStreamed_ArmFaultOfAnotherKindDoesNotNameTheLimits(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.failAt = 20
	a.failErr = status.Error(codes.Internal, "protective stop")
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	lastError, _ := j.status()["last_error"].(string)
	test.That(t, lastError, test.ShouldContainSubstring, "protective stop")
	test.That(t, lastError, test.ShouldNotContainSubstring, "streamed_max_joint")
}

const busyErrText = "rpc error: code = Internal desc = an actuation is already in progress"

func TestStreamed_ArmBusyWithAnotherMoveIsNotStopped(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.refuseErr = errors.New(busyErrText)
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	_, _, stops, _ := a.snapshot()
	test.That(t, stops, test.ShouldEqual, 0)
	status := j.status()
	test.That(t, status["running"], test.ShouldEqual, true)
	test.That(t, status["last_error"], test.ShouldContainSubstring, "an actuation is already in progress")
	test.That(t, status["last_error"], test.ShouldContainSubstring, "was not stopped")
	test.That(t, status["waiting_for_neutral"], test.ShouldEqual, true)

	// The deflection is still held, so the end of the cooldown moves nothing.
	endCooldown(j)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 1)
	test.That(t, j.status()["waiting_for_neutral"], test.ShouldEqual, true)

	// Neutral input ends the wait; the error stays until the next move starts.
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	j.tick()
	status = j.status()
	test.That(t, status["waiting_for_neutral"], test.ShouldEqual, false)
	test.That(t, status["last_error"], test.ShouldNotBeNil)

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	test.That(t, streamCount(a), test.ShouldEqual, 2)
	test.That(t, j.status()["last_error"], test.ShouldBeNil)
}

// refusedWhileAnotherMoveRuns has another client's move shift joint 0 by
// shiftDeg when the service's stream starts, and the arm refuse the stream
// refuseAfter later; it returns the number of stops the arm received.
func refusedWhileAnotherMoveRuns(t *testing.T, shiftDeg float64, refuseAfter time.Duration) int {
	t.Helper()
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.refuseErr = errors.New(busyErrText)
	a.otherMoveRads = shiftDeg * math.Pi / 180
	a.otherMoveRefuseAfter = refuseAfter
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "was not stopped")
	_, _, stops, _ := a.snapshot()
	return stops
}

func TestStreamed_RefusalAfterAReadingShowsTheOtherMoveIsNotStopped(t *testing.T) {
	// A joint reading arrives before the refusal and shows the arm moved by
	// the other client's move, close to the service's trajectory.
	test.That(t, refusedWhileAnotherMoveRuns(t, 1, 120*time.Millisecond), test.ShouldEqual, 0)
}

func TestStreamed_RefusalAfterAReadingOffTheTrajectoryIsNotStopped(t *testing.T) {
	// A joint reading arrives before the refusal and shows the arm far from
	// the service's trajectory, which ends the move before the refusal does.
	test.That(t, refusedWhileAnotherMoveRuns(t, 5, 120*time.Millisecond), test.ShouldEqual, 0)
}

func TestStreamed_RefusalBeforeAnyBatchIsNotStopped(t *testing.T) {
	// The arm client reads the arm's kinematics and joints and opens the
	// stream before it takes a batch, so a refusal can arrive later than the
	// window and still before the arm has received a point.
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.refuseErr = errors.New(busyErrText)
	a.refuseUnreadAfter = 2 * streamRefusalWindow
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	streams, _, stops, _ := a.snapshot()
	test.That(t, streams[0], test.ShouldBeEmpty)
	test.That(t, stops, test.ShouldEqual, 0)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "was not stopped")
}

func TestStreamed_FailureInTheWindowStopsTheArmWhenTheWindowEnds(t *testing.T) {
	// Another client's move takes the arm off the trajectory, and no refusal
	// follows: the service waits out the window, then stops the arm.
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.otherMoveRads = 5 * math.Pi / 180
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	opened := time.Now()
	waitForNoSession(t, j)

	a.mu.Lock()
	stops, stoppedAfter := a.stops, a.stoppedAt.Sub(opened)
	a.mu.Unlock()
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, stoppedAfter, test.ShouldBeGreaterThanOrEqualTo, streamRefusalWindow)
	test.That(t, stoppedAfter, test.ShouldBeLessThan, streamRefusalWindow+200*time.Millisecond)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "away from the trajectory")
}

func TestStreamed_RefusalAfterTheWindowStopsTheArm(t *testing.T) {
	// The window assumes a fast link to the arm. A refusal that arrives
	// after it is taken for a failure of the service's own stream.
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.refuseErr = errors.New(busyErrText)
	a.otherMoveRads = 1 * math.Pi / 180
	a.otherMoveRefuseAfter = streamRefusalWindow + 100*time.Millisecond
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	_, _, stops, _ := a.snapshot()
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "the arm was stopped")
}

func TestStreamed_RefusalThatRacesACancellationIsNotStopped(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.refuseErr = errors.New(busyErrText)
	a.otherMoveRads = 1e-3
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(30 * time.Millisecond)
	j.moveMu.Lock()
	s := j.session
	j.moveMu.Unlock()
	test.That(t, s, test.ShouldNotBeNil)
	s.cancel()
	waitForNoSession(t, j)

	_, _, stops, _ := a.snapshot()
	test.That(t, stops, test.ShouldEqual, 0)
}

func TestStreamed_ArmBusyAfterRunningTheStreamIsStopped(t *testing.T) {
	// Once a joint reading has shown the arm running the service's stream,
	// the stream is the service's own, whatever the message of the error
	// that ends it.
	j, a, in := streamedJog(t, nil)
	a.failAt = 60
	a.failErr = errors.New(busyErrText)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	_, _, stops, faults := a.snapshot()
	test.That(t, len(faults), test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "the arm was stopped")
}

func TestStreamed_RefusalAfterAShortTapIsNotStopped(t *testing.T) {
	// The input is released before the refusal arrives, so the service has
	// already closed the stream when the arm refuses it. A stream that has
	// sent active points closes only after the arm has run them, so a
	// refusal after the close comes from a tap released before the first
	// point was sent.
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.refuseAtClose = errors.New(busyErrText)
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, closed, stops, _ := a.snapshot()
	test.That(t, streams[0], test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 0)
	test.That(t, stops, test.ShouldEqual, 0)
	status := j.status()
	test.That(t, status["running"], test.ShouldEqual, true)
	test.That(t, status["last_error"], test.ShouldContainSubstring, "was not stopped")
}

func TestStreamed_MoveThatCannotStartWaitsForNeutralInput(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.mu.Lock()
	a.readErr = errors.New("arm is not answering")
	a.mu.Unlock()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "arm is not answering")
	// The service stays started: no move was running.
	test.That(t, j.status()["running"], test.ShouldEqual, true)

	a.mu.Lock()
	a.readErr = nil
	a.mu.Unlock()
	endCooldown(j)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 0)

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	j.tick()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
}

func TestStreamed_FailedJointReadingsEndTheMove(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(200 * time.Millisecond)
	a.mu.Lock()
	a.readErr = errors.New("arm is not answering")
	a.mu.Unlock()
	began := time.Now()
	waitForNoSession(t, j)
	test.That(t, time.Since(began), test.ShouldBeLessThan, 500*time.Millisecond)

	_, closed, stops, _ := a.snapshot()
	test.That(t, closed, test.ShouldEqual, 0)
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "arm is not answering")
	test.That(t, j.status()["running"], test.ShouldEqual, false)
}

func TestStreamed_OneFailedJointReadingDoesNotEndTheMove(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(200 * time.Millisecond)
	a.mu.Lock()
	a.readErr = errors.New("arm is not answering")
	a.mu.Unlock()
	time.Sleep(streamSampleInterval + 10*time.Millisecond)
	a.mu.Lock()
	a.readErr = nil
	a.mu.Unlock()
	time.Sleep(300 * time.Millisecond)
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)
}

// armAtRestAfter returns how long the arm keeps moving from now on.
func armAtRestAfter(t *testing.T, a *streamArm) time.Duration {
	t.Helper()
	began := time.Now()
	lastMoved := began
	last, _ := a.JointPositions(context.Background(), nil)
	for time.Since(lastMoved) < 400*time.Millisecond {
		if time.Since(began) > 15*time.Second {
			t.Fatal("the arm did not come to rest")
		}
		time.Sleep(5 * time.Millisecond)
		now, _ := a.JointPositions(context.Background(), nil)
		for i := range now {
			if now[i] != last[i] {
				lastMoved = time.Now()
			}
		}
		last = now
	}
	return lastMoved.Sub(began)
}

func TestStreamed_SlowArmStopsSoonAfterRelease(t *testing.T) {
	// An arm at half speed, with a lag allowance wide enough that the move is
	// not ended for it. The arm must not hold a backlog of points to work
	// through once the input is released.
	j, a, in := streamedJog(t, func(c *Config) {
		lag := 60000.0
		c.StreamedMaxLagMs = &lag
	})
	a.speed = 0.5
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(3 * time.Second)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	moving := armAtRestAfter(t, a)

	// Braking from the velocity cap and the runway, both at half speed.
	brake := time.Duration(defaultStreamedMaxJointVelDegsPerSec / defaultStreamedMaxJointAccDegsPerSec2 * float64(time.Second))
	runway := time.Duration(defaultStreamedRunwayMs * float64(time.Millisecond))
	test.That(t, moving, test.ShouldBeLessThan, 2*(brake+runway+streamSampleInterval)+100*time.Millisecond)

	waitForNoSession(t, j)
	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])
	a.mu.Lock()
	queued := a.maxQueued
	a.mu.Unlock()
	test.That(t, queued, test.ShouldBeLessThan, runway+2*streamSampleInterval)
}

func TestStreamed_SlowArmAtSlowJogSpeedEndsTheMove(t *testing.T) {
	j, a, in := streamedJog(t, func(c *Config) {
		slow := 20.0
		c.TranslationMMPerSec = &slow
	})
	a.speed = 0.5
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	began := time.Now()
	waitForNoSession(t, j)
	test.That(t, time.Since(began), test.ShouldBeLessThan, time.Second)

	_, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 0)
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "behind the trajectory")
}

func TestStreamed_SlowArmUnderABackAndForthJogEndsTheMove(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.speed = 0.5
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0.3)
	j.tick()
	a.waitForStream(t)
	began := time.Now()
	for deflection := -0.3; j.sessionRunning(); deflection = -deflection {
		if time.Since(began) > 3*time.Second {
			t.Fatal("the move went on with the arm at half speed")
		}
		time.Sleep(400 * time.Millisecond)
		in.fire(input.AbsoluteX, input.PositionChangeAbs, deflection)
	}
	test.That(t, time.Since(began), test.ShouldBeLessThan, time.Second)
	_, _, stops, _ := a.snapshot()
	test.That(t, stops, test.ShouldEqual, 1)
}

func TestStreamed_InputThatGoesQuietCountsAsReleased(t *testing.T) {
	j, a, in := streamedJog(t, func(c *Config) {
		timeout := 150.0
		c.InputTimeoutMs = &timeout
	})
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	// A held deflection repeats, as the spacemouse controller's does.
	for range 8 {
		time.Sleep(50 * time.Millisecond)
		in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	}
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)

	// No further event: the arm brakes to rest and the move ends cleanly.
	began := time.Now()
	waitForNoSession(t, j)
	test.That(t, time.Since(began), test.ShouldBeLessThan, 1200*time.Millisecond)
	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])

	// The stale deflection starts nothing, and a new event does.
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 1)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
}

func TestStreamed_AxisInsideTheDeadbandDoesNotMoveTheArm(t *testing.T) {
	j, a, in := streamedJog(t, func(c *Config) {
		speed := testTransPerSec
		c.TranslationMMPerSec = &speed
	})
	in.fire(input.AbsoluteY, input.PositionChangeAbs, 0.04)
	in.fire(input.AbsoluteRZ, input.PositionChangeAbs, -0.04)
	j.tick()
	time.Sleep(50 * time.Millisecond)
	test.That(t, streamCount(a), test.ShouldEqual, 0)

	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(time.Second)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, _, _, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	start := fk(t, j.kinematic, sixJointHome)
	end := fk(t, j.kinematic, streams[0][len(streams[0])-1].Positions)
	moved := end.Point().Sub(start.Point())
	test.That(t, moved.X, test.ShouldBeGreaterThan, 30)
	test.That(t, math.Hypot(moved.Y, moved.Z), test.ShouldBeLessThan, 0.25)
	test.That(t, rotationVector(start.Orientation(), end.Orientation()).Norm()*180/math.Pi, test.ShouldBeLessThan, 0.05)
}

func TestStreamed_SurvivesRandomInputStartStopAndClose(t *testing.T) {
	hz := 50.0
	j, a, in := streamedJog(t, func(c *Config) { c.TickHz = &hz })
	var wg sync.WaitGroup
	quit := make(chan struct{})
	loop := func(seed int64, body func(rng *rand.Rand)) {
		wg.Add(1)
		go func() {
			defer wg.Done()
			rng := rand.New(rand.NewSource(seed))
			for {
				select {
				case <-quit:
					return
				default:
					body(rng)
				}
			}
		}()
	}
	loop(1, func(rng *rand.Rand) {
		control := axisControls[rng.Intn(6)]
		value := 0.0
		if rng.Intn(3) > 0 {
			value = rng.Float64()*2 - 1
		}
		in.fire(control, input.PositionChangeAbs, value)
		if rng.Intn(20) == 0 {
			in.fire(control, input.Disconnect, 0)
		}
		time.Sleep(time.Duration(rng.Intn(60)) * time.Millisecond)
	})
	loop(2, func(rng *rand.Rand) {
		command := "start"
		if rng.Intn(2) == 0 {
			command = "stop"
		}
		ctx, cancel := context.WithTimeout(context.Background(), time.Duration(rng.Intn(800))*time.Millisecond)
		_, _ = j.DoCommand(ctx, map[string]interface{}{"command": command})
		cancel()
		time.Sleep(time.Duration(rng.Intn(300)) * time.Millisecond)
	})
	time.Sleep(3 * time.Second)

	closed := make(chan struct{})
	go func() {
		_ = j.Close(context.Background())
		close(closed)
	}()
	select {
	case <-closed:
	case <-time.After(20 * time.Second):
		t.Fatal("Close did not return")
	}
	close(quit)
	wg.Wait()

	test.That(t, j.sessionRunning(), test.ShouldBeFalse)
	streams, cleanlyClosed, stops, _ := a.snapshot()
	moves := 0
	for _, s := range streams {
		if len(s) > 0 {
			moves++
		}
	}
	// Every move that reached the arm was closed at rest or stopped.
	test.That(t, cleanlyClosed+stops, test.ShouldBeGreaterThanOrEqualTo, moves)
}

func TestStreamed_ArmRunningBelowFullSpeedEndsTheMove(t *testing.T) {
	// An arm that executes slower than the trajectory's clock queues points
	// and would keep moving after the input is released.
	j, a, in := streamedJog(t, nil)
	a.speed = 0.3
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	waitForNoSession(t, j)

	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 0)
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, time.Duration(len(streams[0]))*streamStep, test.ShouldBeLessThan, 2500*time.Millisecond)
}

// rampPoints returns points 10 ms apart whose first joint moves 0.01 rad per
// point.
func rampPoints(from, to int) []arm.TrajectoryPoint {
	var points []arm.TrajectoryPoint
	for k := from; k < to; k++ {
		points = append(points, arm.TrajectoryPoint{
			Time:      time.Duration(k) * streamStep,
			Positions: []referenceframe.Input{0.01 * float64(k), -1},
		})
	}
	return points
}

func TestArmProgress_FollowsTheArmsJointPositions(t *testing.T) {
	zero := time.Now()
	var p armProgress
	p.start(zero)
	p.add(rampPoints(0, 100))
	reading := func(at time.Duration, q0 float64) jointSample {
		return jointSample{at: zero.Add(at), joints: []referenceframe.Input{q0, -1}}
	}

	// An arm at half speed is at point 10 after 200 ms.
	test.That(t, p.observe(reading(200*time.Millisecond, 0.10)), test.ShouldAlmostEqual, 0, 1e-9)
	test.That(t, p.reached, test.ShouldEqual, 100*time.Millisecond)
	test.That(t, p.lag(), test.ShouldEqual, 100*time.Millisecond)
	test.That(t, p.points[0].Time, test.ShouldEqual, 100*time.Millisecond)

	// Between readings the estimate moves on with the clock.
	test.That(t, p.estimate(zero.Add(230*time.Millisecond)), test.ShouldEqual, 130*time.Millisecond)

	// The estimate does not move back, and reports how far off the arm is.
	test.That(t, p.observe(reading(250*time.Millisecond, 0.05)), test.ShouldAlmostEqual, 0.05, 1e-9)
	test.That(t, p.reached, test.ShouldEqual, 100*time.Millisecond)

	// The arm cannot have covered more trajectory than the time that passed.
	p.observe(reading(300*time.Millisecond, 0.90))
	test.That(t, p.reached, test.ShouldEqual, 100*time.Millisecond+50*time.Millisecond+streamSampleJitter)
}

func TestArmProgress_EstimateIsNeverAheadOfTheClock(t *testing.T) {
	zero := time.Now()
	var p armProgress
	p.start(zero)
	p.add(rampPoints(0, 100))
	p.observe(jointSample{at: zero.Add(100 * time.Millisecond), joints: []referenceframe.Input{0.5, -1}})
	test.That(t, p.estimate(zero.Add(105*time.Millisecond)), test.ShouldEqual, 105*time.Millisecond)
}

func TestArmProgress_TakesTheLatestPointWhileTheTrajectoryHoldsStill(t *testing.T) {
	zero := time.Now()
	var p armProgress
	p.start(zero)
	var still []arm.TrajectoryPoint
	for k := 0; k < 100; k++ {
		still = append(still, arm.TrajectoryPoint{
			Time: time.Duration(k) * streamStep, Positions: []referenceframe.Input{0.3, -1},
		})
	}
	p.add(still)
	p.observe(jointSample{at: zero.Add(400 * time.Millisecond), joints: []referenceframe.Input{0.3, -1}})
	test.That(t, p.reached, test.ShouldEqual, 400*time.Millisecond+streamSampleJitter)
}

func TestStreamed_MaxLagSetsHowFarBehindTheArmMayBe(t *testing.T) {
	// The same slow arm as above, with a lag allowance that its jog stays inside.
	j, a, in := streamedJog(t, func(c *Config) {
		lag := 5000.0
		c.StreamedMaxLagMs = &lag
	})
	a.speed = 0.3
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(1500 * time.Millisecond)
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)
	_, _, stops, _ := a.snapshot()
	test.That(t, stops, test.ShouldEqual, 0)
}

func TestStreamed_CloseWhileJoggingBrakesToRest(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(300 * time.Millisecond)

	test.That(t, j.Close(context.Background()), test.ShouldBeNil)
	streams, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	assertCleanStream(t, streams[0])
}

func TestStreamed_DeflectionReleasedBeforeTheFirstPointSendsNothing(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.engageMu.Lock()
	j.tickStreamed()
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	j.engageMu.Unlock()
	waitForNoSession(t, j)

	streams, _, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, stops, test.ShouldEqual, 0)
	for _, s := range streams {
		test.That(t, s, test.ShouldBeEmpty)
	}
}

func TestConfigValidate_StreamedAttributes(t *testing.T) {
	base := func() *Config { return &Config{ArmName: "a", InputName: "i"} }
	zero, negative, short, ok := 0.0, -5.0, 5.0, 40.0

	c := base()
	c.StreamedMaxJointVelDegsPerSec = &zero
	_, _, err := c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.StreamedMaxJointAccDegsPerSec2 = &negative
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.StreamedMaxLagMs = &zero
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.StreamedCollisionMarginMM = &zero
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.StreamedStartAllowanceMs = &negative
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.InputTimeoutMs = &negative
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.InputTimeoutMs = &zero
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldBeNil)

	c = base()
	c.StreamedRunwayMs = &short
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldNotBeNil)

	c = base()
	c.StreamedMaxJointVelDegsPerSec = &ok
	c.StreamedMaxJointAccDegsPerSec2 = &ok
	c.StreamedRunwayMs = &ok
	c.StreamedMaxLagMs = &ok
	_, _, err = c.Validate("/foo")
	test.That(t, err, test.ShouldBeNil)
}

func sleepFor(t *testing.T, ms int) {
	t.Helper()
	time.Sleep(time.Duration(ms) * time.Millisecond)
}

func TestPlanner_UR5eStaysInsideTheJointLimitsUnderRandomDeflection(t *testing.T) {
	m := ur5e(t)
	limits := m.DoF()
	velMax, accMax := 30*math.Pi/180, 60*math.Pi/180
	rng := rand.New(rand.NewSource(1))
	// Each start has joints 5 degrees from a limit.
	for _, start := range [][]referenceframe.Input{
		deg(355, -90, 90, -90, -90, 355),
		deg(0, -90, 175, -90, -90, 0),
	} {
		for trial := 0; trial < 20; trial++ {
			p, err := newStreamPlanner(m, start, fk(t, m, start), baseAlignedOperator, nil, velMax, accMax, 150, 30)
			test.That(t, err, test.ShouldBeNil)
			points := []arm.TrajectoryPoint{p.point()}
			var vel [6]float64
			for k := 0; k < 3000; k++ {
				if k%150 == 0 {
					for i := range vel {
						vel[i] = rng.Float64()*2 - 1
					}
				}
				pt := p.step(vel, true)
				for i, q := range pt.Positions {
					if q > limits[i].Max || q < limits[i].Min {
						t.Fatalf("trial %d point %d: joint %d at %.3f deg is past its limit", trial, k, i, q*180/math.Pi)
					}
				}
				points = append(points, pt)
			}
			points = append(points, brakeToRest(t, p)...)
			assertTrajectory(t, points, followerVelHeadroom*velMax, followerAccHeadroom*accMax)
			assertEndsAtRest(t, points)
		}
	}
}

func TestPlanner_UR5eJogsFromTheWristSingularityWithinTheCaps(t *testing.T) {
	m := ur5e(t)
	velMax, accMax := 30*math.Pi/180, 60*math.Pi/180
	// Joint 5 at zero lines up the axes of joints 4 and 6.
	start := deg(10, -80, 100, -110, 0, 20)
	rng := rand.New(rand.NewSource(3))
	for trial := 0; trial < 20; trial++ {
		p, err := newStreamPlanner(m, start, fk(t, m, start), baseAlignedOperator, nil, velMax, accMax, 100, 20)
		test.That(t, err, test.ShouldBeNil)
		d := r3.Vector{X: rng.NormFloat64(), Y: rng.NormFloat64(), Z: rng.NormFloat64()}.Normalize()
		points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, [6]float64{d.X, d.Y, d.Z}, 200)...)
		points = append(points, brakeToRest(t, p)...)
		assertTrajectory(t, points, followerVelHeadroom*velMax, followerAccHeadroom*accMax)
		assertEndsAtRest(t, points)
		trans, _ := tcpSpeeds(t, m, points)
		test.That(t, maxOf(trans), test.ShouldBeLessThanOrEqualTo, 100*1.02)
	}
}

func TestStreamed_StatusReportsWhatTheCollisionCheckSees(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	test.That(t, j.status()["collision_check"], test.ShouldEqual, "no move yet")
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	test.That(t, j.status()["collision_check"], test.ShouldResemble,
		map[string]interface{}{"arm_geometries": 1, "fixed_geometries": 1})

	off := false
	j, _, _ = streamedJog(t, func(c *Config) { c.StreamedCollisionCheck = &off })
	test.That(t, j.status()["collision_check"], test.ShouldEqual, "off")
}

func TestStreamed_CollisionCheckWithNothingToCheckStartsNoMove(t *testing.T) {
	tool := func(t *testing.T, m referenceframe.Model) []*referenceframe.FrameSystemPart {
		return toolAndWall(t, m, 2000)[:1]
	}
	wall := func(t *testing.T, m referenceframe.Model) []*referenceframe.FrameSystemPart {
		return toolAndWall(t, m, 2000)[1:]
	}
	for name, tc := range map[string]struct {
		parts      func(*testing.T, referenceframe.Model) []*referenceframe.FrameSystemPart
		allowEmpty bool
		wantErr    string
	}{
		"no geometry on the arm":              {parts: wall, wantErr: "no geometry on the arm"},
		"no geometry on the arm, allowed":     {parts: wall, allowEmpty: true, wantErr: "no geometry on the arm"},
		"no geometry beside the arm":          {parts: tool, wantErr: "no geometry in the frame system beside the arm's"},
		"no geometry beside the arm, allowed": {parts: tool, allowEmpty: true},
	} {
		t.Run(name, func(t *testing.T) {
			j, a, in := streamedJog(t, func(c *Config) { c.StreamedAllowEmptyWorld = &tc.allowEmpty })
			a.extraParts = tc.parts(t, j.kinematic)
			in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
			j.tick()
			if tc.wantErr == "" {
				a.waitForStream(t)
				return
			}
			time.Sleep(50 * time.Millisecond)
			test.That(t, streamCount(a), test.ShouldEqual, 0)
			test.That(t, j.status()["last_error"], test.ShouldContainSubstring, tc.wantErr)
		})
	}
}

func TestStreamed_AxisWhoseEventsStopCountsAsReleasedOnItsOwn(t *testing.T) {
	j, a, in := streamedJog(t, func(c *Config) {
		timeout, speed := 150.0, testTransPerSec
		c.InputTimeoutMs = &timeout
		c.TranslationMMPerSec = &speed
	})
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	// The Y axis sends one event and no more, while X keeps repeating.
	in.fire(input.AbsoluteY, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	for range 30 {
		time.Sleep(50 * time.Millisecond)
		in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	}
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	streams, _, _, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	moved := fk(t, j.kinematic, streams[0][len(streams[0])-1].Positions).Point().Sub(fk(t, j.kinematic, sixJointHome).Point())
	// Y moved for the timeout and the braking after it, X for the whole jog.
	test.That(t, moved.X, test.ShouldBeGreaterThan, 60)
	test.That(t, math.Abs(moved.Y), test.ShouldBeLessThan, 25)
}

func TestStreamed_StopsTheArmWithoutWaitingForAStreamedCallThatHangs(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	release := make(chan struct{})
	t.Cleanup(func() { close(release) })
	stream := a.MoveThroughJointPositionsStreamedFunc
	a.MoveThroughJointPositionsStreamedFunc = func(
		ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, extra map[string]interface{},
	) error {
		err := stream(ctx, batches, responses, extra)
		<-release
		return err
	}
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(200 * time.Millisecond)

	a.mu.Lock()
	a.readErr = errors.New("arm is not answering")
	a.mu.Unlock()
	began := time.Now()
	for {
		if _, _, stops, _ := a.snapshot(); stops == 1 {
			break
		}
		if time.Since(began) > time.Second {
			t.Fatal("the arm was not stopped while the streamed call hung")
		}
		time.Sleep(5 * time.Millisecond)
	}

	// The stop command and the move both end, though the call never returns.
	stopped := make(chan struct{})
	go func() {
		_, _ = j.DoCommand(context.Background(), map[string]interface{}{"command": "stop"})
		close(stopped)
	}()
	select {
	case <-stopped:
	case <-time.After(streamAbandonTimeout + 2*time.Second):
		t.Fatal("the stop command did not return")
	}
	test.That(t, j.sessionRunning(), test.ShouldBeFalse)
}

// delayFirstBatch makes the arm receive the first batch of each stream late,
// as an arm does that takes time to start on a trajectory.
func delayFirstBatch(a *streamArm, delay time.Duration) {
	stream := a.MoveThroughJointPositionsStreamedFunc
	a.MoveThroughJointPositionsStreamedFunc = func(
		ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, extra map[string]interface{},
	) error {
		queued := make(chan []arm.TrajectoryPoint, 10000)
		late := make(chan []arm.TrajectoryPoint)
		go func() {
			defer close(queued)
			for {
				select {
				case batch, ok := <-batches:
					if !ok {
						return
					}
					queued <- batch
				case <-ctx.Done():
					return
				}
			}
		}()
		go func() {
			defer close(late)
			first := true
			for batch := range queued {
				if first {
					first = false
					select {
					case <-time.After(delay):
					case <-ctx.Done():
						return
					}
				}
				select {
				case late <- batch:
				case <-ctx.Done():
					return
				}
			}
		}()
		return stream(ctx, late, responses, extra)
	}
}

func TestStreamed_SlowStartIsNotTakenForASlowArm(t *testing.T) {
	// The arm starts 250 ms late, more than streamed_max_lag_ms, and then
	// runs at full speed.
	j, a, in := streamedJog(t, nil)
	delayFirstBatch(a, 250*time.Millisecond)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	time.Sleep(2 * time.Second)
	test.That(t, j.sessionRunning(), test.ShouldBeTrue)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 0)
	waitForNoSession(t, j)

	_, closed, stops, faults := a.snapshot()
	test.That(t, faults, test.ShouldBeEmpty)
	test.That(t, closed, test.ShouldEqual, 1)
	test.That(t, stops, test.ShouldEqual, 0)
	// The arm did not build up a backlog while it was late.
	a.mu.Lock()
	queued := a.maxQueued
	a.mu.Unlock()
	test.That(t, queued, test.ShouldBeLessThan, 250*time.Millisecond)
}

func TestStreamed_SlowStartFollowedByASlowArmEndsTheMove(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.speed = 0.5
	delayFirstBatch(a, 250*time.Millisecond)
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	began := time.Now()
	waitForNoSession(t, j)
	test.That(t, time.Since(began), test.ShouldBeLessThan, 1500*time.Millisecond)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "behind the trajectory")
}

func TestStreamed_ArmThatNeverStartsEndsTheMove(t *testing.T) {
	j, a, in := streamedJog(t, nil)
	a.speed = 0.0001
	in.fire(input.AbsoluteX, input.PositionChangeAbs, 1)
	j.tick()
	a.waitForStream(t)
	began := time.Now()
	waitForNoSession(t, j)
	// The start allowance, the lag bound, and one reading.
	test.That(t, time.Since(began), test.ShouldBeLessThan, 1100*time.Millisecond)
	_, _, stops, _ := a.snapshot()
	test.That(t, stops, test.ShouldEqual, 1)
	test.That(t, j.status()["last_error"], test.ShouldContainSubstring, "behind the trajectory")
}

func TestArmProgress_TimeToStartDoesNotCountAsLag(t *testing.T) {
	zero := time.Now()
	p := armProgress{startAllowance: 500 * time.Millisecond}
	p.start(zero)
	p.add(rampPoints(0, 200))
	reading := func(at time.Duration, q0 float64) jointSample {
		return jointSample{at: zero.Add(at), joints: []referenceframe.Input{q0, -1}}
	}

	// The arm has not left the first point after 300 ms.
	p.observe(reading(300*time.Millisecond, 0))
	test.That(t, p.started, test.ShouldBeFalse)
	test.That(t, p.lag(), test.ShouldBeLessThan, time.Duration(0))

	// It is then seen on its way, 300 ms late, and keeps pace from there.
	p.observe(reading(350*time.Millisecond, 0.05))
	test.That(t, p.started, test.ShouldBeTrue)
	test.That(t, p.startDelay, test.ShouldEqual, 300*time.Millisecond)
	test.That(t, p.lag(), test.ShouldEqual, time.Duration(0))
	p.observe(reading(400*time.Millisecond, 0.10))
	test.That(t, p.lag(), test.ShouldEqual, time.Duration(0))

	// Falling behind after the start counts in full.
	p.observe(reading(600*time.Millisecond, 0.20))
	test.That(t, p.lag(), test.ShouldEqual, 100*time.Millisecond)
}

func TestArmProgress_AnArmThatDoesNotStartLagsOnceTheAllowanceHasPassed(t *testing.T) {
	zero := time.Now()
	p := armProgress{startAllowance: 500 * time.Millisecond}
	p.start(zero)
	p.add(rampPoints(0, 200))
	p.observe(jointSample{at: zero.Add(800 * time.Millisecond), joints: []referenceframe.Input{0, -1}})
	test.That(t, p.lag(), test.ShouldEqual, 300*time.Millisecond)
}

func TestPlanner_TiltKeepsTheGrippersTipInPlace(t *testing.T) {
	m := sixJointModel(t)
	tip := spatialmath.NewPoseFromPoint(r3.Vector{Z: 248})
	for _, rot := range [][6]float64{{0, 0, 0, 1}, {0, 0, 0, 0, 1}, {0, 0, 0, 0, 0, 1}} {
		p, err := newStreamPlanner(m, sixJointHome, fk(t, m, sixJointHome), operatorFront.inBase(), tip,
			testVelMax, testAccMax, testTransPerSec, testRotPerSec)
		test.That(t, err, test.ShouldBeNil)
		start := spatialmath.Compose(fk(t, m, sixJointHome), tip)
		points := append([]arm.TrajectoryPoint{p.point()}, jogFor(p, rot, 150)...)
		points = append(points, brakeToRest(t, p)...)
		assertTrajectory(t, points, testVelMax, testAccMax)
		for k, pt := range points {
			if moved := spatialmath.Compose(fk(t, m, pt.Positions), tip).Point().Sub(start.Point()).Norm(); moved > 0.5 {
				t.Fatalf("rotation %v point %d: the tip moved %.2f mm", rot, k, moved)
			}
		}
		end := spatialmath.Compose(fk(t, m, points[len(points)-1].Positions), tip)
		test.That(t, rotationVector(start.Orientation(), end.Orientation()).Norm()*180/math.Pi, test.ShouldBeGreaterThan, 15)
	}
}
