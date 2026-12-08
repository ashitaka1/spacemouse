package jog

import (
	"context"
	"errors"
	"fmt"
	"math"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/utils"
)

const (
	defaultStreamedMaxJointVelDegsPerSec  = 30.0
	defaultStreamedMaxJointAccDegsPerSec2 = 60.0
	defaultStreamedRunwayMs               = 100.0
	minStreamedRunwayMs                   = 20.0
	defaultStreamedMaxLagMs               = 200.0

	// Spacing of the trajectory points in time.
	streamStep     = 10 * time.Millisecond
	streamMaxBatch = 50

	// Time allowed for a stop beyond the time the arm needs to brake from the
	// velocity cap.
	streamStopMargin     = 2 * time.Second
	streamCloseTimeout   = 5 * time.Second
	streamStopArmTimeout = 10 * time.Second
	streamWarnInterval   = time.Second

	// How often the service reads the arm's joint positions to find how far
	// along the trajectory the arm is, and how long one reading may take.
	streamSampleInterval = 50 * time.Millisecond
	streamSampleTimeout  = 100 * time.Millisecond
	// Consecutive failed readings that end the move.
	streamMaxFailedSamples = 3
	// Allowance for the error in the time of a reading.
	streamSampleJitter = 20 * time.Millisecond
	// A reading this far from every point that the arm can have reached ends
	// the move.
	streamOffTrajectoryRads = 2 * math.Pi / 180
	// Points whose distance from a reading differs by less than this count as
	// equally near, and the latest of them is taken.
	streamMatchTieRads = 5e-5
)

// streamPlanner turns the input controller's axis values into the trajectory
// points of one streamed move. In each step it moves the pose of the arm's end
// by the commanded motion, solves that pose for joint positions next to the
// commanded ones, and has a jointFollower move toward them under the joint
// caps. The commanded pose is never ahead of the trajectory, so the arm's end
// moves along the commanded line at no more than the commanded speed.
type streamPlanner struct {
	model       referenceframe.Model
	baseInWorld spatialmath.Pose
	worldInBase spatialmath.Pose
	follower    *jointFollower

	transPerSec float64
	rotPerSec   float64

	// Refuses a step that would bring the arm into a collision. Nil when the
	// collision check is off.
	checker *collisionChecker

	elapsed time.Duration
	// The reason the last active step commanded no motion, or nil.
	held error
}

func newStreamPlanner(
	model referenceframe.Model,
	seed []referenceframe.Input,
	endInWorld spatialmath.Pose,
	velMax, accMax, transPerSec, rotPerSec float64,
) (*streamPlanner, error) {
	endInBase, err := model.Transform(seed)
	if err != nil {
		return nil, fmt.Errorf("forward kinematics at the current joint positions: %w", err)
	}
	limits := model.DoF()
	lower, upper := make([]float64, len(limits)), make([]float64, len(limits))
	for i, limit := range limits {
		lower[i], upper[i] = limit.Min+ikJointLimitMarginRads, limit.Max-ikJointLimitMarginRads
	}
	baseInWorld := spatialmath.Compose(endInWorld, spatialmath.PoseInverse(endInBase))
	return &streamPlanner{
		model:       model,
		baseInWorld: baseInWorld,
		worldInBase: spatialmath.PoseInverse(baseInWorld),
		follower:    newJointFollower(seed, lower, upper, velMax, accMax),
		transPerSec: transPerSec,
		rotPerSec:   rotPerSec,
	}, nil
}

func (p *streamPlanner) point() arm.TrajectoryPoint {
	return arm.TrajectoryPoint{
		Time:      p.elapsed,
		Positions: append([]referenceframe.Input(nil), p.follower.pos...),
		Constraints: &arm.KinematicConstraints{
			Velocities:    append([]float64(nil), p.follower.vel...),
			Accelerations: append([]float64(nil), p.follower.acc...),
		},
	}
}

// step advances the trajectory by streamStep and returns the new point. While
// active is false, or while the commanded motion has no solution, the arm
// brakes to rest.
func (p *streamPlanner) step(vel [6]float64, active bool) arm.TrajectoryPoint {
	want := make([]float64, len(p.follower.pos))
	p.held = nil
	if active {
		if w, err := p.jointVelocities(vel); err != nil {
			p.held = err
		} else {
			want = w
		}
	}
	if p.checker != nil && p.held == nil && active {
		if err := p.wouldCollide(want); err != nil {
			p.held = err
			want = make([]float64, len(want))
		}
	}
	p.follower.step(want, streamStep.Seconds())
	p.elapsed += streamStep
	return p.point()
}

// wouldCollide returns an error when a step at the wanted joint velocities
// leads into a collision: at the joint positions that the step reaches, or at
// the joint positions where the arm comes to rest if it brakes from there.
// The second check is what lets a later step still brake in time. Each step
// checks two joint configurations and nothing between them, so an obstacle
// thinner than the distance that the arm covers in one step can be missed.
func (p *streamPlanner) wouldCollide(want []float64) error {
	h := streamStep.Seconds()
	trial := p.follower.clone()
	trial.step(want, h)
	if err := p.checker.check(p.follower.pos, trial.pos); err != nil {
		return err
	}
	fastest := 0.0
	for _, v := range trial.vel {
		fastest = math.Max(fastest, math.Abs(v))
	}
	if fastest == 0 {
		return nil
	}
	// Braking takes the time to shed the fastest joint's velocity, and four
	// steps more for the acceleration to turn around and to fade.
	brakeTime := fastest/(followerAccHeadroom*p.follower.accMax) + 4*h
	rest := make([]float64, len(trial.pos))
	for i := range rest {
		rest[i] = trial.pos[i] + trial.vel[i]*brakeTime/2
	}
	return p.checker.check(p.follower.pos, rest)
}

// jointVelocities returns the joint velocities that move the arm's end by one
// step of the commanded motion.
func (p *streamPlanner) jointVelocities(vel [6]float64) ([]float64, error) {
	endInBase, err := p.model.Transform(p.follower.pos)
	if err != nil {
		return nil, fmt.Errorf("forward kinematics at the commanded position: %w", err)
	}
	goal, err := applyDelta(spatialmath.Compose(p.baseInWorld, endInBase), p.deltaFor(vel))
	if err != nil {
		return nil, err
	}
	target, err := solveNear(p.model, p.follower.pos, spatialmath.Compose(p.worldInBase, goal))
	if err != nil {
		return nil, err
	}
	want := make([]float64, len(target))
	for i := range target {
		want[i] = (target[i] - p.follower.pos[i]) / streamStep.Seconds()
	}
	return want, nil
}

// deltaFor returns the commanded motion of the arm's end in one step. The
// translation and the rotation are each scaled so that a deflection on several
// axes at once does not exceed the configured speed.
func (p *streamPlanner) deltaFor(vel [6]float64) poseDeltaStep {
	unit := func(v r3.Vector) r3.Vector {
		if n := v.Norm(); n > 1 {
			return v.Mul(1 / n)
		}
		return v
	}
	h := streamStep.Seconds()
	t := unit(r3.Vector{X: vel[0], Y: vel[1], Z: vel[2]}).Mul(p.transPerSec * h)
	r := unit(r3.Vector{X: vel[3], Y: vel[4], Z: vel[5]}).Mul(p.rotPerSec * h)
	return poseDeltaStep{X: t.X, Y: t.Y, Z: t.Z, RX: r.X, RY: r.Y, RZ: r.Z}
}

func (p *streamPlanner) atRest() bool {
	return p.follower.atRest()
}

// finalPoint returns the point that ends the trajectory at rest. Call it only
// when atRest reports true.
func (p *streamPlanner) finalPoint() arm.TrajectoryPoint {
	p.follower.settle()
	p.elapsed += streamStep
	return p.point()
}

// streamSession is one streamed move, from the first deflection until the arm
// is at rest again.
type streamSession struct {
	cancel context.CancelFunc
	done   chan struct{}
}

// streamedVelocities returns the axis values that the streamed path acts on.
// An axis inside the deadband counts as zero. All axes count as zero when no
// axis event has arrived for inputTimeout, because the input controller, or
// the connection to it, may have stopped while an axis was deflected.
func (j *jog) streamedVelocities() [6]float64 {
	if j.inputTimeout > 0 && time.Since(time.Unix(0, j.lastInputAt.Load())) > j.inputTimeout {
		return [6]float64{}
	}
	vel := j.currentVelocities()
	for i, v := range vel {
		if math.Abs(v) <= j.deadband {
			vel[i] = 0
		}
	}
	return vel
}

// tickStreamed starts a streamed move when the input is deflected and none is
// running. The session's own goroutine follows the input from there. After a
// failed move, no move starts until every axis has been back inside the
// deadband.
func (j *jog) tickStreamed() {
	neutral := !j.anyAxisAboveDeadband(j.currentVelocities())
	j.moveMu.Lock()
	if neutral {
		j.needNeutral = false
	}
	blocked := j.session != nil || j.needNeutral || time.Now().Before(j.errorUntil)
	j.moveMu.Unlock()
	if blocked || j.streamedVelocities() == [6]float64{} {
		return
	}

	planner, err := j.newSessionPlanner(j.cancelCtx)
	if err != nil {
		j.sessionFailed(fmt.Errorf("streamed move not started: %w", err), false)
		return
	}

	ctx, cancel := context.WithCancel(j.cancelCtx)
	s := &streamSession{cancel: cancel, done: make(chan struct{})}
	j.moveMu.Lock()
	j.session = s
	j.moveMu.Unlock()

	j.wg.Add(1)
	go func() {
		defer j.wg.Done()
		defer cancel()
		err := j.runStream(ctx, planner)
		if err != nil {
			j.sessionFailed(fmt.Errorf("streamed move failed; the arm was stopped: %w", err), true)
		}
		j.moveMu.Lock()
		j.session = nil
		j.moveMu.Unlock()
		close(s.done)
	}()
}

// sessionFailed records a failed streamed move. The next move waits for the
// cooldown and for the input to return to neutral. With disengage set, the
// service also stops, as it does on the stop command, and the operator has to
// start it again.
func (j *jog) sessionFailed(err error, disengage bool) {
	if j.cancelCtx.Err() != nil {
		return
	}
	j.logger.CWarnw(j.cancelCtx, err.Error(), "stopped_until_start", disengage)
	j.moveMu.Lock()
	j.errorUntil = time.Now().Add(errorCooldown)
	j.needNeutral = true
	j.lastError = err.Error()
	j.moveMu.Unlock()
	if disengage {
		j.engaged.Store(false)
	}
}

func (j *jog) newSessionPlanner(ctx context.Context) (*streamPlanner, error) {
	cmdCtx, cancel := context.WithTimeout(ctx, commandTimeout)
	defer cancel()
	seed, err := j.arm.JointPositions(cmdCtx, nil)
	if err != nil {
		return nil, fmt.Errorf("read joint positions: %w", err)
	}
	endInWorld, err := j.armPoseInWorld(cmdCtx)
	if err != nil {
		return nil, fmt.Errorf("read current pose: %w", err)
	}
	p, err := newStreamPlanner(j.kinematic, seed, endInWorld,
		j.streamVelMaxRads, j.streamAccMaxRads, j.transPerSec, j.rotPerSec)
	if err != nil {
		return nil, err
	}
	if j.frameSystem != nil {
		p.checker, err = newCollisionChecker(cmdCtx, j.frameSystem, j.armName, seed)
		if err != nil {
			return nil, fmt.Errorf("set up the collision check: %w", err)
		}
	}
	return p, nil
}

// jointSample is one reading of the arm's joint positions, or the error that
// the reading failed with, and the time of the reading.
type jointSample struct {
	at     time.Time
	joints []referenceframe.Input
	err    error
}

// sampleJoints reads the arm's joint positions every streamSampleInterval and
// sends each reading on out, until ctx is done.
func (j *jog) sampleJoints(ctx context.Context, out chan<- jointSample) {
	ticker := time.NewTicker(streamSampleInterval)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		asked := time.Now()
		readCtx, cancel := context.WithTimeout(ctx, streamSampleTimeout)
		joints, err := j.arm.JointPositions(readCtx, nil)
		cancel()
		if ctx.Err() != nil {
			return
		}
		select {
		case out <- jointSample{at: asked.Add(time.Since(asked) / 2), joints: joints, err: err}:
		case <-ctx.Done():
			return
		}
	}
}

// armProgress estimates the trajectory time that the arm has reached. The arm
// does not report it, so armProgress finds the sent point nearest to each
// reading of the arm's joint positions. The estimate never moves back, and
// between readings it moves forward no faster than the clock.
type armProgress struct {
	// When the arm received the first point.
	zero time.Time
	// The points sent, from the one the arm has reached onward.
	points []arm.TrajectoryPoint
	// The trajectory time of points[0], and when the arm was read there.
	reached   time.Duration
	reachedAt time.Time
}

func (a *armProgress) start(now time.Time) {
	a.zero, a.reachedAt = now, now
}

func (a *armProgress) add(batch []arm.TrajectoryPoint) {
	a.points = append(a.points, batch...)
}

// estimate returns the trajectory time that the arm has reached by now if it
// has run at full speed since the last reading.
func (a *armProgress) estimate(now time.Time) time.Duration {
	return min(now.Sub(a.zero), a.reached+now.Sub(a.reachedAt))
}

// lag returns how far the arm was behind the trajectory's clock at the time
// of the last reading.
func (a *armProgress) lag() time.Duration {
	return a.reachedAt.Sub(a.zero) - a.reached
}

// observe moves the estimate to the point nearest to the reading, among the
// points that the arm can have reached since the last reading. It returns the
// distance of the worst joint from that point in radians. Where the
// trajectory holds still, or doubles back, several points are equally near,
// and observe takes the latest: an estimate that runs ahead of the arm stalls
// at the next reading, but one that runs behind would starve the arm of
// points.
func (a *armProgress) observe(sample jointSample) float64 {
	latest := a.reached + sample.at.Sub(a.reachedAt) + streamSampleJitter
	dist := make([]float64, 0, len(a.points))
	best := math.Inf(1)
	for _, pt := range a.points {
		if pt.Time > latest {
			break
		}
		worst := 0.0
		for i, q := range pt.Positions {
			worst = math.Max(worst, math.Abs(q-sample.joints[i]))
		}
		dist = append(dist, worst)
		best = math.Min(best, worst)
	}
	at := len(dist) - 1
	for dist[at] > best+streamMatchTieRads {
		at--
	}
	a.points = a.points[at:]
	a.reached, a.reachedAt = a.points[0].Time, sample.at
	return dist[at]
}

// runStream streams one move to the arm and returns when the arm has finished
// it. The arm executes points as it receives them and faults when it runs out
// of points before the stream is closed, so runStream keeps the arm supplied
// with points up to streamRunway ahead of the trajectory time that the arm has
// reached, including while the arm holds still. It closes the stream once the
// input is idle and the trajectory is at rest. When runStream returns an error
// it has stopped the arm.
//
// An arm that runs slower than the trajectory's clock, as a Universal Robots
// arm does with its speed slider below 100%, executes every point late. If
// runStream sent points by the clock, they would queue up in the arm, and the
// arm would keep moving after the input is released. runStream therefore
// measures the supply against armProgress, which follows the arm's joint
// positions, so the arm never has more than streamRunway and the motion of
// one sampling interval left to execute. It ends the move with an error when
// the arm is more than streamMaxLag behind the clock, when the arm is not on
// the trajectory, and when the joint positions cannot be read.
//
// The pacing follows RDK's streaming coordinator and teleop chaser
// (go.viam.com/rdk/services/motion/builtin/streaming and .../teleop).
func (j *jog) runStream(ctx context.Context, p *streamPlanner) (err error) {
	rpcCtx, cancelRPC := context.WithCancel(ctx)
	samples := make(chan jointSample)
	samplerDone := make(chan struct{})
	go func() {
		defer close(samplerDone)
		j.sampleJoints(rpcCtx, samples)
	}()
	defer func() {
		cancelRPC()
		<-samplerDone
	}()
	batches := make(chan []arm.TrajectoryPoint)
	responses := make(chan arm.Response)
	rpcDone := make(chan struct{})
	var rpcErr error
	go func() {
		rpcErr = j.arm.MoveThroughJointPositionsStreamed(rpcCtx, batches, responses, nil)
		close(responses)
		close(rpcDone)
	}()
	go func() {
		for range responses {
		}
	}()

	defer func() {
		if err != nil {
			cancelRPC()
		}
		close(batches)
		select {
		case <-rpcDone:
			if err == nil && rpcErr != nil {
				err = fmt.Errorf("arm did not finish the stream: %w", rpcErr)
			}
		case <-time.After(streamCloseTimeout):
			cancelRPC()
			<-rpcDone
			err = errors.Join(err, errors.New("arm did not report the end of the stream"))
		}
		if err == nil {
			return
		}
		stopCtx, cancelStop := context.WithTimeout(context.WithoutCancel(ctx), streamStopArmTimeout)
		defer cancelStop()
		if stopErr := j.arm.Stop(stopCtx, nil); stopErr != nil {
			err = errors.Join(err, fmt.Errorf("stop arm: %w", stopErr))
		}
	}()

	ticker := time.NewTicker(streamStep)
	defer ticker.Stop()

	var (
		progress      armProgress
		sentUpTo      time.Duration
		sentAny       bool
		failedSamples int
		lastSample    time.Time
		lastWarn      time.Time
	)
	for {
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-rpcDone:
			return endedEarly(rpcErr)
		case sample := <-samples:
			if !sentAny || sample.at.Before(progress.zero) {
				continue
			}
			lastSample = time.Now()
			if sample.err != nil {
				failedSamples++
				if failedSamples == 1 {
					j.logger.CWarnw(ctx, "reading the arm's joint positions failed during a streamed move", "err", sample.err)
				}
				if failedSamples >= streamMaxFailedSamples {
					return fmt.Errorf("reading the arm's joint positions failed %d times in a row: %w",
						failedSamples, sample.err)
				}
				continue
			}
			failedSamples = 0
			if off := progress.observe(sample); off > streamOffTrajectoryRads {
				return fmt.Errorf("arm is %.1f deg away from the trajectory", utils.RadToDeg(off))
			}
			if lag := progress.lag(); lag > j.streamMaxLag {
				return fmt.Errorf("arm is %d ms behind the trajectory; is it running below full speed?",
					lag.Milliseconds())
			}
			continue
		case <-ticker.C:
		}

		vel := j.streamedVelocities()
		active := j.engaged.Load() && vel != [6]float64{}
		if !sentAny && !active {
			return nil
		}

		var runway time.Duration
		if sentAny {
			if quiet := time.Since(lastSample); quiet > streamSampleInterval+streamMaxFailedSamples*streamSampleTimeout {
				return fmt.Errorf("no reading of the arm's joint positions for %d ms", quiet.Milliseconds())
			}
			runway = max(0, sentUpTo-progress.estimate(time.Now()))
		}

		var batch []arm.TrajectoryPoint
		if !sentAny {
			batch = append(batch, p.point())
		}
		finished := false
		for runway < j.streamRunway && len(batch) < streamMaxBatch {
			if !active && p.atRest() {
				batch = append(batch, p.finalPoint())
				finished = true
				break
			}
			batch = append(batch, p.step(vel, active))
			sentUpTo += streamStep
			runway += streamStep
		}
		if p.held != nil && time.Since(lastWarn) > streamWarnInterval {
			lastWarn = time.Now()
			j.logger.CWarnw(ctx, "the arm is held at rest", "err", p.held)
		}

		if len(batch) > 0 {
			select {
			case batches <- batch:
			case <-rpcDone:
				return endedEarly(rpcErr)
			case <-ctx.Done():
				return ctx.Err()
			}
			if !sentAny {
				sentAny = true
				lastSample = time.Now()
				progress.start(lastSample)
			}
			progress.add(batch)
		}
		if finished {
			return nil
		}
	}
}

// streamStopTimeout is the time the arm needs to brake from the velocity cap,
// with a margin.
func (j *jog) streamStopTimeout() time.Duration {
	brake := j.streamVelMaxRads / j.streamAccMaxRads
	return time.Duration(brake*float64(time.Second)) + streamStopMargin
}

func endedEarly(rpcErr error) error {
	if rpcErr == nil {
		return errors.New("arm ended the stream while it was open")
	}
	return fmt.Errorf("arm ended the stream while it was open: %w", rpcErr)
}

// stopStream brakes the running streamed move to rest and returns once the arm
// has finished it. The caller has already cleared engaged, which makes the
// session treat the input as idle.
func (j *jog) stopStream(ctx context.Context) {
	j.moveMu.Lock()
	s := j.session
	j.moveMu.Unlock()
	if s == nil {
		return
	}
	select {
	case <-s.done:
		return
	case <-ctx.Done():
	case <-time.After(j.streamStopTimeout()):
		j.logger.CWarn(ctx, "streamed move did not come to rest in time; stopping the arm")
	}
	s.cancel()
	<-s.done
}
