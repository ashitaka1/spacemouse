package jog

import (
	"context"
	"errors"
	"fmt"
	"math"
	"strings"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/utils"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/status"
)

const (
	defaultStreamedMaxJointVelDegsPerSec  = 30.0
	defaultStreamedMaxJointAccDegsPerSec2 = 60.0
	defaultStreamedRunwayMs               = 100.0
	minStreamedRunwayMs                   = 20.0
	defaultStreamedMaxLagMs               = 200.0
	defaultStreamedStartAllowanceMs       = 500.0
	defaultStreamedCollisionMarginMM      = 10.0

	// After construction, how long the input has to stay neutral before a
	// move can start. It is longer than the interval at which the spacemouse
	// controller repeats a held axis value, so a deflection that the user
	// holds through a rebuild of the service shows up within it.
	streamNeutralSettle = 300 * time.Millisecond

	// Spacing of the trajectory points in time.
	streamStep     = 10 * time.Millisecond
	streamMaxBatch = 50

	// Time allowed for a stop beyond the time the arm needs to brake from the
	// velocity cap.
	streamStopMargin     = 2 * time.Second
	streamCloseTimeout   = 5 * time.Second
	streamStopArmTimeout = 5 * time.Second
	// How long the service waits for a streamed call or a joint reading to
	// return after it has cancelled them.
	streamAbandonTimeout = 2 * time.Second
	streamWarnInterval   = time.Second
	// How long after its first batch the arm can still refuse a stream
	// because another client's move is running. It assumes a round trip to
	// the arm well under 200 ms. Over a slower link, such as a remote part
	// reached over WebRTC, a refusal can arrive after the window; the service
	// then takes it for a failure of its own stream and stops the arm, which
	// ends the other client's move.
	streamRefusalWindow = 200 * time.Millisecond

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
	// A reading this far from the first point shows that the arm has started
	// on the trajectory. It is above the noise of a joint reading.
	streamStartedRads = 0.2 * math.Pi / 180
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
	frames      jogFrames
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
	operatorInBase spatialmath.Orientation,
	pivotInEnd spatialmath.Pose,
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
		frames:      newJogFrames(baseInWorld, operatorInBase, pivotInEnd),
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
// checks two joint configurations and nothing between them. The checker's
// margin on both sides of an obstacle is what keeps a thin obstacle from
// falling between the configurations of consecutive steps.
func (p *streamPlanner) wouldCollide(want []float64) error {
	h := streamStep.Seconds()
	trial := p.follower.clone()
	trial.step(want, h)
	if err := p.checker.check(trial.pos); err != nil {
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
	return p.checker.check(rest)
}

// jointVelocities returns the joint velocities that move the arm's end by one
// step of the commanded motion.
func (p *streamPlanner) jointVelocities(vel [6]float64) ([]float64, error) {
	endInBase, err := p.model.Transform(p.follower.pos)
	if err != nil {
		return nil, fmt.Errorf("forward kinematics at the commanded position: %w", err)
	}
	end := spatialmath.Compose(p.baseInWorld, endInBase)
	d := p.deltaFor(vel)
	// The tilts and the twist turn about axes that are not orthogonal unless
	// the tool points straight down, so their sum is capped here.
	if turned, most := utils.RadToDeg(jogRotation(end, p.frames, d).Norm()), p.rotPerSec*streamStep.Seconds(); turned > most {
		d.RX, d.RY, d.RZ = d.RX*most/turned, d.RY*most/turned, d.RZ*most/turned
	}
	goal := applyJog(end, p.frames, d)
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
// An axis inside the deadband counts as zero. So does an axis whose last
// event is older than inputTimeout, because the input controller, or the
// connection to it, may have stopped while the axis was deflected.
func (j *jog) streamedVelocities() [6]float64 {
	vel := j.currentVelocities()
	now := time.Since(j.epoch)
	for i, v := range vel {
		stale := j.inputTimeout > 0 && now-time.Duration(j.lastInputAt[i].Load()) > j.inputTimeout
		if stale || math.Abs(v) <= j.deadband {
			vel[i] = 0
		}
	}
	return vel
}

// tickStreamed starts a streamed move when the input is deflected and none is
// running. The session's own goroutine follows the input from there. After a
// failed move, after construction and after the start command, no move starts
// until every axis has been inside the deadband.
func (j *jog) tickStreamed() {
	neutral := !j.anyAxisAboveDeadband(j.currentVelocities())
	j.moveMu.Lock()
	if neutral && !time.Now().Before(j.neutralAfter) {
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
	j.lastError = ""
	j.moveMu.Unlock()

	j.wg.Add(1)
	go func() {
		defer j.wg.Done()
		defer cancel()
		err := j.runStream(ctx, planner)
		var busy *armBusyError
		var notStarted *streamNotStartedError
		switch {
		case errors.As(err, &busy):
			j.sessionFailed(fmt.Errorf("the arm refused the streamed move and was not stopped: %w", err), false)
		case errors.As(err, &notStarted):
			j.sessionFailed(fmt.Errorf("streamed move ended before the arm received a point; the arm was not stopped: %w", err), false)
		case err != nil:
			// The arm ends the stream itself when something bumps it. The
			// operator is at the controls, so the service stays started and
			// the next move begins once the input has been neutral.
			var ended *armEndedError
			if errors.As(err, &ended) && rejectedAsInvalid(ended.rpcErr) {
				err = fmt.Errorf("%w; %s", err, j.limitsHint())
			}
			j.sessionFailed(fmt.Errorf("streamed move failed; the arm was stopped: %w", err), !errors.As(err, &ended))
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
	p, err := newStreamPlanner(j.kinematic, seed, endInWorld, j.operatorInBase, j.pivotInEnd(cmdCtx),
		j.streamVelMaxRads, j.streamAccMaxRads, j.transPerSec, j.rotPerSec)
	if err != nil {
		return nil, err
	}
	if j.frameSystem != nil {
		p.checker, err = newCollisionChecker(cmdCtx, j.frameSystem, j.armName, seed, j.collisionMarginMM)
		if err != nil {
			return nil, fmt.Errorf("set up the collision check: %w", err)
		}
		if err := j.noteCollisionGeometries(ctx, p.checker); err != nil {
			return nil, err
		}
	}
	return p, nil
}

// geometryCounts is how many geometries the collision check of a move found
// on the arm and standing still.
type geometryCounts struct{ moving, fixed int }

// noteCollisionGeometries records what the collision check of a new move
// sees, logs it when it differs from the move before, and returns an error
// when the check has nothing to check.
func (j *jog) noteCollisionGeometries(ctx context.Context, c *collisionChecker) error {
	counts := geometryCounts{moving: c.movingCount, fixed: len(c.fixed)}
	j.moveMu.Lock()
	changed := j.collisionGeometries == nil || *j.collisionGeometries != counts
	j.collisionGeometries = &counts
	j.moveMu.Unlock()
	if changed {
		j.logger.CInfow(ctx, "collision check read the frame system",
			"arm_geometries", counts.moving, "fixed_geometries", counts.fixed)
	}
	if counts.moving == 0 {
		return errors.New("the collision check found no geometry on the arm or mounted on it in the frame system; " +
			"give the arm a frame and a kinematics model with geometry, or set streamed_collision_check to false")
	}
	if counts.fixed == 0 && !j.allowEmptyWorld {
		return errors.New("the collision check found no geometry in the frame system beside the arm's; " +
			"add the obstacles to the machine's config, or set streamed_allow_empty_world to true")
	}
	return nil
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

	// The arm may take up to startAllowance to start on the trajectory
	// without that time counting as lag. started is set by the first reading
	// away from the first point, and startDelay is how late the arm was then.
	startAllowance time.Duration
	first          []referenceframe.Input
	started        bool
	startDelay     time.Duration
}

func (a *armProgress) start(now time.Time) {
	a.zero, a.reachedAt = now, now
}

func (a *armProgress) add(batch []arm.TrajectoryPoint) {
	if a.first == nil {
		a.first = batch[0].Positions
	}
	a.points = append(a.points, batch...)
}

// estimate returns the trajectory time that the arm has reached by now if it
// has run at full speed since the last reading.
func (a *armProgress) estimate(now time.Time) time.Duration {
	return min(now.Sub(a.zero), a.reached+now.Sub(a.reachedAt))
}

// behind returns how far the arm was behind the trajectory's clock at the time
// of the last reading, counted from when the first point was sent.
func (a *armProgress) behind() time.Duration {
	return a.reachedAt.Sub(a.zero) - a.reached
}

// lag returns behind less the time that the arm took to start. Until the arm
// has started, the whole start allowance is deducted, so an arm that never
// starts is behind by more than any bound once the allowance has passed.
func (a *armProgress) lag() time.Duration {
	if !a.started {
		return a.behind() - a.startAllowance
	}
	return a.behind() - a.startDelay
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
	if !a.started {
		for i, q := range sample.joints {
			a.started = a.started || math.Abs(q-a.first[i]) > streamStartedRads
		}
		if a.started {
			a.startDelay = max(0, min(a.behind(), a.startAllowance))
		}
	}
	return dist[at]
}

// runStream streams one move to the arm and returns when the arm has finished
// it. The arm executes points as it receives them and faults when it runs out
// of points before the stream is closed, so runStream keeps the arm supplied
// with points up to streamRunway ahead of the trajectory time that the arm has
// reached, including while the arm holds still. It closes the stream once the
// input is idle and the trajectory is at rest. When runStream returns an error
// it has stopped the arm, unless the error is an armBusyError: the arm then
// refused the move because another client is moving it, and a stop would
// cancel that client's move. The arm refuses a move within a round trip of
// its start, so runStream treats the error as a refusal only when the streamed
// call ended within streamRefusalWindow of the first batch. A stream that the
// arm has kept open longer is the service's own, and an error that ends it
// stops the arm whatever its message. Motion of the arm is no evidence either
// way, because the other client's move moves it too, so an error that
// runStream itself raises in the window, such as a joint reading off the
// trajectory, waits out the window for a refusal before it stops the arm.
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
		j.awaitCancelled(samplerDone, "joint reading")
	}()
	batches := make(chan []arm.TrajectoryPoint)
	responses := make(chan arm.Response)
	rpcDone := make(chan struct{})
	var (
		rpcErr     error
		rpcEndedAt time.Time
	)
	go func() {
		rpcErr = j.arm.MoveThroughJointPositionsStreamed(rpcCtx, batches, responses, nil)
		rpcEndedAt = time.Now()
		close(responses)
		close(rpcDone)
	}()
	go func() {
		for range responses {
		}
	}()

	// stopArm runs before any wait on the streamed call, so that a call that
	// does not return cannot delay the stop.
	stopArm := func() {
		cancelRPC()
		stopCtx, cancelStop := context.WithTimeout(context.WithoutCancel(ctx), streamStopArmTimeout)
		defer cancelStop()
		if stopErr := j.arm.Stop(stopCtx, nil); stopErr != nil {
			err = errors.Join(err, fmt.Errorf("stop arm: %w", stopErr))
		}
	}
	var (
		progress      = armProgress{startAllowance: j.startAllowance}
		sentUpTo      time.Duration
		sentAny       bool
		failedSamples int
		lastSample    time.Time
		lastWarn      time.Time
	)
	// refusalDeadline is when a refusal of the stream would have arrived by.
	refusalDeadline := time.Now().Add(streamRefusalWindow)
	// refusedByArm reports whether the arm ended the stream with a refusal
	// before refusalDeadline, or before it received a batch: such a call ran
	// nothing of the service's, whatever the time it took. Call it only after
	// rpcDone is closed.
	refusedByArm := func() bool {
		return refused(rpcErr) && (!sentAny || rpcEndedAt.Before(refusalDeadline))
	}
	defer func() {
		var busy *armBusyError
		if err != nil && !sentAny && !errors.As(err, &busy) {
			err = &streamNotStartedError{err: err}
		}
		var notStarted *streamNotStartedError
		if errors.As(err, &notStarted) {
			close(batches)
			j.awaitCancelled(rpcDone, "streamed move")
			return
		}
		if err != nil && !errors.As(err, &busy) {
			select {
			case <-rpcDone:
			case <-time.After(time.Until(refusalDeadline)):
			}
			select {
			case <-rpcDone:
				if refusedByArm() {
					err = &armBusyError{rpcErr: rpcErr}
				}
			default:
			}
		}
		if errors.As(err, &busy) {
			close(batches)
			j.awaitCancelled(rpcDone, "streamed move")
			return
		}
		if err != nil {
			stopArm()
			close(batches)
			j.awaitCancelled(rpcDone, "streamed move")
			return
		}
		close(batches)
		select {
		case <-rpcDone:
			switch {
			case refusedByArm():
				err = &armBusyError{rpcErr: rpcErr}
			case rpcErr != nil && !sentAny:
				err = &streamNotStartedError{err: rpcErr}
			case rpcErr != nil:
				err = fmt.Errorf("arm did not finish the stream: %w", rpcErr)
				stopArm()
			}
		case <-time.After(streamCloseTimeout):
			err = errors.New("arm did not report the end of the stream")
			if !sentAny {
				err = &streamNotStartedError{err: err}
				cancelRPC()
			} else {
				stopArm()
			}
			j.awaitCancelled(rpcDone, "streamed move")
		}
	}()

	ticker := time.NewTicker(streamStep)
	defer ticker.Stop()

	for {
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-rpcDone:
			return endedEarly(rpcErr, refusedByArm())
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
				return endedEarly(rpcErr, refusedByArm())
			case <-ctx.Done():
				return ctx.Err()
			}
			if !sentAny {
				sentAny = true
				lastSample = time.Now()
				progress.start(lastSample)
				refusalDeadline = lastSample.Add(streamRefusalWindow)
			}
			progress.add(batch)
		}
		if finished {
			return nil
		}
	}
}

// awaitCancelled waits for a call that the service has cancelled to return.
// It gives up after streamAbandonTimeout, so that a call that ignores the
// cancellation cannot hold up a stop.
func (j *jog) awaitCancelled(done <-chan struct{}, what string) {
	select {
	case <-done:
	case <-time.After(streamAbandonTimeout):
		j.logger.CWarnf(j.cancelCtx, "the arm's %s did not return after it was cancelled", what)
	}
}

// streamStopTimeout is the time the arm needs to brake from the velocity cap,
// with a margin.
func (j *jog) streamStopTimeout() time.Duration {
	brake := j.streamVelMaxRads / j.streamAccMaxRads
	return time.Duration(brake*float64(time.Second)) + streamStopMargin
}

// armEndedError reports that the arm ended a streamed move that the service
// still had open.
type armEndedError struct{ rpcErr error }

func (e *armEndedError) Error() string {
	if e.rpcErr == nil {
		return "arm ended the stream while it was open"
	}
	return "arm ended the stream while it was open: " + e.rpcErr.Error()
}

func (e *armEndedError) Unwrap() error { return e.rpcErr }

// streamNotStartedError reports that a streamed move ended before the arm had
// received a point of it. The arm ran nothing of the move, so the service does
// not stop it: a stop could end another client's move.
type streamNotStartedError struct{ err error }

func (e *streamNotStartedError) Error() string { return e.err.Error() }

func (e *streamNotStartedError) Unwrap() error { return e.err }

// armBusyError reports that the arm refused a streamed move because another
// command was already moving it.
type armBusyError struct{ rpcErr error }

func (e *armBusyError) Error() string {
	return "another client's move is running: " + e.rpcErr.Error()
}

func (e *armBusyError) Unwrap() error { return e.rpcErr }

// actuationInProgress is the message of the error, gRPC status Internal, with
// which the arm refuses a move while another client's move is running. The
// message is the only part of the error that identifies the refusal; a typed
// error or a distinct status code has been asked of the Universal Robots
// module (raised upstream: pending).
const actuationInProgress = "an actuation is already in progress"

// refused reports whether the error says that the arm refused a move because
// another client's move was running.
// rejectedAsInvalid reports whether the arm rejected the stream as invalid.
// A UR arm does so when a point of the stream needs a joint speed or
// acceleration past the arm's own limits, which it does not report.
func rejectedAsInvalid(rpcErr error) bool {
	return rpcErr != nil && status.Code(rpcErr) == codes.InvalidArgument
}

// limitsHint names the service's streamed limits and the arm's settings that
// they must stay under.
func (j *jog) limitsHint() string {
	return fmt.Sprintf("the arm rejects a stream whose joint speed or acceleration exceeds its own limits, so set streamed_max_joint_vel_degs_per_sec (now %.0f) and streamed_max_joint_acc_degs_per_sec2 (now %.0f) below the arm's speed_degs_per_sec and acceleration_degs_per_sec2",
		utils.RadToDeg(j.streamVelMaxRads), utils.RadToDeg(j.streamAccMaxRads))
}

func refused(rpcErr error) bool {
	return rpcErr != nil && strings.Contains(rpcErr.Error(), actuationInProgress)
}

func endedEarly(rpcErr error, refusedByArm bool) error {
	if refusedByArm {
		return &armBusyError{rpcErr: rpcErr}
	}
	return &armEndedError{rpcErr: rpcErr}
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
	select {
	case <-s.done:
	case <-time.After(streamStopArmTimeout + 3*streamAbandonTimeout):
		j.logger.CWarn(ctx, "streamed move did not end after it was cancelled")
	}
}
