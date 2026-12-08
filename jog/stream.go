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

	// How often the service compares the arm's joint positions with the
	// trajectory, and the smallest distance between them that ends the move.
	streamTrackInterval   = 100 * time.Millisecond
	streamTrackMinTolRads = 2 * math.Pi / 180
	streamTrackHistory    = 3 * time.Second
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
	p.follower.step(want, streamStep.Seconds())
	p.elapsed += streamStep
	return p.point()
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

// tickStreamed starts a streamed move when the input is deflected and none is
// running. The session's own goroutine follows the input from there.
func (j *jog) tickStreamed() {
	if !j.anyAxisAboveDeadband(j.currentVelocities()) {
		return
	}
	j.moveMu.Lock()
	busy := j.session != nil || time.Now().Before(j.errorUntil)
	j.moveMu.Unlock()
	if busy {
		return
	}

	planner, err := j.newSessionPlanner(j.cancelCtx)
	if err != nil {
		j.logger.CWarnw(j.cancelCtx, "streamed move not started", "err", err)
		j.moveMu.Lock()
		j.errorUntil = time.Now().Add(errorCooldown)
		j.moveMu.Unlock()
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
		if err != nil && j.cancelCtx.Err() == nil {
			j.logger.CWarnw(j.cancelCtx, "streamed move failed; the arm was stopped", "err", err)
		}
		j.moveMu.Lock()
		j.session = nil
		if err != nil {
			j.errorUntil = time.Now().Add(errorCooldown)
		}
		j.moveMu.Unlock()
		close(s.done)
	}()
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
	return newStreamPlanner(j.kinematic, seed, endInWorld,
		j.streamVelMaxRads, j.streamAccMaxRads, j.transPerSec, j.rotPerSec)
}

// jointSample is the arm's joint positions and the time they were read.
type jointSample struct {
	at     time.Time
	joints []referenceframe.Input
}

// sampleJoints reads the arm's joint positions every streamTrackInterval and
// offers each reading on out, until ctx is done.
func (j *jog) sampleJoints(ctx context.Context, out chan<- jointSample) {
	ticker := time.NewTicker(streamTrackInterval)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		asked := time.Now()
		readCtx, cancel := context.WithTimeout(ctx, streamTrackInterval)
		joints, err := j.arm.JointPositions(readCtx, nil)
		cancel()
		if err != nil {
			continue
		}
		select {
		case out <- jointSample{at: asked.Add(time.Since(asked) / 2), joints: joints}:
		default:
		}
	}
}

// trackingError returns how far, in radians, the worst joint of the sample is
// from the point of sent that the arm should have reached at the sample's
// time. zero is the time at which the arm started on the first point.
func trackingError(sent []arm.TrajectoryPoint, zero time.Time, sample jointSample) float64 {
	index := int((sample.at.Sub(zero) - sent[0].Time + streamStep/2) / streamStep)
	index = max(0, min(len(sent)-1, index))
	worst := 0.0
	for i, q := range sent[index].Positions {
		worst = math.Max(worst, math.Abs(q-sample.joints[i]))
	}
	return worst
}

// runStream streams one move to the arm and returns when the arm has finished
// it. The arm executes points as it receives them and faults when it runs out
// of points before the stream is closed, so runStream keeps the arm supplied
// with points up to streamRunway ahead of the time it estimates the arm has
// reached, including while the arm holds still. It closes the stream once the
// input is idle and the trajectory is at rest. When runStream returns an error
// it has stopped the arm.
//
// The arm does not report how far it has executed. An arm that runs slower
// than the trajectory's clock, as a Universal Robots arm does with its speed
// slider below 100%, would queue points and keep moving after the input is
// released. runStream therefore compares the arm's joint positions with the
// trajectory, and ends the move with an error when the arm falls behind.
//
// The pacing follows RDK's streaming coordinator and teleop chaser
// (go.viam.com/rdk/services/motion/builtin/streaming and .../teleop).
func (j *jog) runStream(ctx context.Context, p *streamPlanner) (err error) {
	rpcCtx, cancelRPC := context.WithCancel(ctx)
	samples := make(chan jointSample, 1)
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
		armClockZero time.Time
		sentUpTo     time.Duration
		sentAny      bool
		lastWarn     time.Time
		sent         []arm.TrajectoryPoint
	)
	// The distance that a joint covers at the velocity cap in the allowed lag.
	trackTol := math.Max(streamTrackMinTolRads, j.streamVelMaxRads*j.streamMaxLag.Seconds())
	for {
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-rpcDone:
			return endedEarly(rpcErr)
		case sample := <-samples:
			if !sentAny {
				continue
			}
			if off := trackingError(sent, armClockZero, sample); off > trackTol {
				return fmt.Errorf("arm is %.1f deg away from the trajectory; is it running below full speed?",
					utils.RadToDeg(off))
			}
			continue
		case <-ticker.C:
		}

		vel := j.currentVelocities()
		active := j.engaged.Load() && j.anyAxisAboveDeadband(vel)
		if !sentAny && !active {
			return nil
		}

		var runway time.Duration
		if sentAny {
			runway = sentUpTo - time.Since(armClockZero)
		}
		if runway < 0 {
			armClockZero = armClockZero.Add(-runway)
			runway = 0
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
			j.logger.CWarnw(ctx, "commanded motion has no solution; the arm is held at rest", "err", p.held)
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
				armClockZero = time.Now()
			}
			sent = append(sent, batch...)
			if keep := int(streamTrackHistory / streamStep); len(sent) > 2*keep {
				sent = append([]arm.TrajectoryPoint(nil), sent[len(sent)-keep:]...)
			}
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
