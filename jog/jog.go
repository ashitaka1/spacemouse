// Package jog jogs an arm's end effector from an input_controller's six absolute axes.
package jog

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/components/input"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/utils"
)

// Model is the registered Viam model.
var Model = resource.NewModel("viam", "spacemouse", "jog")

const (
	defaultDeadband              = 0.05
	defaultTranslationMMPerSec   = 150.0
	defaultRotationDegPerSec     = 30.0
	defaultTickHz                = 50.0
	defaultMaxJointVelDegsPerSec = 90.0
	defaultMotionName            = "motion"
	defaultGripperButton         = "ButtonMenu"
	defaultInputTimeoutMs        = 300.0

	posDeadbandMM  = 1.0
	rotDeadbandDeg = 1.0
	commandTimeout = 500 * time.Millisecond
	errorCooldown  = 1 * time.Second

	// Cap virtual-goal lag so release-to-stop stays within these bounds.
	maxLagMM  = 50.0
	maxLagDeg = 20.0

	parkDrainTimeout = 500 * time.Millisecond
	parkDrainPoll    = 5 * time.Millisecond
)

// Config wires an arm to an input_controller.
type Config struct {
	ArmName    string `json:"arm"`
	InputName  string `json:"input_controller"`
	MotionName string `json:"motion,omitempty"`

	// Optional gripper toggled by button press (defaults to ButtonMenu).
	GripperName   string `json:"gripper,omitempty"`
	GripperButton string `json:"gripper_button,omitempty"`

	// OperatorPosition is where the operator stands: "behind" the arm, looking
	// the way it faces, or in "front" of it, facing it.
	OperatorPosition string `json:"operator_position,omitempty"`

	Deadband              *float64 `json:"deadband,omitempty"`
	TranslationMMPerSec   *float64 `json:"translation_mm_per_sec,omitempty"`
	RotationDegPerSec     *float64 `json:"rotation_deg_per_sec,omitempty"`
	TickHz                *float64 `json:"tick_hz,omitempty"`
	MaxJointVelDegsPerSec *float64 `json:"max_joint_vel_degs_per_sec,omitempty"`
	AutoStart             *bool    `json:"auto_start,omitempty"`

	// Streamed selects driving the arm with one continuous streamed move per
	// jog instead of the motion service's teleop pipeline.
	Streamed                       *bool    `json:"streamed,omitempty"`
	StreamedMaxJointVelDegsPerSec  *float64 `json:"streamed_max_joint_vel_degs_per_sec,omitempty"`
	StreamedMaxJointAccDegsPerSec2 *float64 `json:"streamed_max_joint_acc_degs_per_sec2,omitempty"`
	StreamedRunwayMs               *float64 `json:"streamed_runway_ms,omitempty"`
	StreamedMaxLagMs               *float64 `json:"streamed_max_lag_ms,omitempty"`
	StreamedCollisionCheck         *bool    `json:"streamed_collision_check,omitempty"`
	StreamedCollisionMarginMM      *float64 `json:"streamed_collision_margin_mm,omitempty"`
	StreamedAllowEmptyWorld        *bool    `json:"streamed_allow_empty_world,omitempty"`
	StreamedStartAllowanceMs       *float64 `json:"streamed_start_allowance_ms,omitempty"`
	// InputTimeoutMs is how long the streamed path keeps acting on the axis
	// values after the last axis event. Zero turns the timeout off.
	InputTimeoutMs *float64 `json:"input_timeout_ms,omitempty"`
}

// Validate returns the deps the service requires.
func (c *Config) Validate(path string) ([]string, []string, error) {
	if c.ArmName == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "arm")
	}
	if c.InputName == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "input_controller")
	}
	for name, value := range map[string]*float64{
		"streamed_max_joint_vel_degs_per_sec":  c.StreamedMaxJointVelDegsPerSec,
		"streamed_max_joint_acc_degs_per_sec2": c.StreamedMaxJointAccDegsPerSec2,
		"streamed_max_lag_ms":                  c.StreamedMaxLagMs,
		"streamed_collision_margin_mm":         c.StreamedCollisionMarginMM,
	} {
		if value != nil && *value <= 0 {
			return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("%s must be positive", name))
		}
	}
	if _, err := parseOperatorPosition(c.OperatorPosition); err != nil {
		return nil, nil, resource.NewConfigValidationError(path, err)
	}
	if c.InputTimeoutMs != nil && *c.InputTimeoutMs < 0 {
		return nil, nil, resource.NewConfigValidationError(path, errors.New("input_timeout_ms must not be negative"))
	}
	if c.StreamedStartAllowanceMs != nil && *c.StreamedStartAllowanceMs < 0 {
		return nil, nil, resource.NewConfigValidationError(path,
			errors.New("streamed_start_allowance_ms must not be negative"))
	}
	if c.StreamedRunwayMs != nil && *c.StreamedRunwayMs < minStreamedRunwayMs {
		return nil, nil, resource.NewConfigValidationError(path,
			fmt.Errorf("streamed_runway_ms must be at least %v", minStreamedRunwayMs))
	}
	motionName := c.MotionName
	if motionName == "" {
		motionName = defaultMotionName
	}
	deps := []string{
		arm.Named(c.ArmName).String(),
		input.Named(c.InputName).String(),
		motion.Named(motionName).String(),
	}
	if c.GripperName != "" {
		deps = append(deps, gripper.Named(c.GripperName).String())
	}
	return deps, nil, nil
}

func init() {
	resource.RegisterService(generic.API, Model,
		resource.Registration[resource.Resource, *Config]{
			Constructor: newJog,
		},
	)
}

type jog struct {
	resource.Named
	resource.AlwaysRebuild

	logger    logging.Logger
	arm       arm.Arm
	armName   string
	motionSvc motion.Service
	kinematic referenceframe.Model

	// Optional gripper + the button Control that toggles it.
	gripper       gripper.Gripper
	gripperName   string
	gripperButton input.Control
	gripperOpen   atomic.Bool
	// gripperOpenCmd, when set, is the gripper DoCommand that the button
	// sends in place of Open. Each start sets or clears it.
	gripperOpenCmd atomic.Pointer[map[string]interface{}]

	// The jog pivots at the gripper's frame, which it reads from pivotFS, or
	// at the arm's end when no gripper is configured.
	operatorPosition operatorPosition
	operatorInBase   spatialmath.Orientation
	pivotFS          framesystem.Service
	pivotWarned      atomic.Bool
	// The arm's base in the world and the frames of the teleop pipeline's
	// jog, read when a jog starts. Only tick uses them.
	loopBaseInWorld spatialmath.Pose
	loopFrames      jogFrames

	deadband        float64
	transPerSec     float64
	rotPerSec       float64
	tickInterval    time.Duration
	maxJointVelRads float64

	// engageMu serializes start/stop against tick so stop returns only after
	// the arm is parked and no further goal will be sent.
	engageMu sync.Mutex
	engaged  atomic.Bool

	velMu      sync.RWMutex
	velocities [6]float64

	// movePending gates a single in-flight goal send; ticks drop otherwise.
	movePending atomic.Bool

	// pipelineOpen tracks whether we have an active teleop pipeline. We close
	// it on idle to avoid stale planning state leaking into the next session,
	// and reopen on the next active tick.
	pipelineOpen atomic.Bool

	// streamed selects the streamed path in stream.go. session is the running
	// streamed move, guarded by moveMu.
	streamed         bool
	streamVelMaxRads float64
	streamAccMaxRads float64
	streamRunway     time.Duration
	streamMaxLag     time.Duration
	session          *streamSession
	// The frame system that the streamed path checks collisions against, or
	// nil when the check is off.
	frameSystem       framesystem.Service
	collisionMarginMM float64
	allowEmptyWorld   bool
	startAllowance    time.Duration
	// inputTimeout and lastInputAt let the streamed path treat an axis whose
	// events have stopped as released. lastInputAt is the time of each axis's
	// last event, in nanoseconds since epoch on the monotonic clock.
	inputTimeout time.Duration
	epoch        time.Time
	lastInputAt  [6]atomic.Int64
	// needNeutral blocks a streamed move until the input has been neutral: at
	// construction and after start until neutralAfter, and after a failed
	// move. lastError and collisionGeometries are reported by status. All are
	// guarded by moveMu.
	needNeutral         bool
	neutralAfter        time.Time
	lastError           string
	collisionGeometries *geometryCounts

	moveMu       sync.Mutex
	moving       bool
	lastSentPose spatialmath.Pose
	errorUntil   time.Time
	// virtualGoal advances at translation_mm_per_sec regardless of arm position;
	// nil when idle, re-initialized from arm pose on next active tick.
	virtualGoal spatialmath.Pose

	cancelCtx  context.Context
	cancelFunc context.CancelFunc
	wg         sync.WaitGroup
}

func newJog(
	ctx context.Context,
	deps resource.Dependencies,
	conf resource.Config,
	logger logging.Logger,
) (resource.Resource, error) {
	cfg, err := resource.NativeConfig[*Config](conf)
	if err != nil {
		return nil, err
	}

	armRes, err := arm.FromProvider(deps, cfg.ArmName)
	if err != nil {
		return nil, fmt.Errorf("arm %q not found: %w", cfg.ArmName, err)
	}
	inRes, err := input.FromProvider(deps, cfg.InputName)
	if err != nil {
		return nil, fmt.Errorf("input_controller %q not found: %w", cfg.InputName, err)
	}
	motionName := cfg.MotionName
	if motionName == "" {
		motionName = defaultMotionName
	}
	motionSvc, err := motion.FromProvider(deps, motionName)
	if err != nil {
		return nil, fmt.Errorf("motion service %q not found: %w", motionName, err)
	}

	kinematic, err := armRes.Kinematics(ctx)
	if err != nil {
		return nil, fmt.Errorf("fetch arm kinematics: %w", err)
	}

	var gripperRes gripper.Gripper
	if cfg.GripperName != "" {
		gripperRes, err = gripper.FromProvider(deps, cfg.GripperName)
		if err != nil {
			return nil, fmt.Errorf("gripper %q not found: %w", cfg.GripperName, err)
		}
	}
	gripperButton := cfg.GripperButton
	if gripperButton == "" {
		gripperButton = defaultGripperButton
	}

	streamVelMaxDegs := firstNonNil(cfg.StreamedMaxJointVelDegsPerSec, defaultStreamedMaxJointVelDegsPerSec)
	streamAccMaxDegs := firstNonNil(cfg.StreamedMaxJointAccDegsPerSec2, defaultStreamedMaxJointAccDegsPerSec2)
	streamRunwayMs := firstNonNil(cfg.StreamedRunwayMs, defaultStreamedRunwayMs)
	streamMaxLagMs := firstNonNil(cfg.StreamedMaxLagMs, defaultStreamedMaxLagMs)
	inputTimeoutMs := firstNonNil(cfg.InputTimeoutMs, defaultInputTimeoutMs)
	startAllowanceMs := firstNonNil(cfg.StreamedStartAllowanceMs, defaultStreamedStartAllowanceMs)
	streamed := firstNonNil(cfg.Streamed, false)

	position, err := parseOperatorPosition(cfg.OperatorPosition)
	if err != nil {
		return nil, err
	}
	var pivotFS framesystem.Service
	if gripperRes != nil {
		pivotFS, err = framesystem.FromDependencies(deps)
		if err != nil {
			return nil, fmt.Errorf("frame system not available for the gripper's frame: %w", err)
		}
	}

	var frameSystem framesystem.Service
	if streamed && firstNonNil(cfg.StreamedCollisionCheck, true) {
		frameSystem, err = framesystem.FromDependencies(deps)
		if err != nil {
			return nil, fmt.Errorf(
				"frame system not available for the collision check (streamed_collision_check: false turns the check off): %w", err,
			)
		}
	}

	cancelCtx, cancelFunc := context.WithCancel(context.Background())
	j := &jog{
		Named:       conf.ResourceName().AsNamed(),
		logger:      logger,
		arm:         armRes,
		armName:     cfg.ArmName,
		motionSvc:   motionSvc,
		kinematic:   kinematic,
		gripper:     gripperRes,
		gripperName: cfg.GripperName,
		pivotFS:     pivotFS,

		operatorPosition: position,
		operatorInBase:   position.inBase(),
		gripperButton:    input.Control(gripperButton),
		deadband:         firstNonNil(cfg.Deadband, defaultDeadband),
		transPerSec:      firstNonNil(cfg.TranslationMMPerSec, defaultTranslationMMPerSec),
		rotPerSec:        firstNonNil(cfg.RotationDegPerSec, defaultRotationDegPerSec),
		tickInterval:     tickInterval(firstNonNil(cfg.TickHz, defaultTickHz)),
		maxJointVelRads:  utils.DegToRad(firstNonNil(cfg.MaxJointVelDegsPerSec, defaultMaxJointVelDegsPerSec)),
		streamed:         streamed,
		frameSystem:      frameSystem,
		inputTimeout:     time.Duration(inputTimeoutMs * float64(time.Millisecond)),
		epoch:            time.Now(),
		needNeutral:      streamed,
		neutralAfter:     time.Now().Add(streamNeutralSettle),
		startAllowance:   time.Duration(startAllowanceMs * float64(time.Millisecond)),
		allowEmptyWorld:  firstNonNil(cfg.StreamedAllowEmptyWorld, false),

		collisionMarginMM: firstNonNil(cfg.StreamedCollisionMarginMM, defaultStreamedCollisionMarginMM),
		streamVelMaxRads:  utils.DegToRad(streamVelMaxDegs),
		streamAccMaxRads:  utils.DegToRad(streamAccMaxDegs),
		streamRunway:      time.Duration(streamRunwayMs * float64(time.Millisecond)),
		streamMaxLag:      time.Duration(streamMaxLagMs * float64(time.Millisecond)),
		cancelCtx:         cancelCtx,
		cancelFunc:        cancelFunc,
	}
	// A rebuild must not hand the arm back to the input in streamed mode, so
	// there the service starts only on the start command unless configured.
	j.engaged.Store(firstNonNil(cfg.AutoStart, !streamed))

	if err := j.subscribe(ctx, inRes); err != nil {
		cancelFunc()
		return nil, fmt.Errorf("subscribe to input_controller: %w", err)
	}

	if j.engaged.Load() && !j.streamed {
		if err := j.openPipeline(ctx); err != nil {
			cancelFunc()
			return nil, fmt.Errorf("open pipeline: %w", err)
		}
	}

	j.wg.Add(1)
	go j.drainLoop()

	logger.CInfow(ctx, "jog service started",
		"arm", cfg.ArmName,
		"input_controller", cfg.InputName,
		"motion", motionName,
		"tick_interval_ms", j.tickInterval.Milliseconds(),
		"translation_mm_per_sec", j.transPerSec,
		"rotation_deg_per_sec", j.rotPerSec,
		"streamed", j.streamed,
		"operator_position", j.operatorPosition,
		"engaged", j.engaged.Load(),
	)
	return j, nil
}

func poseInFrameJSON(pose spatialmath.Pose) string {
	pt := pose.Point()
	ov := pose.Orientation().OrientationVectorDegrees()
	return fmt.Sprintf(
		`{"reference_frame":"world","pose":{"x":%f,"y":%f,"z":%f,"o_x":%f,"o_y":%f,"o_z":%f,"theta":%f}}`,
		pt.X, pt.Y, pt.Z, ov.OX, ov.OY, ov.OZ, ov.Theta,
	)
}

// armPoseInWorld returns the arm EE pose in world frame, regardless of where
// the arm is placed. arm.EndPosition returns arm-local coords which breaks
// the planner's reach check for arms off-origin; motion.GetPose handles the
// framesystem transform for us.
func (j *jog) armPoseInWorld(ctx context.Context) (spatialmath.Pose, error) {
	pif, err := j.motionSvc.GetPose(ctx, j.armName, referenceframe.World, nil, nil)
	if err != nil {
		return nil, err
	}
	return pif.Pose(), nil
}

// pivotInEnd returns the pose of the gripper's frame in the frame of the
// arm's end, or nil, which pivots at the arm's end, when no gripper is
// configured or the gripper's frame cannot be read.
func (j *jog) pivotInEnd(ctx context.Context) spatialmath.Pose {
	if j.pivotFS == nil {
		return nil
	}
	pif, err := j.pivotFS.GetPose(ctx, j.gripperName, j.armName, nil, nil)
	if err != nil {
		if !j.pivotWarned.Swap(true) {
			j.logger.CWarnw(ctx, "cannot read the gripper's frame; rotations pivot at the arm's end", "err", err)
		}
		return nil
	}
	j.pivotWarned.Store(false)
	return pif.Pose()
}

func (j *jog) openPipeline(ctx context.Context) error {
	currentPose, err := j.armPoseInWorld(ctx)
	if err != nil {
		return fmt.Errorf("read current pose: %w", err)
	}
	startReq := fmt.Sprintf(
		`{"name":"builtin","component_name":"%s","destination":%s}`,
		j.armName, poseInFrameJSON(currentPose),
	)
	cmdCtx, cancel := context.WithTimeout(ctx, commandTimeout)
	defer cancel()
	if _, err = j.motionSvc.DoCommand(cmdCtx, map[string]interface{}{
		"teleop_start": startReq,
	}); err != nil {
		return err
	}
	j.pipelineOpen.Store(true)
	return nil
}

func (j *jog) sendGoal(ctx context.Context, pose spatialmath.Pose) error {
	cmdCtx, cancel := context.WithTimeout(ctx, commandTimeout)
	defer cancel()
	_, err := j.motionSvc.DoCommand(cmdCtx, map[string]interface{}{
		"teleop_move":    poseInFrameJSON(pose),
		"component_name": j.armName,
	})
	return err
}

func (j *jog) closePipeline(ctx context.Context) {
	cmdCtx, cancel := context.WithTimeout(ctx, commandTimeout)
	defer cancel()
	if _, err := j.motionSvc.DoCommand(cmdCtx, map[string]interface{}{"teleop_stop": ""}); err != nil {
		j.logger.CWarnw(cmdCtx, "close pipeline failed", "err", err)
	}
	j.pipelineOpen.Store(false)
}

// DoCommand accepts {"command": "start" | "stop" | "status"} and returns the
// engagement status. Without a command it returns the current velocities.
func (j *jog) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	name, ok := cmd["command"]
	if !ok {
		return map[string]interface{}{"velocities": j.velocityMap()}, nil
	}
	switch name {
	case "start":
		open, err := gripperOpenCommand(cmd)
		if err != nil {
			return nil, err
		}
		j.gripperOpenCmd.Store(open)
		j.start()
	case "stop":
		j.stop(ctx)
	case "status":
	default:
		return nil, fmt.Errorf("unknown command %v", name)
	}
	return j.status(), nil
}

func gripperOpenCommand(cmd map[string]interface{}) (*map[string]interface{}, error) {
	v, ok := cmd["gripper_open"]
	if !ok || v == nil {
		return nil, nil
	}
	open, ok := v.(map[string]interface{})
	if !ok {
		return nil, fmt.Errorf("gripper_open must be a DoCommand map, got %T", v)
	}
	return &open, nil
}

func (j *jog) start() {
	j.engageMu.Lock()
	defer j.engageMu.Unlock()
	j.moveMu.Lock()
	j.lastError = ""
	if j.streamed && !j.engaged.Load() {
		j.needNeutral = true
	}
	j.moveMu.Unlock()
	j.engaged.Store(true)
}

func (j *jog) stop(ctx context.Context) {
	j.engageMu.Lock()
	defer j.engageMu.Unlock()
	j.engaged.Store(false)

	if j.streamed {
		j.stopStream(ctx)
		return
	}

	j.moveMu.Lock()
	wasMoving := j.moving
	j.moving = false
	j.virtualGoal = nil
	j.moveMu.Unlock()

	if wasMoving {
		j.parkArm()
	} else if j.pipelineOpen.Load() {
		j.closePipeline(ctx)
	}
}

func (j *jog) status() map[string]interface{} {
	status := map[string]interface{}{
		"running":    j.engaged.Load(),
		"velocities": j.velocityMap(),
	}
	j.moveMu.Lock()
	if j.lastError != "" {
		status["last_error"] = j.lastError
	}
	if j.streamed {
		status["waiting_for_neutral"] = j.engaged.Load() && j.lastError != "" &&
			(j.needNeutral || time.Now().Before(j.errorUntil))
		switch {
		case j.frameSystem == nil:
			status["collision_check"] = "off"
		case j.collisionGeometries == nil:
			status["collision_check"] = "no move yet"
		default:
			status["collision_check"] = map[string]interface{}{
				"arm_geometries":   j.collisionGeometries.moving,
				"fixed_geometries": j.collisionGeometries.fixed,
			}
		}
	}
	j.moveMu.Unlock()
	return status
}

func (j *jog) velocityMap() map[string]float64 {
	v := j.currentVelocities()
	return map[string]float64{
		"x":  v[0],
		"y":  v[1],
		"z":  v[2],
		"rx": v[3],
		"ry": v[4],
		"rz": v[5],
	}
}

func (j *jog) Close(ctx context.Context) error {
	if j.streamed {
		j.stop(ctx)
	}
	j.cancelFunc()
	j.wg.Wait()
	if j.pipelineOpen.Load() {
		j.closePipeline(ctx)
	}
	return nil
}

func firstNonNil[T any](p *T, def T) T {
	if p == nil {
		return def
	}
	return *p
}

func tickInterval(hz float64) time.Duration {
	if hz <= 0 {
		hz = defaultTickHz
	}
	d := time.Duration(math.Round(float64(time.Second) / hz))
	if d < time.Millisecond {
		d = time.Millisecond
	}
	return d
}
