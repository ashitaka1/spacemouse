package jog

import (
	"context"
	"fmt"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/spatialmath"
)

// A pair of geometries that starts a move closer than the margin may not come
// closer than it started, less this slack in millimeters. Some links of an arm
// sit a few millimeters apart by design, and their distance varies by a few
// hundredths of a millimeter as the joint between them turns: on a UR5e, the
// base and the upper arm are 5.00 to 5.02 mm apart. The slack lets those
// joints turn.
const collisionSlackMM = 0.1

// namedGeometry is one geometry in the world frame, named for error messages
// by its frame and its label or index.
type namedGeometry struct {
	name string
	geom spatialmath.Geometry
}

type geometryPair struct{ a, b string }

// collisionChecker reports whether a set of arm joint positions brings the
// arm, or anything mounted on it, too close to another geometry of the frame
// system or to another part of the arm.
//
// The checker reads the frame system once, when a streamed move starts. For
// the length of the move it treats every frame that is not the arm or mounted
// on the arm as standing still.
//
// No pair of geometries may come closer than the margin. A pair that is
// closer than the margin when the move starts may not come closer than it is
// then, so an arm that the checker has held at an obstacle cannot approach it
// further in the next move. Only a pair that intersects when the move starts
// is exempt, as it is in RDK's motion planning: neighboring links of an arm
// can overlap by design, and a gripper can start inside a table's geometry.
type collisionChecker struct {
	fs      *referenceframe.FrameSystem
	inputs  referenceframe.FrameSystemInputs
	armName string
	moving  map[string]bool
	fixed   []namedGeometry
	// Geometries on the arm, counted when the move starts.
	movingCount int
	marginMM    float64
	exempt      map[geometryPair]bool
	// The smallest distance allowed for each pair that started the move
	// closer than the margin.
	floorMM map[geometryPair]float64
}

func newCollisionChecker(
	ctx context.Context,
	fsSvc framesystem.Service,
	armName string,
	armJoints []referenceframe.Input,
	marginMM float64,
) (*collisionChecker, error) {
	cfg, err := fsSvc.FrameSystemConfig(ctx)
	if err != nil {
		return nil, fmt.Errorf("read frame system config: %w", err)
	}
	fs, err := referenceframe.NewFrameSystem("jog", cfg.Parts, nil)
	if err != nil {
		return nil, fmt.Errorf("build frame system: %w", err)
	}
	inputs, err := fsSvc.CurrentInputs(ctx)
	if err != nil {
		return nil, fmt.Errorf("read frame system inputs: %w", err)
	}
	return buildCollisionChecker(fs, inputs, armName, armJoints, marginMM)
}

func buildCollisionChecker(
	fs *referenceframe.FrameSystem,
	inputs referenceframe.FrameSystemInputs,
	armName string,
	armJoints []referenceframe.Input,
	marginMM float64,
) (*collisionChecker, error) {
	armFrame := fs.Frame(armName)
	if armFrame == nil {
		return nil, fmt.Errorf("arm %q has no frame in the frame system", armName)
	}
	c := &collisionChecker{
		fs:       fs,
		inputs:   referenceframe.FrameSystemInputs{},
		armName:  armName,
		moving:   map[string]bool{},
		marginMM: marginMM,
		exempt:   map[geometryPair]bool{},
		floorMM:  map[geometryPair]float64{},
	}
	for name, in := range inputs {
		c.inputs[name] = in
	}
	fixedFrames := map[string]bool{}
	for _, name := range fs.FrameNames() {
		chain, err := fs.TracebackFrame(fs.Frame(name))
		if err != nil {
			return nil, fmt.Errorf("trace frame %q to the world: %w", name, err)
		}
		onArm := false
		for _, f := range chain {
			onArm = onArm || f.Name() == armName
		}
		if onArm {
			c.moving[name] = true
		} else {
			fixedFrames[name] = true
		}
	}

	fixed, err := c.geometries(fixedFrames, armJoints)
	if err != nil {
		return nil, err
	}
	c.fixed = fixed
	moving, err := c.geometries(c.moving, armJoints)
	if err != nil {
		return nil, err
	}
	c.movingCount = len(moving)
	err = c.eachPair(moving, func(a, b namedGeometry) error {
		distance, err := a.geom.DistanceFrom(b.geom)
		if err != nil {
			return fmt.Errorf("distance from %s to %s: %w", a.name, b.name, err)
		}
		pair := geometryPair{a.name, b.name}
		switch {
		case distance < 0:
			c.exempt[pair] = true
		case distance < marginMM:
			c.floorMM[pair] = distance - collisionSlackMM
		}
		return nil
	})
	if err != nil {
		return nil, err
	}
	return c, nil
}

// geometries returns the geometries of the named frames in the world frame
// with the arm at the given joint positions.
func (c *collisionChecker) geometries(frames map[string]bool, armJoints []referenceframe.Input) ([]namedGeometry, error) {
	c.inputs[c.armName] = armJoints
	byFrame, err := referenceframe.FrameSystemGeometriesForFrames(c.fs, c.inputs.ToLinearInputs(), frames)
	if err != nil {
		return nil, fmt.Errorf("compute geometries: %w", err)
	}
	var out []namedGeometry
	// Frame names in a fixed order, so that a geometry keeps its name from one call to the next.
	for _, frame := range c.fs.FrameNames() {
		gif, ok := byFrame[frame]
		if !ok {
			continue
		}
		for i, g := range gif.Geometries() {
			name := fmt.Sprintf("%s/%d", frame, i)
			if g.Label() != "" {
				name = fmt.Sprintf("%s/%s", frame, g.Label())
			}
			out = append(out, namedGeometry{name: name, geom: g})
		}
	}
	return out, nil
}

// eachPair calls visit for every pair of a moving geometry with a fixed
// geometry or with another moving geometry.
func (c *collisionChecker) eachPair(moving []namedGeometry, visit func(a, b namedGeometry) error) error {
	for i, a := range moving {
		for _, b := range c.fixed {
			if err := visit(a, b); err != nil {
				return err
			}
		}
		for _, b := range moving[i+1:] {
			if err := visit(a, b); err != nil {
				return err
			}
		}
	}
	return nil
}

type collisionError struct {
	a, b     string
	distance float64
}

func (e collisionError) Error() string {
	return fmt.Sprintf("%s would come within %.1f mm of %s", e.a, e.distance, e.b)
}

// check returns an error when the joint positions bring a pair of geometries
// closer than the pair is allowed to be.
func (c *collisionChecker) check(joints []referenceframe.Input) error {
	moving, err := c.geometries(c.moving, joints)
	if err != nil {
		return err
	}
	return c.eachPair(moving, func(a, b namedGeometry) error {
		pair := geometryPair{a.name, b.name}
		if c.exempt[pair] {
			return nil
		}
		allowed, startedInside := c.floorMM[pair]
		if !startedInside {
			allowed = c.marginMM
		}
		distance, err := a.geom.DistanceFrom(b.geom)
		if err != nil {
			return fmt.Errorf("distance from %s to %s: %w", a.name, b.name, err)
		}
		if distance < allowed {
			return collisionError{a.name, b.name, distance}
		}
		return nil
	})
}
