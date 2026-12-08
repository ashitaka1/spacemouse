package jog

import (
	"context"
	"fmt"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/spatialmath"
)

// Distance in millimeters below which two geometries count as colliding.
const collisionBufferMM = 2.0

// namedGeometry is one geometry in the world frame, named for error messages
// by its frame and its label or index.
type namedGeometry struct {
	name string
	geom spatialmath.Geometry
}

type geometryPair struct{ a, b string }

// collisionChecker reports whether a set of arm joint positions puts the arm,
// or anything mounted on it, into another geometry of the frame system.
//
// The checker reads the frame system once, when a streamed move starts. For
// the length of the move it treats every frame that is not the arm or mounted
// on the arm as standing still. A pair of geometries that already collides at
// the start is exempt, as it is in RDK's motion planning: neighboring links
// of an arm overlap by design, and a gripper may start in contact with a
// table.
type collisionChecker struct {
	fs      *referenceframe.FrameSystem
	inputs  referenceframe.FrameSystemInputs
	armName string
	moving  map[string]bool
	fixed   []namedGeometry
	exempt  map[geometryPair]bool
}

func newCollisionChecker(
	ctx context.Context,
	fsSvc framesystem.Service,
	armName string,
	armJoints []referenceframe.Input,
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
	return buildCollisionChecker(fs, inputs, armName, armJoints)
}

func buildCollisionChecker(
	fs *referenceframe.FrameSystem,
	inputs referenceframe.FrameSystemInputs,
	armName string,
	armJoints []referenceframe.Input,
) (*collisionChecker, error) {
	armFrame := fs.Frame(armName)
	if armFrame == nil {
		return nil, fmt.Errorf("arm %q has no frame in the frame system", armName)
	}
	c := &collisionChecker{
		fs:      fs,
		inputs:  referenceframe.FrameSystemInputs{},
		armName: armName,
		moving:  map[string]bool{},
		exempt:  map[geometryPair]bool{},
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
	err = c.eachPair(moving, func(a, b namedGeometry) error {
		hit, _, err := a.geom.CollidesWith(b.geom, collisionBufferMM)
		if err != nil {
			return err
		}
		if hit {
			c.exempt[geometryPair{a.name, b.name}] = true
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

type collisionError struct{ a, b string }

func (e collisionError) Error() string {
	return fmt.Sprintf("%s would collide with %s", e.a, e.b)
}

// check returns an error when moving the arm from the joint positions from to
// the joint positions to brings a pair of geometries into collision. A pair
// that collides at to is allowed when the move takes the two apart, so that
// the arm can always back out.
func (c *collisionChecker) check(from, to []referenceframe.Input) error {
	ahead, err := c.geometries(c.moving, to)
	if err != nil {
		return err
	}
	var hits []geometryPair
	hitGeoms := map[geometryPair][2]spatialmath.Geometry{}
	err = c.eachPair(ahead, func(a, b namedGeometry) error {
		pair := geometryPair{a.name, b.name}
		if c.exempt[pair] {
			return nil
		}
		hit, _, err := a.geom.CollidesWith(b.geom, collisionBufferMM)
		if err != nil {
			return err
		}
		if hit {
			hits = append(hits, pair)
			hitGeoms[pair] = [2]spatialmath.Geometry{a.geom, b.geom}
		}
		return nil
	})
	if err != nil || len(hits) == 0 {
		return err
	}

	now, err := c.geometries(c.moving, from)
	if err != nil {
		return err
	}
	byName := map[string]spatialmath.Geometry{}
	for _, g := range append(now, c.fixed...) {
		byName[g.name] = g.geom
	}
	for _, pair := range hits {
		before, err := byName[pair.a].DistanceFrom(byName[pair.b])
		if err != nil {
			return err
		}
		after, err := hitGeoms[pair][0].DistanceFrom(hitGeoms[pair][1])
		if err != nil {
			return err
		}
		if after <= before {
			return collisionError(pair)
		}
	}
	return nil
}
