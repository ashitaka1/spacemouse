package jog

// The path checks below are tools, not tests: they run only when PATHCHECK_CUR
// is set, and they print whether a planned move of a physical UR5e is clear of
// self-collision before anyone sends it. Joints are in degrees, distances in mm.
//
//	PATHCHECK_CUR="j0,...,j5" PATHCHECK_GOAL="j0,...,j5" go test ./jog -run TestPathCheckJoint -v
//	PATHCHECK_CUR="j0,...,j5" PATHCHECK_MOVES="dx,dy,dz,dw3;..." go test ./jog -run TestPathCheckCartesian -v

import (
	"fmt"
	"math"
	"os"
	"strconv"
	"strings"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

func pathCheckJoints(t *testing.T, env string) []referenceframe.Input {
	var c []float64
	for _, s := range strings.Split(os.Getenv(env), ",") {
		v, err := strconv.ParseFloat(strings.TrimSpace(s), 64)
		if err != nil {
			t.Fatalf("%s: %v", env, err)
		}
		c = append(c, v)
	}
	if len(c) != 6 {
		t.Fatalf("%s needs 6 joints in degrees, got %d", env, len(c))
	}
	return deg(c...)
}

// pathCheckTool is a box around the gripper and the wrist camera: 210 mm square, 248 mm from the flange.
func pathCheckTool() referenceframe.Frame {
	box, _ := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{Z: 124}), r3.Vector{X: 210, Y: 210, Z: 248}, "tool")
	tool, _ := referenceframe.NewStaticFrameWithGeometry("tool", spatialmath.NewZeroPose(), box)
	return tool
}

// firstCollision checks the straight joint interpolation from cur to goal at each margin, widest first.
func firstCollision(t *testing.T, fs *referenceframe.FrameSystem, cur, goal []referenceframe.Input, margins []float64) string {
	res := "blocked"
	for _, margin := range margins {
		ch, err := buildCollisionChecker(fs, referenceframe.FrameSystemInputs{}, "arm", cur, margin)
		if err != nil {
			t.Fatal(err)
		}
		bad := ""
		for i := 0; i <= 400; i++ {
			f := float64(i) / 400
			p := make([]referenceframe.Input, 6)
			for j := range p {
				p[j] = cur[j] + (goal[j]-cur[j])*f
			}
			if err := ch.check(p); err != nil {
				bad = fmt.Sprintf("at %.0f%%: %v", f*100, err)
				break
			}
		}
		if bad == "" {
			return fmt.Sprintf("clear at margin %v mm", margin)
		}
		res = fmt.Sprintf("blocked at margin %v mm %s", margin, bad)
	}
	return res
}

// TestPathCheckJoint checks a joint move from PATHCHECK_CUR to PATHCHECK_GOAL against the
// arm itself and the office cell's table obstacle (the `table` frame at (98.5, 0, 25) with
// its top box and its back panel).
func TestPathCheckJoint(t *testing.T) {
	if os.Getenv("PATHCHECK_CUR") == "" {
		t.Skip("set PATHCHECK_CUR and PATHCHECK_GOAL to check a move")
	}
	m := ur5e(t)
	cur, goal := pathCheckJoints(t, "PATHCHECK_CUR"), pathCheckJoints(t, "PATHCHECK_GOAL")
	desk, _ := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 468.5, Y: -400, Z: 10}), r3.Vector{X: 740, Y: 2400, Z: 30}, "desk")
	deskF, _ := referenceframe.NewStaticFrameWithGeometry("desk", spatialmath.NewZeroPose(), desk)
	panel, _ := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 858.5, Y: -400, Z: 250}), r3.Vector{X: 40, Y: 2400, Z: 450}, "panel")
	panelF, _ := referenceframe.NewStaticFrameWithGeometry("panel", spatialmath.NewZeroPose(), panel)
	fs := referenceframe.NewEmptyFrameSystem("pathcheck")
	_ = fs.AddFrame(m, fs.World())
	_ = fs.AddFrame(pathCheckTool(), m)
	_ = fs.AddFrame(deskF, fs.World())
	_ = fs.AddFrame(panelF, fs.World())
	fmt.Println("PATHCHECK", firstCollision(t, fs, cur, goal, []float64{60, 30, 15}))
}

// TestPathCheckCartesian solves each straight flange move in PATHCHECK_MOVES ("dx,dy,dz,dw3"
// in the base frame, mm and degrees of wrist 3) from PATHCHECK_CUR, prints the end joints,
// and checks the joint move to them against the arm itself.
func TestPathCheckCartesian(t *testing.T) {
	if os.Getenv("PATHCHECK_CUR") == "" {
		t.Skip("set PATHCHECK_CUR and PATHCHECK_MOVES to check a move")
	}
	m := ur5e(t)
	cur := pathCheckJoints(t, "PATHCHECK_CUR")
	fs := referenceframe.NewEmptyFrameSystem("pathcheck")
	_ = fs.AddFrame(m, fs.World())
	_ = fs.AddFrame(pathCheckTool(), m)
	for _, mv := range strings.Split(os.Getenv("PATHCHECK_MOVES"), ";") {
		var p []float64
		for _, s := range strings.Split(mv, ",") {
			v, err := strconv.ParseFloat(strings.TrimSpace(s), 64)
			if err != nil {
				t.Fatalf("PATHCHECK_MOVES %q: %v", mv, err)
			}
			p = append(p, v)
		}
		if len(p) != 4 {
			t.Fatalf("PATHCHECK_MOVES %q needs dx,dy,dz,dw3", mv)
		}
		q := append([]referenceframe.Input(nil), cur...)
		start := fk(t, m, cur)
		ok := true
		for i := 1; i <= 60; i++ {
			f := float64(i) / 60
			goal := spatialmath.NewPose(start.Point().Add(r3.Vector{X: p[0] * f, Y: p[1] * f, Z: p[2] * f}), start.Orientation())
			n, err := solveNear(m, q, goal)
			if err != nil {
				fmt.Printf("PATHCHECK %s: no joint solution at %.0f%%: %v\n", mv, f*100, err)
				ok = false
				break
			}
			q = n
		}
		if !ok {
			continue
		}
		q[5] += p[3] * math.Pi / 180
		end := fk(t, m, q)
		d := make([]string, 6)
		for j := range d {
			d[j] = strconv.FormatFloat(math.Round(q[j]*18000/math.Pi)/100, 'f', -1, 64)
		}
		fmt.Printf("PATHCHECK %s: joints [%s] flange %.0f %.0f %.0f | %s\n", mv, strings.Join(d, ","),
			end.Point().X, end.Point().Y, end.Point().Z, firstCollision(t, fs, cur, q, []float64{60, 45, 30}))
	}
}
