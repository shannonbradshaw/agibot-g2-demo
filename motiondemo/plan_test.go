package motiondemo

import (
	"strings"
	"testing"
)

// testRobot is a small robot with every role: two-joint arms, torso and head.
func testRobot() Robot {
	two := func() LimbLimits {
		return LimbLimits{Source: "kinematics", Joints: []Limit{{Min: -100, Max: 100}, {Min: 0, Max: 50}}}
	}
	return Robot{
		Limits: map[string]LimbLimits{
			RoleLeftArm: two(), RoleRightArm: two(), RoleTorso: two(), RoleHead: two(),
		},
		Grippers:        map[string]bool{RoleLeftGripper: true, RoleRightGripper: true},
		HasBase:         true,
		Strafe:          true,
		DriveDistanceMm: 400,
		DriveAngleDeg:   90,
	}
}

func mustPlan(t *testing.T, routine string, r Robot, margin float64) []Step {
	t.Helper()
	steps, _, err := Plan(routine, r, margin)
	if err != nil {
		t.Fatal(err)
	}
	return steps
}

func isHome(s Step, r Robot) bool {
	for role, limits := range r.Limits {
		got, ok := s.Joints[role]
		if !ok || len(got) != len(limits.Joints) {
			return false
		}
		for i, v := range got {
			if !near(v, r.home(role)[i]) {
				return false
			}
		}
	}
	for role := range r.Grippers {
		if s.Grippers[role] != GripOpen {
			return false
		}
	}
	return true
}

func TestRoutinesListsEveryRoutineWithADescription(t *testing.T) {
	want := []string{"range-of-motion", "wave", "look-around", "bow", "squat", "reach", "drive", "full-demo", "home"}
	got := Routines()
	if len(got) != len(want) {
		t.Fatalf("got %d routines, want %d", len(got), len(want))
	}
	for i, name := range want {
		if got[i].Name != name {
			t.Errorf("routine %d = %q, want %q", i, got[i].Name, name)
		}
		if strings.TrimSpace(got[i].Description) == "" || strings.Contains(got[i].Description, "\n") {
			t.Errorf("%s: description must be one line, got %q", name, got[i].Description)
		}
	}
}

func TestEveryRoutineStartsAndEndsAtHomeAndStaysInsideTheMargin(t *testing.T) {
	r := testRobot()
	for _, info := range Routines() {
		steps := mustPlan(t, info.Name, r, 0.1)
		if !isHome(steps[0], r) || !isHome(steps[len(steps)-1], r) {
			t.Errorf("%s: first and last step must be home", info.Name)
		}
		for i, s := range steps {
			if s.Label == "" {
				t.Errorf("%s step %d has no label", info.Name, i)
			}
			if isHome(s, r) {
				continue // home is the neutral pose even when it sits on a limit
			}
			for role, joints := range s.Joints {
				for j, v := range joints {
					lo, hi := r.Limits[role].Joints[j].Near(0.1)
					if near(v, r.home(role)[j]) {
						continue // a joint held at home while another moves
					}
					if v < lo-1e-9 || v > hi+1e-9 {
						t.Errorf("%s step %d (%s): %s joint %d at %v, outside [%v, %v]", info.Name, i, s.Label, role, j+1, v, lo, hi)
					}
				}
			}
		}
	}
}

func TestHomeIsZeroMovedInsideTheLimits(t *testing.T) {
	r := testRobot()
	r.Limits[RoleTorso] = LimbLimits{Joints: []Limit{{Min: 10, Max: 50}, {Min: -90, Max: -5}}}
	steps := mustPlan(t, "home", r, 0.1)
	if len(steps) != 1 {
		t.Fatalf("home is one step, got %d", len(steps))
	}
	if got := steps[0].Joints[RoleTorso]; !near(got[0], 10) || !near(got[1], -5) {
		t.Errorf("torso home = %v, want [10 -5]", got)
	}
	if got := steps[0].Joints[RoleHead]; !near(got[0], 0) || !near(got[1], 0) {
		t.Errorf("head home = %v, want zeros", got)
	}
	if steps[0].Base == nil || steps[0].Base.Kind != BaseStop {
		t.Errorf("home must stop the base, got %+v", steps[0].Base)
	}
}

func TestHomeOverrideFromConfig(t *testing.T) {
	r := testRobot()
	r.Home = map[string][]float64{RoleHead: {5, 500}}
	steps := mustPlan(t, "home", r, 0.1)
	// an override is clamped to the hard limits, not the margin
	if got := steps[0].Joints[RoleHead]; !near(got[0], 5) || !near(got[1], 50) {
		t.Errorf("head home = %v, want [5 50]", got)
	}
	r.Home = map[string][]float64{RoleHead: {5}}
	if _, _, err := Plan("home", r, 0.1); err == nil || !strings.Contains(err.Error(), "home_deg.head") {
		t.Errorf("wrong length: err = %v", err)
	}
}

func TestRangeOfMotionSweepsEachJointOfEachLimbOneAtATime(t *testing.T) {
	r := testRobot()
	steps := mustPlan(t, "range-of-motion", r, 0.1)
	// home, then 3 steps per joint (near min, near max, back), 2 joints, 4 limbs,
	// then close and open per gripper, then home
	if want := 1 + 3*2*4 + 2*2 + 1; len(steps) != want {
		t.Fatalf("%d steps, want %d", len(steps), want)
	}
	i := 1
	for _, role := range []string{RoleLeftArm, RoleRightArm, RoleTorso, RoleHead} {
		for j := 0; j < 2; j++ {
			lo, hi := r.Limits[role].Joints[j].Near(0.1)
			for k, want := range []float64{lo, hi, r.home(role)[j]} {
				s := steps[i]
				i++
				if len(s.Joints) != 1 || s.Joints[role] == nil {
					t.Fatalf("step %q moves %v, want only %s", s.Label, s.Joints, role)
				}
				if !near(s.Joints[role][j], want) {
					t.Errorf("step %q: joint %d = %v, want %v", s.Label, j+1, s.Joints[role][j], want)
				}
				other := 1 - j
				if !near(s.Joints[role][other], r.home(role)[other]) {
					t.Errorf("step %q moved joint %d too", s.Label, other+1)
				}
				wantProbe := []string{"min", "max", ""}[k]
				switch {
				case wantProbe == "" && s.Probe != nil:
					t.Errorf("step %q should not measure", s.Label)
				case wantProbe != "" && (s.Probe == nil || s.Probe.End != wantProbe || s.Probe.Role != role || s.Probe.Joint != j):
					t.Errorf("step %q probe = %+v, want %s joint %d %s", s.Label, s.Probe, role, j, wantProbe)
				}
			}
		}
	}
	for _, role := range []string{RoleLeftGripper, RoleRightGripper} {
		if steps[i].Grippers[role] != GripClose || steps[i+1].Grippers[role] != GripOpen {
			t.Errorf("%s: want close then open, got %v then %v", role, steps[i].Grippers, steps[i+1].Grippers)
		}
		i += 2
	}
}

func TestMarginMovesTheSweepTargets(t *testing.T) {
	r := testRobot()
	at := func(margin float64) float64 {
		return mustPlan(t, "range-of-motion", r, margin)[1].Joints[RoleLeftArm][0]
	}
	if !near(at(0), -100) || !near(at(0.25), -50) {
		t.Errorf("near-min targets = %v and %v, want -100 and -50", at(0), at(0.25))
	}
}

func TestRangeOfMotionSkipsWhatIsMissing(t *testing.T) {
	r := testRobot()
	delete(r.Limits, RoleTorso)
	delete(r.Grippers, RoleLeftGripper)
	steps, skipped, err := Plan("range-of-motion", r, 0.1)
	if err != nil {
		t.Fatal(err)
	}
	if want := 1 + 3*2*3 + 2 + 1; len(steps) != want {
		t.Errorf("%d steps, want %d", len(steps), want)
	}
	if strings.Join(skipped, ",") != "torso,left_gripper" {
		t.Errorf("skipped = %v", skipped)
	}
	// nothing to move at all is an error
	if _, _, err := Plan("range-of-motion", Robot{}, 0.1); err == nil {
		t.Error("empty robot: want an error")
	}
}

func TestLookAroundTurnsNodsAndTiltsTheHead(t *testing.T) {
	r := testRobot()
	r.Limits[RoleHead] = LimbLimits{Joints: []Limit{{Min: -40, Max: 40}, {Min: -8, Max: 8}, {Min: -1, Max: 30}}}
	steps := mustPlan(t, "look-around", r, 0)
	var labels []string
	for _, s := range steps[1 : len(steps)-1] {
		labels = append(labels, s.Label)
	}
	if got := strings.Join(labels, ","); got != "look left,look right,look down,tilt left,tilt right" {
		t.Fatalf("steps = %s", got)
	}
	// G2 head: joint 1 turns (positive is left), joint 2 tilts (positive is right), joint 3 nods
	// (positive is down); each pose goes as far as the joint allows
	want := [][]float64{{40, 0, 0}, {-40, 0, 0}, {0, 0, 30}, {0, -8, 0}, {0, 8, 0}}
	for i, w := range want {
		got := steps[i+1].Joints[RoleHead]
		for j := range w {
			if !near(got[j], w[j]) {
				t.Errorf("%s = %v, want %v", labels[i], got, w)
				break
			}
		}
	}
}

func g2Torso(t *testing.T) Robot {
	t.Helper()
	listing, err := LoadListing("g2_crsb_omnipicker")
	if err != nil {
		t.Fatal(err)
	}
	return Robot{Limits: map[string]LimbLimits{RoleTorso: {Source: "listing", Joints: listing.Limbs[RoleTorso]}}}
}

func TestSquatTakesTheThreePitchJointsToTheirFarEndsWithTheBodyUpright(t *testing.T) {
	r := g2Torso(t)
	steps := mustPlan(t, "squat", r, 0.05)
	if len(steps) != 4 || steps[1].PauseSec <= 0 || steps[2].PauseSec <= 0 {
		t.Fatalf("squat = %+v, want home, two held squat poses, home", steps)
	}
	limits := r.Limits[RoleTorso].Joints
	lo1, _ := limits[0].Near(0.05)
	_, hi2 := limits[1].Near(0.05)
	lo3, _ := limits[2].Near(0.05)
	// first pose: joint 1 at its near-min and joint 2 at its near-max
	deep := steps[1].Joints[RoleTorso]
	if deep[0] > lo1+2 || deep[1] < hi2-2 {
		t.Errorf("first pose = %v; want joint 1 within 2 deg of %v and joint 2 within 2 deg of %v", deep, lo1, hi2)
	}
	// second pose: joint 3 at its near-min, joint 2 still at its near-max
	hips := steps[2].Joints[RoleTorso]
	if hips[2] > lo3+2 || hips[1] < hi2-2 {
		t.Errorf("second pose = %v; want joint 3 within 2 deg of %v and joint 2 within 2 deg of %v", hips, lo3, hi2)
	}
	// in both, the three pitch joints cancel, so the body above them stays upright
	for i, pose := range [][]float64{deep, hips} {
		if sum := pose[0] + pose[1] + pose[2]; sum < -1.5 || sum > 1.5 {
			t.Errorf("pose %d: pitch joints sum to %v, want about 0", i+1, sum)
		}
	}
}

func TestSweepWindowsNarrowRangeOfMotionOnlyAndAreMarked(t *testing.T) {
	r := testRobot() // joints span -100..100 and 0..50
	r.Sweep = map[string][]*Limit{RoleTorso: {{Min: -20, Max: 200}, nil}}
	steps := mustPlan(t, "range-of-motion", r, 0.1)
	var j1, j2 []Step
	for _, s := range steps {
		if s.Probe != nil && s.Probe.Role == RoleTorso {
			if s.Probe.Joint == 0 {
				j1 = append(j1, s)
			} else {
				j2 = append(j2, s)
			}
		}
	}
	// the window cuts the low end to -20; its high end is past the margin, so the margin still rules
	if got := j1[0].Joints[RoleTorso][0]; !near(got, -20) {
		t.Errorf("near-min target = %v, want the window's -20", got)
	}
	if got := j1[1].Joints[RoleTorso][0]; !near(got, 80) {
		t.Errorf("near-max target = %v, want the margin's 80", got)
	}
	if j1[0].Probe.Window == nil || *j1[0].Probe.Window != (Limit{-20, 200}) || !strings.Contains(j1[0].Label, "sweep_deg") {
		t.Errorf("the limited step is not marked: %+v, %q", j1[0].Probe, j1[0].Label)
	}
	if j1[1].Probe.Window != nil || j2[0].Probe.Window != nil {
		t.Error("a step the window did not change is marked limited")
	}
	// windows do not touch poses
	r.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {-60, 0}}}
	if got := mustPlan(t, "bow", r, 0.1)[1].Joints[RoleTorso][0]; !near(got, -60) {
		t.Errorf("bow joint 1 = %v, want -60: sweep_deg is for range-of-motion only", got)
	}
	r.Sweep = map[string][]*Limit{RoleTorso: {nil}}
	if _, _, err := Plan("range-of-motion", r, 0.1); err == nil || !strings.Contains(err.Error(), "sweep_deg.torso") {
		t.Errorf("wrong length: err = %v", err)
	}
}

func TestTheG2ListingWindowsTheTwoTorsoJointsThatCannotSweepAlone(t *testing.T) {
	listing, err := LoadListing("g2_crsb_omnipicker")
	if err != nil {
		t.Fatal(err)
	}
	torso := listing.Sweep[RoleTorso]
	if len(torso) != 5 || torso[0] != nil || torso[1] == nil || torso[2] == nil || torso[3] != nil || torso[4] != nil {
		t.Fatalf("torso sweep windows = %v, want joints 2 and 3 only", torso)
	}
	for i, w := range []*Limit{torso[1], torso[2]} {
		full := listing.Limbs[RoleTorso][i+1]
		if w.Min < full.Min-0.01 || w.Max > full.Max+0.01 || w.Max-w.Min >= full.Max-full.Min {
			t.Errorf("torso joint %d window %v is not inside its range %v", i+2, *w, full)
		}
	}
	if len(listing.Sweep) != 1 {
		t.Errorf("windows for %v; only the torso needs them", listing.Sweep)
	}
}

func TestWaveMovesOneArmOnly(t *testing.T) {
	r := testRobot()
	steps := mustPlan(t, "wave", r, 0.1)
	if len(steps) < 5 {
		t.Fatalf("wave has %d steps; want a raise and at least two swings", len(steps))
	}
	for _, s := range steps[1 : len(steps)-1] {
		if len(s.Joints) != 1 || s.Joints[RoleRightArm] == nil || s.Base != nil || len(s.Grippers) != 0 {
			t.Errorf("step %q moves more than the right arm: %+v", s.Label, s)
		}
	}
}

func TestReachMovesBothArmsInTheSameStep(t *testing.T) {
	steps := mustPlan(t, "reach", testRobot(), 0.1)
	found := false
	for _, s := range steps[1 : len(steps)-1] {
		if s.Joints[RoleLeftArm] != nil && s.Joints[RoleRightArm] != nil {
			found = true
		}
	}
	if !found {
		t.Error("no step moves both arms together")
	}
}

func TestPoseOverridesFromConfigAreClampedToTheMargin(t *testing.T) {
	r := testRobot()
	r.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {-30, 500}}}
	steps := mustPlan(t, "bow", r, 0.1)
	got := steps[1].Joints[RoleTorso]
	if !near(got[0], -30) || !near(got[1], 45) {
		t.Errorf("bow pose = %v, want [-30 45]", got)
	}
	r.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {1, 2, 3}}}
	if _, _, err := Plan("bow", r, 0.1); err == nil || !strings.Contains(err.Error(), "poses.bow.torso") {
		t.Errorf("wrong length: err = %v", err)
	}
	r.Poses = map[string]map[string][]float64{"no-such-pose": {RoleTorso: {1, 2}}}
	if _, _, err := Plan("bow", r, 0.1); err == nil || !strings.Contains(err.Error(), "no-such-pose") {
		t.Errorf("unknown pose: err = %v", err)
	}
}

func TestDriveGoesOutAndBackAndStrafesOnlyWhenAllowed(t *testing.T) {
	r := testRobot()
	kinds := func(steps []Step) string {
		var out []string
		for _, s := range steps {
			if s.Base != nil && s.Base.Kind != BaseStop {
				out = append(out, s.Base.Kind)
			}
		}
		return strings.Join(out, ",")
	}
	steps := mustPlan(t, "drive", r, 0.1)
	if got := kinds(steps); got != "straight,straight,spin,spin,strafe,strafe" {
		t.Errorf("moves = %s", got)
	}
	// every move is undone by the next of its kind, so the base ends where it began
	sums := map[string]float64{}
	for _, s := range steps {
		if s.Base != nil {
			sums[s.Base.Kind] += s.Base.Amount
		}
	}
	for kind, sum := range sums {
		if !near(sum, 0) {
			t.Errorf("%s moves sum to %v, want 0", kind, sum)
		}
	}
	if steps[1].Base.Amount != 400 || steps[3].Base.Amount != 90 {
		t.Errorf("first straight = %v, first spin = %v; want the configured 400 and 90", steps[1].Base.Amount, steps[3].Base.Amount)
	}
	r.Strafe = false
	if got := kinds(mustPlan(t, "drive", r, 0.1)); got != "straight,straight,spin,spin" {
		t.Errorf("without strafe: moves = %s", got)
	}
}

func TestARoutineNamesTheRoleItCannotDoWithout(t *testing.T) {
	cases := map[string]func(*Robot){
		"wave":        func(r *Robot) { delete(r.Limits, RoleRightArm) },
		"look-around": func(r *Robot) { delete(r.Limits, RoleHead) },
		"bow":         func(r *Robot) { delete(r.Limits, RoleTorso) },
		"squat":       func(r *Robot) { delete(r.Limits, RoleTorso) },
		"reach":       func(r *Robot) { delete(r.Limits, RoleLeftArm) },
		"drive":       func(r *Robot) { r.HasBase = false },
	}
	wantRole := map[string]string{
		"wave": RoleRightArm, "look-around": RoleHead, "bow": RoleTorso, "squat": RoleTorso, "reach": RoleLeftArm, "drive": RoleBase,
	}
	for routine, remove := range cases {
		r := testRobot()
		remove(&r)
		_, _, err := Plan(routine, r, 0.1)
		if err == nil || !strings.Contains(err.Error(), wantRole[routine]) {
			t.Errorf("%s: err = %v, want one naming %s", routine, err, wantRole[routine])
		}
	}
}

func TestFullDemoIsEveryRoutineInOrderAndSkipsWhatItCannotDo(t *testing.T) {
	r := testRobot()
	full := mustPlan(t, "full-demo", r, 0.1)
	want := 0
	for _, name := range []string{"range-of-motion", "wave", "look-around", "bow", "squat", "reach", "drive"} {
		want += len(mustPlan(t, name, r, 0.1)) - 1 // each part's opening home is the previous part's closing one
	}
	if len(full) != want+1 {
		t.Errorf("full-demo has %d steps, want %d", len(full), want+1)
	}
	// the parts keep their order: the first base move comes after the last joint probe
	lastProbe, firstBase := -1, -1
	for i, s := range full {
		if s.Probe != nil {
			lastProbe = i
		}
		if s.Base != nil && s.Base.Kind != BaseStop && firstBase < 0 {
			firstBase = i
		}
	}
	if lastProbe < 0 || firstBase < lastProbe {
		t.Errorf("order wrong: last probe at %d, first base move at %d", lastProbe, firstBase)
	}

	r.HasBase = false
	delete(r.Limits, RoleHead)
	_, skipped, err := Plan("full-demo", r, 0.1)
	if err != nil {
		t.Fatal(err)
	}
	joined := strings.Join(skipped, ",")
	for _, wantSkip := range []string{"look-around", "drive", "head"} {
		if !strings.Contains(joined, wantSkip) {
			t.Errorf("skipped = %v, want it to name %s", skipped, wantSkip)
		}
	}
}

func TestUnknownRoutineAndBadMargin(t *testing.T) {
	if _, _, err := Plan("moonwalk", testRobot(), 0.1); err == nil || !strings.Contains(err.Error(), "full-demo") {
		t.Errorf("unknown routine: err = %v, want one listing the routines", err)
	}
	for _, margin := range []float64{-0.01, 0.5, 2} {
		if _, _, err := Plan("wave", testRobot(), margin); err == nil || !strings.Contains(err.Error(), "margin") {
			t.Errorf("margin %v: err = %v", margin, err)
		}
	}
}

// Review finding 3: a window cannot send a joint outside its limits or its margin.
func TestSweepWindowsAreCutToTheJointLimitsAndMargin(t *testing.T) {
	r := testRobot() // torso joint 1 spans -100..100
	r.Sweep = map[string][]*Limit{RoleTorso: {{Min: -500, Max: 95}, nil}}
	steps := mustPlan(t, "range-of-motion", r, 0.1)
	var ends []float64
	for _, s := range steps {
		if s.Probe != nil && s.Probe.Role == RoleTorso && s.Probe.Joint == 0 {
			ends = append(ends, s.Joints[RoleTorso][0])
		}
	}
	// the window's low end is far outside the limits and its high end is inside the margin: the margin rules both
	if len(ends) != 2 || !near(ends[0], -80) || !near(ends[1], 80) {
		t.Errorf("sweep ends = %v, want [-80 80]", ends)
	}
	// a window that misses the joint's range altogether is a config error, not a move to its edge
	r.Sweep = map[string][]*Limit{RoleTorso: {{Min: 150, Max: 200}, nil}}
	_, _, err := Plan("range-of-motion", r, 0.1)
	if err == nil {
		t.Fatal("a window of 150 to 200 on a joint that spans -100 to 100: want an error")
	}
	for _, want := range []string{"sweep_deg.torso", "joint 1", "150", "-100"} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("error %q does not mention %q", err, want)
		}
	}
}

// Re-review: a window that overlaps the limits is still cut to the limits and margin.
func TestASweepWindowInsideTheMarginBandIsCutToTheMargin(t *testing.T) {
	r := testRobot() // torso joint 1 spans -100..100; margin 0.1 keeps the sweep inside -80..80
	r.Sweep = map[string][]*Limit{RoleTorso: {{Min: -95, Max: -90}, nil}}
	steps := mustPlan(t, "range-of-motion", r, 0.1)
	seen := 0
	for _, s := range steps {
		if s.Probe != nil && s.Probe.Role == RoleTorso && s.Probe.Joint == 0 {
			seen++
			if got := s.Joints[RoleTorso][0]; !near(got, -80) {
				t.Errorf("%s: target %v; the window -95 to -90 lies between the margin and the limit, so the margin's -80 rules", s.Label, got)
			}
		}
	}
	if seen != 2 {
		t.Fatalf("%d probed steps for torso joint 1, want 2", seen)
	}
}
