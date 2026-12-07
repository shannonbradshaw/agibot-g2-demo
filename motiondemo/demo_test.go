package motiondemo

import (
	"context"
	"errors"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/referenceframe"
	"google.golang.org/protobuf/types/known/structpb"
)

// rig is a fake G2: limbs with the G2's joint counts, grippers and a base.
type rig struct {
	limbs    map[string]*fakeLimb
	grippers map[string]*fakeGripper
	base     *fakeBase
	clock    *fakeClock
	demo     *Demo
}

func span(n int, min, max float64) []Limit {
	out := make([]Limit, n)
	for i := range out {
		out[i] = Limit{Min: min, Max: max}
	}
	return out
}

// newRig builds the demo. edit may change the hardware or settings first.
func newRig(t *testing.T, edit func(hw *Hardware, s *Settings)) *rig {
	t.Helper()
	r := &rig{
		limbs: map[string]*fakeLimb{
			RoleLeftArm: newFakeLimb(7), RoleRightArm: newFakeLimb(7), RoleTorso: newFakeLimb(5), RoleHead: newFakeLimb(3),
		},
		grippers: map[string]*fakeGripper{RoleLeftGripper: {}, RoleRightGripper: {}},
		base:     &fakeBase{},
		clock:    &fakeClock{},
	}
	r.limbs[RoleLeftArm].limits = span(7, -100, 100)
	r.limbs[RoleRightArm].limits = span(7, -100, 100)
	r.limbs[RoleHead].limits = span(3, -40, 40)
	r.limbs[RoleTorso].kinErr = errors.New("no kinematics file known for arm torso")
	hw := Hardware{Limbs: map[string]Limb{}, Grippers: map[string]Gripper{}, Base: r.base}
	for role, limb := range r.limbs {
		hw.Limbs[role] = limb
	}
	for role, g := range r.grippers {
		hw.Grippers[role] = g
	}
	listing, err := LoadListing("g2_crsb_omnipicker")
	if err != nil {
		t.Fatal(err)
	}
	s := DefaultSettings()
	s.Listing = listing
	s.Sweep = listing.Sweep
	s.StopTimeout = 200 * time.Millisecond
	s.Now, s.Sleep = r.clock.Now, r.clock.Sleep
	if edit != nil {
		edit(&hw, &s)
	}
	r.demo = NewDemo(hw, s)
	t.Cleanup(r.demo.Close)
	return r
}

func (r *rig) do(t *testing.T, cmd map[string]interface{}) map[string]interface{} {
	t.Helper()
	reply, err := r.demo.Do(context.Background(), cmd)
	if err != nil {
		t.Fatalf("%v: %v", cmd, err)
	}
	// every reply must survive the trip through a DoCommand response
	if _, err := structpb.NewStruct(reply); err != nil {
		t.Fatalf("%v: reply is not a valid DoCommand response: %v", cmd, err)
	}
	return reply
}

func (r *rig) doErr(t *testing.T, cmd map[string]interface{}) error {
	t.Helper()
	_, err := r.demo.Do(context.Background(), cmd)
	if err == nil {
		t.Fatalf("%v: want an error", cmd)
	}
	return err
}

func run(routine string) map[string]interface{} {
	return map[string]interface{}{"command": "run", "routine": routine}
}

var statusCmd = map[string]interface{}{"command": "status"}

// wait polls status until the run ends and returns the final status.
func (r *rig) wait(t *testing.T) map[string]interface{} {
	t.Helper()
	deadline := time.Now().Add(10 * time.Second)
	for time.Now().Before(deadline) {
		status := r.do(t, statusCmd)
		if status["state"] != "running" {
			return status
		}
		time.Sleep(2 * time.Millisecond)
	}
	t.Fatal("the routine did not end")
	return nil
}

// block makes the limb hang in its nth move until the context ends, and
// returns a channel that closes when the move has begun.
func block(limb *fakeLimb, nth int) <-chan struct{} {
	reached := make(chan struct{})
	limb.onMove = func(ctx context.Context, n int) error {
		if n == nth {
			close(reached)
			<-ctx.Done()
			return ctx.Err()
		}
		return nil
	}
	return reached
}

func TestListReturnsEveryRoutine(t *testing.T) {
	r := newRig(t, nil)
	reply := r.do(t, map[string]interface{}{"command": "list"})
	routines := reply["routines"].([]interface{})
	if len(routines) != len(Routines()) {
		t.Fatalf("%d routines, want %d", len(routines), len(Routines()))
	}
	first := routines[0].(map[string]interface{})
	if first["name"] != "range-of-motion" || first["description"] == "" {
		t.Errorf("first routine = %v", first)
	}
}

func TestRunReturnsAtOnceAndStatusFollowsTheRoutine(t *testing.T) {
	r := newRig(t, nil)
	started := block(r.limbs[RoleHead], 2)
	if got := r.do(t, statusCmd)["state"]; got != "idle" {
		t.Fatalf("state before any run = %v", got)
	}
	reply := r.do(t, run("look-around")) // returns although the head hangs in its second move
	if reply["run_id"] == "" || reply["routine"] != "look-around" || reply["steps"].(float64) != 7 {
		t.Fatalf("run reply = %v", reply)
	}
	<-started
	status := r.do(t, statusCmd)
	if status["state"] != "running" || status["routine"] != "look-around" || status["run_id"] != reply["run_id"] {
		t.Errorf("status while running = %v", status)
	}
	if status["step"].(float64) != 2 || status["steps"].(float64) != 7 || status["step_name"] != "look left" {
		t.Errorf("step = %v of %v (%v), want 2 of 7 (look left)", status["step"], status["steps"], status["step_name"])
	}
	if p := status["progress"].(float64); !near(p, 1.0/7) {
		t.Errorf("progress = %v, want 1/7: one step done", p)
	}
	r.limbs[RoleHead].mu.Lock()
	r.limbs[RoleHead].onMove = nil
	r.limbs[RoleHead].mu.Unlock()
	r.do(t, map[string]interface{}{"command": "stop"})
	if got := r.do(t, statusCmd)["state"]; got != "stopped" {
		t.Errorf("state after stop = %v", got)
	}

	second := r.do(t, run("look-around"))
	if second["run_id"] == reply["run_id"] {
		t.Error("the second run has the first run's id")
	}
	done := r.wait(t)
	if done["state"] != "done" || done["progress"].(float64) != 1 || done["last_error"] != "" {
		t.Errorf("final status = %v", done)
	}
}

func TestRunUsesSpeedAndMarginFromTheCommandAndDefaultsOtherwise(t *testing.T) {
	// head joint 1 spans -40..40; look left asks for +90, so the target is the near-max position
	waypoints := func(cmd map[string]interface{}) (int, float64) {
		r := newRig(t, nil)
		r.do(t, cmd)
		if status := r.wait(t); status["state"] != "done" {
			t.Fatalf("status = %v", status)
		}
		head := r.limbs[RoleHead]
		// call 1 is the opening home step; call 2 is look left
		n := head.paths[1]
		return n, head.moves[head.paths[0]+n-1][0]
	}
	// defaults: speed 0.5 of 100 deg/s for an arm streaming at 50 Hz is 1 degree a waypoint;
	// margin 0.05 of 80 leaves 36. Speed 1 is 2 degrees a waypoint, the most the isaac-sim arm
	// moves a joint per waypoint before it adds waypoints of its own
	if n, peak := waypoints(run("look-around")); n != 36 || !near(peak, 36) {
		t.Errorf("defaults: %d waypoints to %v, want 36 to 36", n, peak)
	}
	cmd := run("look-around")
	cmd["speed"], cmd["margin"] = 1.0, 0.25
	if n, peak := waypoints(cmd); n != 10 || !near(peak, 20) {
		t.Errorf("speed 1, margin 0.25: %d waypoints to %v, want 10 to 20", n, peak)
	}
}

func TestBadCommandsAreRefusedWithAUsableMessage(t *testing.T) {
	r := newRig(t, nil)
	cases := []struct {
		cmd  map[string]interface{}
		want string
	}{
		{map[string]interface{}{}, "list, run, status, stop, home, limits"},
		{map[string]interface{}{"command": 7.0}, "list, run, status, stop, home, limits"},
		{map[string]interface{}{"command": "dance"}, "list, run, status, stop, home, limits"},
		{map[string]interface{}{"command": "run"}, "routine"},
		{map[string]interface{}{"command": "run", "routine": 3.0}, "routine"},
		{run("moonwalk"), "full-demo"},
		{map[string]interface{}{"command": "run", "routine": "wave", "speed": 0.0}, "speed"},
		{map[string]interface{}{"command": "run", "routine": "wave", "speed": 1.5}, "speed"},
		{map[string]interface{}{"command": "run", "routine": "wave", "speed": "fast"}, "speed"},
		{map[string]interface{}{"command": "run", "routine": "wave", "margin": 0.6}, "margin"},
		{map[string]interface{}{"command": "run", "routine": "wave", "margin": "wide"}, "margin"},
		{map[string]interface{}{"command": "home", "speed": -1.0}, "speed"},
	}
	for _, c := range cases {
		if err := r.doErr(t, c.cmd); !strings.Contains(err.Error(), c.want) {
			t.Errorf("%v: error %q does not mention %q", c.cmd, err, c.want)
		}
	}
	if status := r.do(t, statusCmd); status["state"] != "idle" {
		t.Errorf("a refused command changed the state to %v", status["state"])
	}
	for _, limb := range r.limbs {
		if limb.moveCount() != 0 {
			t.Error("a refused command moved a limb")
		}
	}
}

func TestRunIsRefusedWhileARoutineRuns(t *testing.T) {
	r := newRig(t, nil)
	started := block(r.limbs[RoleRightArm], 2)
	r.do(t, run("wave"))
	<-started
	if err := r.doErr(t, run("bow")); !strings.Contains(err.Error(), "wave") || !strings.Contains(err.Error(), "stop") {
		t.Errorf("err = %v, want one naming the running routine and stop", err)
	}
}

func TestStopMidRoutineStopsEveryComponentItMovedAndNothingMovesAfter(t *testing.T) {
	r := newRig(t, nil)
	// wave: the opening home step moves every limb, then the right arm hangs in a later move
	started := block(r.limbs[RoleRightArm], 3)
	r.do(t, run("wave"))
	<-started
	before := r.limbs[RoleRightArm].moveCount()
	reply := r.do(t, map[string]interface{}{"command": "stop"})
	if reply["stopped"] != true {
		t.Errorf("stop reply = %v", reply)
	}
	names := map[string]bool{}
	for _, c := range reply["components"].([]interface{}) {
		names[c.(string)] = true
	}
	for _, name := range []string{"left-arm", "right-arm", "torso", "head", "left-gripper", "right-gripper", "base"} {
		if !names[name] {
			t.Errorf("stop reply does not name %s: %v", name, reply["components"])
		}
	}
	for role, limb := range r.limbs {
		if limb.stopCount() == 0 {
			t.Errorf("%s was moved and not stopped", role)
		}
	}
	if r.grippers[RoleLeftGripper].stops == 0 || r.base.stops == 0 {
		t.Error("grippers and base were moved by the home step and not stopped")
	}
	status := r.do(t, statusCmd)
	if status["state"] != "stopped" {
		t.Errorf("state = %v", status["state"])
	}
	time.Sleep(20 * time.Millisecond)
	if after := r.limbs[RoleRightArm].moveCount(); after != before {
		t.Errorf("the arm moved %d more times after stop", after-before)
	}
}

func TestStopOnlyStopsWhatTheRunMoved(t *testing.T) {
	// with the opening home step done, hang in the first look; then check a later run
	// that moved less: stop names only what that run touched
	r := newRig(t, func(hw *Hardware, s *Settings) {
		delete(hw.Limbs, RoleLeftArm)
		delete(hw.Limbs, RoleRightArm)
		delete(hw.Limbs, RoleTorso)
		hw.Grippers = map[string]Gripper{}
		hw.Base = nil
	})
	started := block(r.limbs[RoleHead], 2)
	r.do(t, run("look-around"))
	<-started
	reply := r.do(t, map[string]interface{}{"command": "stop"})
	if got := reply["components"].([]interface{}); len(got) != 1 || got[0] != "head" {
		t.Errorf("components = %v, want only head", got)
	}
	if r.limbs[RoleTorso].stopCount() != 0 {
		t.Error("stop touched a limb the run never moved")
	}
	// stop with nothing running is not an error
	if reply := r.do(t, map[string]interface{}{"command": "stop"}); reply["stopped"] != true {
		t.Errorf("idle stop = %v", reply)
	}
}

func TestAFailedMoveEndsTheRunStopsTheComponentsAndShowsInStatus(t *testing.T) {
	r := newRig(t, nil)
	r.limbs[RoleTorso].onMove = func(_ context.Context, n int) error {
		if n == 2 {
			return errors.New("arm torso did not reach target within 30.0s (stuck joints: j2: at 3.1 want 30.0)")
		}
		return nil
	}
	r.do(t, run("bow"))
	status := r.wait(t)
	if status["state"] != "failed" {
		t.Fatalf("state = %v", status["state"])
	}
	msg := status["last_error"].(string)
	if !strings.Contains(msg, "stuck joints") || !strings.Contains(msg, "bow") {
		t.Errorf("last_error = %q", msg)
	}
	if r.limbs[RoleTorso].stopCount() == 0 {
		t.Error("the torso was not stopped after the failure")
	}
	// the error stays visible until the next run starts
	r.limbs[RoleTorso].onMove = nil
	r.do(t, run("bow"))
	if status := r.wait(t); status["state"] != "done" || status["last_error"] != "" {
		t.Errorf("after a clean run: %v", status)
	}
}

func TestLimitsSaysWhichSourceEachLimbUsed(t *testing.T) {
	r := newRig(t, func(_ *Hardware, s *Settings) {
		s.LimitsDeg = map[string][]*Limit{RoleHead: {nil, {Min: -5, Max: 5}, nil}}
	})
	reply := r.do(t, map[string]interface{}{"command": "limits"})
	want := map[string]string{
		RoleLeftArm: "kinematics", RoleRightArm: "kinematics",
		RoleTorso: "listing:g2_crsb_omnipicker", RoleHead: "kinematics+config",
	}
	for role, source := range want {
		limb := reply[role].(map[string]interface{})
		if limb["source"] != source {
			t.Errorf("%s source = %v, want %s", role, limb["source"], source)
		}
	}
	head := reply[RoleHead].(map[string]interface{})
	if head["component"] != "head" {
		t.Errorf("head component = %v", head["component"])
	}
	j2 := head["joints"].([]interface{})[1].(map[string]interface{})
	if j2["min_deg"].(float64) != -5 || j2["max_deg"].(float64) != 5 {
		t.Errorf("head joint 2 = %v", j2)
	}
	torso := reply[RoleTorso].(map[string]interface{})["joints"].([]interface{})
	if j1 := torso[0].(map[string]interface{}); !near(j1["min_deg"].(float64), -62.0055) {
		t.Errorf("torso joint 1 = %v, want the listing's -62.0055", j1)
	}

	// status carries the sources of the last run
	r.do(t, run("bow"))
	status := r.wait(t)
	if got := status["limits_source"].(map[string]interface{})[RoleTorso]; got != "listing:g2_crsb_omnipicker" {
		t.Errorf("status limits_source.torso = %v", got)
	}
}

func TestALimbWithNoLimitsAnywhereRefusesTheRun(t *testing.T) {
	r := newRig(t, func(_ *Hardware, s *Settings) { s.Listing = nil })
	err := r.doErr(t, run("bow"))
	if !strings.Contains(err.Error(), "limits_deg.torso") {
		t.Errorf("err = %v", err)
	}
	// limits still answers, with the problem on the limb that has it
	reply := r.do(t, map[string]interface{}{"command": "limits"})
	if msg, _ := reply[RoleTorso].(map[string]interface{})["error"].(string); !strings.Contains(msg, "no kinematics file known") {
		t.Errorf("limits torso = %v", reply[RoleTorso])
	}
}

func TestMissingComponents(t *testing.T) {
	r := newRig(t, func(hw *Hardware, s *Settings) {
		hw.Base = nil
		delete(hw.Limbs, RoleHead)
		s.Names[RoleBase] = "g2-base"
	})
	err := r.doErr(t, run("drive"))
	if !strings.Contains(err.Error(), "base") || !strings.Contains(err.Error(), `"g2-base"`) {
		t.Errorf("err = %v, want the role and the configured component name", err)
	}
	if got := r.do(t, statusCmd)["state"]; got != "idle" {
		t.Errorf("state = %v", got)
	}
	reply := r.do(t, run("full-demo"))
	skipped := sprintf("%v", reply["skipped"])
	for _, want := range []string{"drive", "look-around", "head"} {
		if !strings.Contains(skipped, want) {
			t.Errorf("run reply skipped = %v, want %s in it", reply["skipped"], want)
		}
	}
	status := r.wait(t)
	if status["state"] != "done" || !strings.Contains(sprintf("%v", status["skipped"]), "drive") {
		t.Errorf("status = %v", status)
	}
	if len(r.base.calls) != 0 {
		t.Error("the removed base was called")
	}
}

func TestRangeOfMotionReportsWhereEachJointGot(t *testing.T) {
	r := newRig(t, func(hw *Hardware, _ *Settings) {
		delete(hw.Limbs, RoleLeftArm)
		delete(hw.Limbs, RoleRightArm)
		delete(hw.Limbs, RoleTorso)
	})
	r.limbs[RoleHead].shortBy = 0.5
	cmd := run("range-of-motion")
	cmd["speed"], cmd["margin"] = 1.0, 0.0
	r.do(t, cmd)
	status := r.wait(t)
	if status["state"] != "done" {
		t.Fatalf("status = %v", status)
	}
	report := status["report"].([]interface{})
	if len(report) != 6 {
		t.Fatalf("%d report rows, want 6: min and max for 3 head joints", len(report))
	}
	row := report[1].(map[string]interface{})
	if row["limb"] != RoleHead || row["joint"].(float64) != 1 || row["end"] != "max" ||
		!near(row["target_deg"].(float64), 40) || !near(row["reached_deg"].(float64), 39.5) {
		t.Errorf("row = %v", row)
	}
	// both grippers closed, then opened
	for role, g := range r.grippers {
		if got := strings.Join(g.calls, ","); got != "open,grab,open,open" {
			t.Errorf("%s calls = %s", role, got)
		}
	}
}

func TestHomeMovesEverythingToNeutralAndPreemptsARunningRoutine(t *testing.T) {
	r := newRig(t, func(_ *Hardware, s *Settings) {
		s.Home = map[string][]float64{RoleHead: {10, 0, 0}}
	})
	for _, limb := range r.limbs {
		for i := range limb.pos {
			limb.pos[i] = -20
		}
	}
	started := block(r.limbs[RoleRightArm], 2)
	r.do(t, run("wave"))
	<-started
	r.limbs[RoleRightArm].mu.Lock()
	r.limbs[RoleRightArm].onMove = nil
	r.limbs[RoleRightArm].mu.Unlock()

	reply := r.do(t, map[string]interface{}{"command": "home", "speed": 1.0})
	if reply["routine"] != "home" || reply["run_id"] == "" {
		t.Fatalf("home reply = %v", reply)
	}
	status := r.wait(t)
	if status["state"] != "done" || status["routine"] != "home" {
		t.Fatalf("status = %v", status)
	}
	if got := r.limbs[RoleHead].pos; !near(got[0], 10) || !near(got[1], 0) {
		t.Errorf("head at %v, want the configured home", got)
	}
	// the torso's zero is its joint 1 maximum in the G2 listing (0.0057): home is zero, inside the limits
	if got := r.limbs[RoleTorso].pos; !near(got[0], 0) || !near(got[4], 0) {
		t.Errorf("torso at %v, want zeros", got)
	}
	if got := r.limbs[RoleRightArm].pos; !near(got[3], 0) {
		t.Errorf("right arm at %v, want zeros", got)
	}
	if calls := r.grippers[RoleLeftGripper].calls; calls[len(calls)-1] != "open" {
		t.Errorf("left gripper calls = %v", calls)
	}
	if calls := r.base.calls; len(calls) == 0 || calls[len(calls)-1] != "stop" {
		t.Errorf("base calls = %v, want a stop", calls)
	}
}

func TestStatusNotesAStepAcceptedOnTheServicesOwnTolerance(t *testing.T) {
	r := newRig(t, nil)
	torso := r.limbs[RoleTorso]
	torso.onPath = func(ctx context.Context, path [][]referenceframe.Input) error {
		arrive(torso, path, 0.5)
		<-ctx.Done()
		return ctx.Err()
	}
	r.do(t, run("bow"))
	status := r.wait(t)
	if status["state"] != "done" {
		t.Fatalf("status = %v", status)
	}
	// the opening home, the bow and the closing home each settled 0.5 degrees off: one line, not three
	notes := status["notes"].([]interface{})
	if len(notes) != 1 {
		t.Fatalf("notes = %v, want one line for the torso's joint 1", notes)
	}
	for _, want := range []string{"torso joint 1", "0.5 deg", "3 moves"} {
		if !strings.Contains(notes[0].(string), want) {
			t.Errorf("note %q does not mention %q", notes[0], want)
		}
	}
}

func TestCloseEndsARunningRoutine(t *testing.T) {
	r := newRig(t, nil)
	started := block(r.limbs[RoleRightArm], 2)
	r.do(t, run("wave"))
	<-started
	done := make(chan struct{})
	go func() { r.demo.Close(); close(done) }()
	select {
	case <-done:
	case <-time.After(5 * time.Second):
		t.Fatal("Close did not return")
	}
	if r.limbs[RoleRightArm].stopCount() == 0 {
		t.Error("Close did not stop the arm")
	}
}

// torsoModel is a kinematic model with the G2 torso's link lengths: three
// pitch joints, a roll and a yaw.
func torsoModel(t *testing.T) referenceframe.Model {
	t.Helper()
	sva := []byte(`{"name":"torso","kinematic_param_type":"SVA",
"links":[
 {"id":"l0","parent":"world","translation":{"x":102,"y":0,"z":144}},
 {"id":"l1","parent":"j1","translation":{"x":0,"y":0,"z":360}},
 {"id":"l2","parent":"j2","translation":{"x":0,"y":0,"z":380}},
 {"id":"l3","parent":"j3","translation":{"x":0,"y":0,"z":0}},
 {"id":"l4","parent":"j4","translation":{"x":0,"y":0,"z":149}}],
"joints":[
 {"id":"j1","type":"revolute","parent":"l0","axis":{"x":0,"y":1,"z":0},"min":-62,"max":0.0057},
 {"id":"j2","type":"revolute","parent":"l1","axis":{"x":0,"y":1,"z":0},"min":-0.0057,"max":152},
 {"id":"j3","type":"revolute","parent":"l2","axis":{"x":0,"y":1,"z":0},"min":-109,"max":59.5},
 {"id":"j4","type":"revolute","parent":"l3","axis":{"x":1,"y":0,"z":0},"min":-25,"max":25},
 {"id":"j5","type":"revolute","parent":"l4","axis":{"x":0,"y":0,"z":1},"min":-174.5,"max":174.5}]}`)
	model, err := referenceframe.UnmarshalModelJSON(sva, "torso")
	if err != nil {
		t.Fatal(err)
	}
	return model
}

func TestRangeOfMotionMarksJointsLimitedBySweepDeg(t *testing.T) {
	r := newRig(t, func(hw *Hardware, s *Settings) {
		delete(hw.Limbs, RoleLeftArm)
		delete(hw.Limbs, RoleRightArm)
		delete(hw.Limbs, RoleTorso)
		hw.Grippers = map[string]Gripper{}
		s.Sweep = map[string][]*Limit{RoleHead: {nil, nil, {Min: 0, Max: 10}}}
	})
	cmd := run("range-of-motion")
	cmd["speed"] = 1.0
	r.do(t, cmd)
	status := r.wait(t)
	if status["state"] != "done" {
		t.Fatalf("status = %v", status)
	}
	report := status["report"].([]interface{})
	free := report[0].(map[string]interface{})
	if free["note"] != "" {
		t.Errorf("head joint 1 note = %q, want none", free["note"])
	}
	// head joint 3 spans -40..40 on the rig; the window keeps the sweep inside 0..10
	limited := report[5].(map[string]interface{})
	if limited["joint"].(float64) != 3 || limited["end"] != "max" || !near(limited["target_deg"].(float64), 10) {
		t.Errorf("row = %v", limited)
	}
	if note := limited["note"].(string); !strings.Contains(note, "limited by sweep_deg") || !strings.Contains(note, "0 to 10") {
		t.Errorf("note = %q, want the window", note)
	}
}

func TestARoutineThatWouldPutTheTorsoOnTheFloorIsRefusedBeforeItMoves(t *testing.T) {
	// the knee alone at 124 degrees is what put the G2 face down on the sandbox
	fold := map[string]map[string][]float64{"bow": {RoleTorso: {0, 124, 0, 0, 0}}}
	r := newRig(t, func(_ *Hardware, s *Settings) { s.Poses = fold })
	r.limbs[RoleTorso].kinErr = nil
	r.limbs[RoleTorso].model = torsoModel(t)
	err := r.doErr(t, run("bow"))
	for _, want := range []string{"floor", "bow", "min_clearance_mm"} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("error %q does not mention %q", err, want)
		}
	}
	if r.limbs[RoleTorso].moveCount() != 0 || r.do(t, statusCmd)["state"] != "idle" {
		t.Error("the refused routine moved the torso or changed the state")
	}

	// the squat folds the same knee further and stays upright: allowed
	r.do(t, run("squat"))
	status := r.wait(t)
	if status["state"] != "done" || status["floor_check"] != "passed" {
		t.Errorf("squat: state %v, floor_check %v, error %v", status["state"], status["floor_check"], status["last_error"])
	}
}

func TestTheFloorCheckCanBeTurnedOffAndIsSkippedWithoutKinematics(t *testing.T) {
	fold := map[string]map[string][]float64{"bow": {RoleTorso: {0, 124, 0, 0, 0}}}
	off := newRig(t, func(_ *Hardware, s *Settings) { s.Poses, s.MinClearanceMm = fold, 0 })
	off.limbs[RoleTorso].kinErr = nil
	off.limbs[RoleTorso].model = torsoModel(t)
	off.do(t, run("bow"))
	if status := off.wait(t); status["state"] != "done" || status["floor_check"] != "off" {
		t.Errorf("check off: %v", status)
	}

}

// Review finding 2 and the PM's decision of 2026-12-07: when the torso serves no kinematics the
// floor check cannot run, so the service only lets the torso go where it has been on the real
// simulation: inside the default sweep windows, or into the built-in squat.
func TestWithoutTorsoKinematicsOnlyPlansInsideTheMeasuredSafeRangeRun(t *testing.T) {
	const skipped = "skipped (no kinematics), plan within safe windows"
	// the built-in routines stay inside it
	for _, routine := range []string{"bow", "squat", "range-of-motion"} {
		r := newRig(t, nil)
		reply := r.do(t, run(routine))
		if reply["floor_check"] != skipped {
			t.Errorf("%s: run reply floor_check = %v, want %q", routine, reply["floor_check"], skipped)
		}
		r.do(t, map[string]interface{}{"command": "stop"})
	}
	// the knee alone at 124 degrees is what put the robot on the floor
	fold := newRig(t, func(_ *Hardware, s *Settings) {
		s.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {0, 124, 0, 0, 0}}}
	})
	err := fold.doErr(t, run("bow"))
	for _, want := range []string{"floor check cannot run", "torso joint 2", "124", "0 to 75", "min_clearance_mm"} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("error %q does not mention %q", err, want)
		}
	}
	if fold.limbs[RoleTorso].moveCount() != 0 {
		t.Error("the refused routine moved the torso")
	}
	// opening sweep_deg does not open the gate
	open := newRig(t, func(_ *Hardware, s *Settings) {
		s.Sweep = map[string][]*Limit{RoleTorso: {nil, nil, nil, nil, nil}}
	})
	if err := open.doErr(t, run("range-of-motion")); !strings.Contains(err.Error(), "floor check cannot run") {
		t.Errorf("sweep_deg opened: err = %v", err)
	}
	// a squat deeper than the built-in one, or one that does not keep the body upright, is refused
	for name, pose := range map[string][]float64{"deeper": {-62, 152, -90, 0, 0}, "leaning": {-59, 144, -40, 0, 0}} {
		deep := newRig(t, func(_ *Hardware, s *Settings) {
			s.Poses = map[string]map[string][]float64{"squat": {RoleTorso: pose}}
		})
		if err := deep.doErr(t, run("squat")); !strings.Contains(err.Error(), "floor check cannot run") {
			t.Errorf("%s squat: err = %v", name, err)
		}
	}
	// min_clearance_mm 0 is the person's decision to run without the check
	off := newRig(t, func(_ *Hardware, s *Settings) {
		s.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {0, 124, 0, 0, 0}}}
		s.MinClearanceMm = 0
	})
	if reply := off.do(t, run("bow")); reply["floor_check"] != "off" {
		t.Errorf("check off: floor_check = %v", reply["floor_check"])
	}
}

// Review finding 7: the three ways the floor check could be weakened without a test noticing.
func TestTheFloorCheckLooksAtTheHeadAndComparesWithTheLimit(t *testing.T) {
	cases := map[string][]float64{
		// the torso's end frame stays 554 mm up; the head, 750 mm further along it, comes down to 114 mm
		"head low, end frame high": {0, 75, 59, 0, 0},
		// 213 mm above the floor: clear of it, and inside the 300 mm limit
		"above the floor, inside the limit": {0, 105, 0, 0, 0},
	}
	for name, pose := range cases {
		r := newRig(t, func(_ *Hardware, s *Settings) {
			s.Poses = map[string]map[string][]float64{"bow": {RoleTorso: pose}}
		})
		r.limbs[RoleTorso].kinErr = nil
		r.limbs[RoleTorso].model = torsoModel(t)
		if err := r.doErr(t, run("bow")); !strings.Contains(err.Error(), "of the floor") {
			t.Errorf("%s: err = %v", name, err)
		}
	}
}

func TestTheFloorCheckLooksAlongAStepNotOnlyAtItsEnd(t *testing.T) {
	// one joint swings a 500 mm link, mounted 1000 mm up, from horizontal through straight down
	// to horizontal on the other side: 1000 mm up at both ends of the step, 500 mm in the middle
	sva := []byte(`{"name":"swing","kinematic_param_type":"SVA",
"links":[{"id":"mount","parent":"world","translation":{"x":0,"y":0,"z":1000}},{"id":"link","parent":"j1","translation":{"x":0,"y":0,"z":500}}],
"joints":[{"id":"j1","type":"revolute","parent":"mount","axis":{"x":0,"y":1,"z":0},"min":-360,"max":360}]}`)
	model, err := referenceframe.UnmarshalModelJSON(sva, "swing")
	if err != nil {
		t.Fatal(err)
	}
	torso := newFakeLimb(1)
	torso.pos, torso.model = []float64{90}, model
	s := DefaultSettings()
	s.MinClearanceMm, s.TorsoTopMm, s.FloorZMm = 800, 0, 0
	d := NewDemo(Hardware{Limbs: map[string]Limb{RoleTorso: torso}}, s)
	steps := []Step{
		{Label: "start", Joints: map[string][]float64{RoleTorso: {90}}},
		{Label: "swing under", Joints: map[string][]float64{RoleTorso: {270}}},
	}
	_, err = d.floorCheck(context.Background(), steps, Robot{}, 0)
	if err == nil || !strings.Contains(err.Error(), "swing under") {
		t.Errorf("err = %v, want the step refused for its middle", err)
	}
	// the same two poses reached the short way round stay level: allowed
	steps[1].Joints[RoleTorso] = []float64{90}
	if result, err := d.floorCheck(context.Background(), steps, Robot{}, 0); err != nil || result != "passed" {
		t.Errorf("level step: %v, %v", result, err)
	}
}

// Review finding 1: stop says what did not stop.
func TestStopReportsEachComponentThatDidNotStop(t *testing.T) {
	r := newRig(t, nil)
	started := block(r.limbs[RoleRightArm], 2)
	r.do(t, run("wave"))
	<-started
	r.limbs[RoleRightArm].mu.Lock()
	r.limbs[RoleRightArm].stopErr = errors.New("drive fault 17")
	r.limbs[RoleRightArm].mu.Unlock()
	r.limbs[RoleTorso].mu.Lock()
	r.limbs[RoleTorso].stopHang = true
	r.limbs[RoleTorso].mu.Unlock()

	began := time.Now()
	reply := r.do(t, map[string]interface{}{"command": "stop"})
	if took := time.Since(began); took > 2*time.Second {
		t.Errorf("stop took %v; one hung Stop must cost one timeout (200 ms here), not hold up the rest", took)
	}
	if reply["stopped"] != false {
		t.Errorf("stopped = %v, want false: two components did not stop", reply["stopped"])
	}
	stopped := sprintf("%v", reply["components"])
	if strings.Contains(stopped, "right-arm") || strings.Contains(stopped, "torso") || !strings.Contains(stopped, "left-arm") {
		t.Errorf("components = %v, want the five that stopped and not right-arm or torso", reply["components"])
	}
	failed, _ := reply["failed"].([]interface{})
	if len(failed) != 2 {
		t.Fatalf("failed = %v, want right-arm and torso", reply["failed"])
	}
	byName := map[string]string{}
	for _, f := range failed {
		entry := f.(map[string]interface{})
		byName[entry["component"].(string)] = entry["error"].(string)
	}
	if !strings.Contains(byName["right-arm"], "drive fault 17") {
		t.Errorf("right-arm error = %q", byName["right-arm"])
	}
	if !strings.Contains(byName["torso"], "200ms") {
		t.Errorf("torso error = %q, want it to say Stop did not answer within 200ms", byName["torso"])
	}
	// a clean stop still says so
	clean := newRig(t, nil)
	started = block(clean.limbs[RoleRightArm], 2)
	clean.do(t, run("wave"))
	<-started
	reply = clean.do(t, map[string]interface{}{"command": "stop"})
	if reply["stopped"] != true || len(reply["failed"].([]interface{})) != 0 {
		t.Errorf("clean stop = %v", reply)
	}
}

// Review finding 5: stop does not wait behind a run that is still reading the machine.
func TestStopReturnsWithin100msWhileARunIsStillReadingTheMachine(t *testing.T) {
	r := newRig(t, nil)
	hang := make(chan struct{})
	r.limbs[RoleHead].mu.Lock()
	r.limbs[RoleHead].posHang = hang
	r.limbs[RoleHead].mu.Unlock()
	runErr := make(chan error, 1)
	go func() {
		_, err := r.demo.Do(context.Background(), run("wave"))
		runErr <- err
	}()
	time.Sleep(50 * time.Millisecond) // the run is now waiting on the head's joint positions

	began := time.Now()
	stopped := make(chan map[string]interface{}, 1)
	go func() {
		reply, _ := r.demo.Do(context.Background(), map[string]interface{}{"command": "stop"})
		stopped <- reply
	}()
	select {
	case reply := <-stopped:
		if took := time.Since(began); took > 100*time.Millisecond {
			t.Errorf("stop took %v, want under 100 ms", took)
		}
		if reply["stopped"] != true {
			t.Errorf("stop reply = %v", reply)
		}
	case <-time.After(time.Second):
		t.Errorf("stop had not returned after 1 s; it is waiting behind the run")
		close(hang)
		<-stopped
		hang = nil
	}
	// the run that was being prepared does not start afterward
	select {
	case err := <-runErr:
		if err == nil || !strings.Contains(err.Error(), "stop") {
			t.Errorf("the pending run returned %v, want an error saying stop cancelled it", err)
		}
	case <-time.After(2 * time.Second):
		t.Error("the pending run is still waiting")
	}
	if hang != nil {
		close(hang)
	}
	time.Sleep(20 * time.Millisecond)
	r.do(t, map[string]interface{}{"command": "stop"})
	if state := r.do(t, statusCmd)["state"]; state != "idle" {
		t.Errorf("state = %v, want idle: nothing ran", state)
	}
	if r.limbs[RoleRightArm].moveCount() != 0 {
		t.Error("the cancelled run moved the arm")
	}
}

// Review finding 4: done means every swept joint got where it was sent.
func TestRangeOfMotionMarksShortRowsAndEndsDoneWithWarnings(t *testing.T) {
	r := newRig(t, func(hw *Hardware, _ *Settings) {
		delete(hw.Limbs, RoleLeftArm)
		delete(hw.Limbs, RoleRightArm)
		delete(hw.Limbs, RoleTorso)
		hw.Grippers = map[string]Gripper{}
	})
	head := r.limbs[RoleHead]
	// joint 1 ends 3 degrees past every target (tolerance 2.5); joint 3 never moves at all
	head.onPath = func(_ context.Context, path [][]referenceframe.Input) error {
		arrive(head, path, 0)
		head.mu.Lock()
		if head.pos[0] != 0 {
			head.pos[0] -= 3
		}
		head.pos[2] = 0
		head.mu.Unlock()
		return nil
	}
	cmd := run("range-of-motion")
	cmd["speed"] = 1.0
	r.do(t, cmd)
	status := r.wait(t)
	if status["state"] != "done_with_warnings" {
		t.Fatalf("state = %v, want done_with_warnings", status["state"])
	}
	report := status["report"].([]interface{})
	short := map[string]bool{}
	for _, row := range report {
		entry := row.(map[string]interface{})
		short[sprintf("%v %s", entry["joint"], entry["end"])] = entry["short"].(bool)
	}
	// joint 1 (-40..40, margin 0.05): min target -36, reached -39: 3 off. max target 36, reached 33: 3 off
	// joint 2: on target. joint 3 (-40..40 on the rig): stayed at 0, moved none of its 36 degrees
	want := map[string]bool{"1 min": true, "1 max": true, "2 min": false, "2 max": false, "3 min": true, "3 max": true}
	for key, w := range want {
		if short[key] != w {
			t.Errorf("row %s short = %v, want %v", key, short[key], w)
		}
	}
	warnings := status["warnings"].([]interface{})
	if len(warnings) != 4 {
		t.Fatalf("warnings = %v, want one per short row", warnings)
	}
	if w := warnings[0].(string); !strings.Contains(w, "head joint 1") || !strings.Contains(w, "-36") || !strings.Contains(w, "-39") {
		t.Errorf("warning = %q, want the limb, joint, target and reached", w)
	}
	// a run with nothing short still ends done
	head.mu.Lock()
	head.onPath = nil
	head.mu.Unlock()
	r.do(t, cmd)
	if status := r.wait(t); status["state"] != "done" || len(status["warnings"].([]interface{})) != 0 {
		t.Errorf("clean run: state %v, warnings %v", status["state"], status["warnings"])
	}
}

// Review nit 3: a panic in a routine ends the routine, not the module.
func TestAPanicInARoutineEndsItWithStateError(t *testing.T) {
	r := newRig(t, nil)
	r.grippers[RoleLeftGripper].openPanic = true
	r.do(t, run("wave"))
	status := r.wait(t)
	if status["state"] != "error" || !strings.Contains(status["last_error"].(string), "index out of range") {
		t.Errorf("gripper panic: state %v, last_error %q", status["state"], status["last_error"])
	}
	arm := newRig(t, nil)
	arm.limbs[RoleRightArm].panicOn = 2
	arm.do(t, run("wave"))
	status = arm.wait(t)
	if status["state"] != "error" || !strings.Contains(status["last_error"].(string), "nil map") {
		t.Errorf("arm panic: state %v, last_error %q", status["state"], status["last_error"])
	}
	// the service still answers and runs
	arm.limbs[RoleRightArm].mu.Lock()
	arm.limbs[RoleRightArm].panicOn = 0
	arm.limbs[RoleRightArm].mu.Unlock()
	arm.do(t, run("wave"))
	if status := arm.wait(t); status["state"] != "done" {
		t.Errorf("after the panic: %v", status["state"])
	}
}

// PM decision of 2026-12-07 after the re-review (A and C): without torso kinematics the windows
// hold for one joint at a time. A target that moves more than one torso joint from home runs
// only if it is a built-in pose, at whatever margin the command set.
func TestWithoutTorsoKinematicsCombinedTorsoMovesMustBeBuiltInPoses(t *testing.T) {
	// each joint at the edge of its own window: each was held there alone, never together.
	// With kinematics the floor check refuses this pose (172 mm).
	both := newRig(t, func(_ *Hardware, s *Settings) {
		s.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {0, 75, 56, 0, 0}}}
	})
	err := both.doErr(t, run("bow"))
	for _, want := range []string{"floor check cannot run", "more than one torso joint", "joints 2 and 3", "built-in", "min_clearance_mm"} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("error %q does not mention %q", err, want)
		}
	}
	// a home pose from config is held to the same rule
	home := newRig(t, func(_ *Hardware, s *Settings) {
		s.Home = map[string][]float64{RoleTorso: {-10, 20, 0, 0, 0}}
	})
	if err := home.doErr(t, run("home")); !strings.Contains(err.Error(), "more than one torso joint") {
		t.Errorf("config home: err = %v", err)
	}
	// the built-in squat and bow run at any margin
	for _, margin := range []float64{0, 0.05, 0.1, 0.2, 0.4} {
		for _, routine := range []string{"squat", "bow"} {
			r := newRig(t, nil)
			cmd := run(routine)
			cmd["margin"] = margin
			reply, err := r.demo.Do(context.Background(), cmd)
			if err != nil {
				t.Errorf("%s at margin %v refused: %v", routine, margin, err)
				continue
			}
			if reply["floor_check"] != "skipped (no kinematics), plan within safe windows" {
				t.Errorf("%s at margin %v: floor_check = %v", routine, margin, reply["floor_check"])
			}
			r.do(t, map[string]interface{}{"command": "stop"})
		}
	}
}

// Re-review: the gate holds joint 3 to its window as well as joint 2.
func TestWithoutTorsoKinematicsJointThreeAloneIsHeldToItsWindow(t *testing.T) {
	r := newRig(t, func(_ *Hardware, s *Settings) {
		s.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {0, 0, -80, 0, 0}}}
	})
	err := r.doErr(t, run("bow"))
	for _, want := range []string{"floor check cannot run", "torso joint 3", "-80", "-60 to 56"} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("error %q does not mention %q", err, want)
		}
	}
	// joints with no window may move alone: joint 1 leaned back 59 degrees alone on the sandbox
	lean := newRig(t, func(_ *Hardware, s *Settings) {
		s.Poses = map[string]map[string][]float64{"bow": {RoleTorso: {-50, 0, 0, 0, 0}}}
	})
	lean.do(t, run("bow"))
}

// Re-review: Stop goes out as soon as the routine is cancelled, not after its arm call returns.
func TestStopSendsStopBeforeTheRoutinesArmCallHasReturned(t *testing.T) {
	r := newRig(t, nil)
	arm := r.limbs[RoleRightArm]
	entered, release := make(chan struct{}), make(chan struct{})
	arm.onPath = func(context.Context, [][]referenceframe.Input) error {
		select {
		case <-entered:
		default:
			close(entered)
		}
		<-release // a client that does not return when its context is cancelled
		return nil
	}
	r.do(t, run("wave"))
	<-entered
	replied := make(chan struct{})
	go func() {
		r.demo.Do(context.Background(), map[string]interface{}{"command": "stop"})
		close(replied)
	}()
	deadline := time.Now().Add(time.Second)
	for arm.stopCount() == 0 && time.Now().Before(deadline) {
		time.Sleep(5 * time.Millisecond)
	}
	if arm.stopCount() == 0 {
		t.Errorf("no Stop reached the arm within 1 s while its move call was still out")
	}
	close(release)
	select {
	case <-replied:
	case <-time.After(5 * time.Second):
		t.Fatal("stop never replied")
	}
	if state := r.do(t, statusCmd)["state"]; state != "stopped" {
		t.Errorf("state = %v", state)
	}
}

// Re-review nit 3: a panic in a joint read while a limb settles ends the routine, not the module.
func TestAPanicInAJointReadWhileSettlingEndsTheRoutineWithStateError(t *testing.T) {
	r := newRig(t, func(hw *Hardware, _ *Settings) {
		delete(hw.Limbs, RoleLeftArm)
		delete(hw.Limbs, RoleRightArm)
		delete(hw.Limbs, RoleTorso)
		hw.Grippers = map[string]Gripper{}
		hw.Base = nil
	})
	head := r.limbs[RoleHead]
	head.onPath = func(ctx context.Context, path [][]referenceframe.Input) error {
		head.mu.Lock()
		head.posPanicOn = head.posReads + 1 // the next read, which is the settle loop's
		head.mu.Unlock()
		<-ctx.Done()
		return ctx.Err()
	}
	r.do(t, run("look-around"))
	status := r.wait(t)
	if status["state"] != "error" || !strings.Contains(status["last_error"].(string), "nil pointer in the joint read") {
		t.Errorf("state %v, last_error %q", status["state"], status["last_error"])
	}
}
