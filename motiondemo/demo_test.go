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

	// the rig's torso serves no kinematics unless a test gives it a model
	blind := newRig(t, func(_ *Hardware, s *Settings) { s.Poses = fold })
	blind.do(t, run("bow"))
	status := blind.wait(t)
	if got, _ := status["floor_check"].(string); status["state"] != "done" || !strings.HasPrefix(got, "skipped") {
		t.Errorf("no kinematics: %v", status)
	}
}
