package motiondemo

import (
	"context"
	"errors"
	"math"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
)

// fakeClock makes pacing instant: Sleep advances Now.
type fakeClock struct {
	mu  sync.Mutex
	now time.Time
}

func (c *fakeClock) Now() time.Time {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.now
}

func (c *fakeClock) Sleep(ctx context.Context, d time.Duration) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	c.mu.Lock()
	c.now = c.now.Add(d)
	c.mu.Unlock()
	time.Sleep(200 * time.Microsecond) // let the goroutines a real wait would let run, run
	return nil
}

// fakeLimb is an arm-like component that reaches every target at once and
// records it.
type fakeLimb struct {
	mu      sync.Mutex
	pos     []float64   // degrees
	moves   [][]float64 // every waypoint received, degrees
	paths   []int       // waypoints per call
	options []*arm.MoveOptions
	calls   int
	stops   int
	limits  []Limit              // served as kinematics when set
	model   referenceframe.Model // served as kinematics when set
	kinErr  error
	onMove  func(ctx context.Context, n int) error // n counts calls from 1
	// onPath replaces the move: it gets the waypoints and decides where the limb ends up
	onPath     func(ctx context.Context, path [][]referenceframe.Input) error
	drift      float64       // each JointPositions read moves joint 1 by this much, as a limb still in motion
	stopErr    error         // Stop returns this
	stopHang   bool          // Stop blocks until its context ends
	posHang    chan struct{} // JointPositions blocks until this closes or the context ends
	panicOn    int           // the nth move panics
	posPanicOn int           // the nth JointPositions read panics
	posReads   int
	shortBy    float64 // stop this many degrees short of each target
}

func newFakeLimb(dof int) *fakeLimb { return &fakeLimb{pos: make([]float64, dof)} }

func (f *fakeLimb) JointPositions(ctx context.Context, _ map[string]interface{}) ([]referenceframe.Input, error) {
	f.mu.Lock()
	hang := f.posHang
	f.posReads++
	panicNow := f.posPanicOn != 0 && f.posReads >= f.posPanicOn
	f.mu.Unlock()
	if panicNow {
		panic("nil pointer in the joint read")
	}
	if hang != nil {
		select {
		case <-hang:
		case <-ctx.Done():
			return nil, ctx.Err()
		}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	if f.drift != 0 {
		f.pos[0] += f.drift
		f.drift = -f.drift
	}
	out := make([]referenceframe.Input, len(f.pos))
	for i, v := range f.pos {
		out[i] = v * math.Pi / 180
	}
	return out, nil
}

func (f *fakeLimb) MoveThroughJointPositions(
	ctx context.Context, path [][]referenceframe.Input, options *arm.MoveOptions, _ map[string]interface{},
) error {
	f.mu.Lock()
	f.calls++
	n := f.calls
	hook := f.onMove
	pathHook := f.onPath
	panicNow := f.panicOn == n
	f.mu.Unlock()
	if panicNow {
		panic("nil map in the arm client")
	}
	if pathHook != nil {
		return pathHook(ctx, path)
	}
	if hook != nil {
		if err := hook(ctx, n); err != nil {
			return err
		}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	f.options = append(f.options, options)
	f.paths = append(f.paths, len(path))
	for _, p := range path {
		deg := make([]float64, len(p))
		for i, v := range p {
			deg[i] = v * 180 / math.Pi
		}
		f.moves = append(f.moves, deg)
		f.pos = make([]float64, len(deg))
		for i, v := range deg {
			f.pos[i] = v - f.shortBy
		}
	}
	return nil
}

func (f *fakeLimb) Kinematics(context.Context) (referenceframe.Model, error) {
	if f.kinErr != nil {
		return nil, f.kinErr
	}
	if f.model != nil {
		return f.model, nil
	}
	if f.model != nil {
		return f.model, nil
	}
	if f.limits == nil {
		return nil, errors.New("no kinematics")
	}
	frames := make([]referenceframe.Frame, len(f.limits))
	for i, l := range f.limits {
		frame, err := referenceframe.NewRotationalFrame(
			"j"+string(rune('1'+i)), r3AA(), referenceframe.Limit{Min: l.Min * math.Pi / 180, Max: l.Max * math.Pi / 180})
		if err != nil {
			return nil, err
		}
		frames[i] = frame
	}
	return referenceframe.NewSerialModel("fake", frames)
}

func (f *fakeLimb) Stop(ctx context.Context, _ map[string]interface{}) error {
	f.mu.Lock()
	f.stops++
	err, hang := f.stopErr, f.stopHang
	f.mu.Unlock()
	if hang {
		<-ctx.Done()
		return ctx.Err()
	}
	return err
}

func (f *fakeLimb) moveCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.calls
}

func (f *fakeLimb) stopCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.stops
}

type fakeGripper struct {
	mu        sync.Mutex
	calls     []string
	stops     int
	err       error
	openPanic bool
}

func (g *fakeGripper) Open(context.Context, map[string]interface{}) error {
	g.mu.Lock()
	defer g.mu.Unlock()
	if g.openPanic {
		panic("index out of range in the gripper client")
	}
	g.calls = append(g.calls, "open")
	return g.err
}

func (g *fakeGripper) Grab(context.Context, map[string]interface{}) (bool, error) {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.calls = append(g.calls, "grab")
	return false, g.err
}

func (g *fakeGripper) Stop(context.Context, map[string]interface{}) error {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.stops++
	return nil
}

type fakeBase struct {
	mu    sync.Mutex
	calls []string
	stops int
}

func (b *fakeBase) record(s string) {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.calls = append(b.calls, s)
}

func (b *fakeBase) MoveStraight(_ context.Context, mm int, mmPerSec float64, _ map[string]interface{}) error {
	b.record(sprintf("straight %d at %.0f", mm, mmPerSec))
	return nil
}

func (b *fakeBase) Spin(_ context.Context, deg, degPerSec float64, _ map[string]interface{}) error {
	b.record(sprintf("spin %.0f at %.0f", deg, degPerSec))
	return nil
}

func (b *fakeBase) SetVelocity(_ context.Context, linear, angular r3.Vector, _ map[string]interface{}) error {
	b.record(sprintf("velocity x=%.0f y=%.0f z=%.0f", linear.X, linear.Y, angular.Z))
	return nil
}

func (b *fakeBase) Stop(context.Context, map[string]interface{}) error {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.stops++
	b.calls = append(b.calls, "stop")
	return nil
}

func testPace(clock *fakeClock) Pace {
	return Pace{Speed: 0.5, MaxJointDegS: 60, WaypointHz: 10, MaxBaseMmS: 300, MaxBaseDegS: 40, StrafeLeadSec: 0.5,
		ReachToleranceDeg: 1.5, SettlePoll: 300 * time.Millisecond, Now: clock.Now, Sleep: clock.Sleep}
}

func TestExecuteSendsAJointMoveAsOneCallWithWaypointsSpacedForTheAskedSpeed(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(2)
	hw := Hardware{Limbs: map[string]Limb{RoleTorso: limb}}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleTorso: {90, -45}}}}
	if err := Execute(context.Background(), hw, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	// Found on the sandbox: one MoveToJointPositions per waypoint took 0.6 s each, because the
	// arm waits to settle on every one. A move is one call; the arm streams the waypoints.
	if limb.calls != 1 {
		t.Fatalf("%d calls to the arm, want 1", limb.calls)
	}
	// 90 degrees at 0.5 x 60 deg/s, for an arm that streams 10 waypoints a second: 30 waypoints,
	// 3 degrees apart on the joint that moves furthest; the other joint arrives at the same time
	if len(limb.moves) != 30 {
		t.Fatalf("%d waypoints, want 30", len(limb.moves))
	}
	prev := []float64{0, 0}
	for i, m := range limb.moves {
		if !near(m[0]-prev[0], 3) || !near(m[1]-prev[1], -1.5) {
			t.Fatalf("waypoint %d steps by %v, %v; want 3, -1.5", i, m[0]-prev[0], m[1]-prev[1])
		}
		prev = m
	}
	if !near(prev[0], 90) || !near(prev[1], -45) {
		t.Errorf("last waypoint = %v, want the target exactly", prev)
	}
	// an arm that honors a velocity limit gets the same speed that way
	if o := limb.options[0]; o == nil || !near(o.MaxVelRads, 30*math.Pi/180) {
		t.Errorf("options = %+v, want MaxVelRads for 30 deg/s", o)
	}
}

func TestExecuteSpeedScalesTheWaypointSpacing(t *testing.T) {
	count := func(speed float64) int {
		clock := &fakeClock{}
		limb := newFakeLimb(1)
		pace := testPace(clock)
		pace.Speed = speed
		steps := []Step{{Label: "a", Joints: map[string][]float64{RoleHead: {60}}}}
		if err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleHead: limb}}, steps, pace, nil); err != nil {
			t.Fatal(err)
		}
		return len(limb.moves)
	}
	if full, quarter := count(1), count(0.25); full != 10 || quarter != 40 {
		t.Errorf("waypoints at speed 1 and 0.25 = %d and %d, want 10 and 40", full, quarter)
	}
}

func TestExecuteSendsOneWaypointWhenAlreadyAtTheTarget(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleHead: {0}}}}
	if err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleHead: limb}}, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	if len(limb.moves) != 1 {
		t.Errorf("%d waypoints, want 1", len(limb.moves))
	}
}

func TestExecuteMovesLimbsOfOneStepTogether(t *testing.T) {
	clock := &fakeClock{}
	left, right := newFakeLimb(1), newFakeLimb(1)
	// each arm's move returns only once the other's has begun: a serial executor would hang
	leftIn, rightIn := make(chan struct{}), make(chan struct{})
	meet := func(mine, other chan struct{}) func(context.Context, int) error {
		return func(context.Context, int) error {
			close(mine)
			select {
			case <-other:
				return nil
			case <-time.After(5 * time.Second):
				return errors.New("the other arm never started")
			}
		}
	}
	left.onMove, right.onMove = meet(leftIn, rightIn), meet(rightIn, leftIn)
	hw := Hardware{Limbs: map[string]Limb{RoleLeftArm: left, RoleRightArm: right}}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleLeftArm: {30}, RoleRightArm: {-15}}}}
	if err := Execute(context.Background(), hw, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	// the same number of waypoints, so two arms streaming at the same rate arrive together
	if len(left.moves) != 10 || len(right.moves) != 10 {
		t.Fatalf("waypoints = %d and %d, want 10 each", len(left.moves), len(right.moves))
	}
}

func TestExecuteReportsStepsAndMeasuresProbes(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(2)
	limb.shortBy = 0.25
	var seen []string
	var results []ProbeResult
	obs := &Observer{
		Step:  func(i int, s Step) { seen = append(seen, sprintf("%d %s", i, s.Label)) },
		Probe: func(r ProbeResult) { results = append(results, r) },
	}
	steps := []Step{
		{Label: "to min", Joints: map[string][]float64{RoleTorso: {0, -30}}, Probe: &Probe{Role: RoleTorso, Joint: 1, End: "min"}},
		{Label: "back", Joints: map[string][]float64{RoleTorso: {0, 0}}},
	}
	if err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleTorso: limb}}, steps, testPace(clock), obs); err != nil {
		t.Fatal(err)
	}
	if strings.Join(seen, ",") != "0 to min,1 back" {
		t.Errorf("steps seen = %v", seen)
	}
	if len(results) != 1 {
		t.Fatalf("%d probe results, want 1", len(results))
	}
	r := results[0]
	if r.Role != RoleTorso || r.Joint != 1 || r.End != "min" || !near(r.TargetDeg, -30) || !near(r.ReachedDeg, -30.25) {
		t.Errorf("probe = %+v", r)
	}
}

func TestExecuteGrippersBaseAndPause(t *testing.T) {
	clock := &fakeClock{}
	lg, rg, base := &fakeGripper{}, &fakeGripper{}, &fakeBase{}
	hw := Hardware{Grippers: map[string]Gripper{RoleLeftGripper: lg, RoleRightGripper: rg}, Base: base}
	steps := []Step{
		{Label: "close", Grippers: map[string]string{RoleLeftGripper: GripClose, RoleRightGripper: GripOpen}},
		{Label: "fwd", Base: &BaseMove{BaseStraight, -400}},
		{Label: "spin", Base: &BaseMove{BaseSpin, -90}},
		{Label: "strafe", Base: &BaseMove{BaseStrafe, -300}, PauseSec: 1},
		{Label: "halt", Base: &BaseMove{Kind: BaseStop}},
	}
	start := clock.Now()
	if err := Execute(context.Background(), hw, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	if strings.Join(lg.calls, ",") != "grab" || strings.Join(rg.calls, ",") != "open" {
		t.Errorf("gripper calls = %v, %v", lg.calls, rg.calls)
	}
	// speed 0.5: 150 mm/s and 20 deg/s; the strafe holds a sideways velocity for 300/150 = 2 s plus
	// the 0.5 s the wheels are given to turn sideways, then stops
	want := "straight -400 at 150,spin -90 at 20,velocity x=-150 y=0 z=0,stop,stop"
	if got := strings.Join(base.calls, ","); got != want {
		t.Errorf("base calls = %s\nwant        %s", got, want)
	}
	if got := clock.Now().Sub(start); got != 3500*time.Millisecond {
		t.Errorf("paced time = %v, want 2.5s of strafe and 1s of pause", got)
	}
}

func TestExecuteStopsAtTheFirstError(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	limb.onMove = func(_ context.Context, n int) error {
		if n == 2 {
			return errors.New("arm torso did not reach target within 30.0s")
		}
		return nil
	}
	steps := []Step{
		{Label: "first", Joints: map[string][]float64{RoleTorso: {10}}},
		{Label: "lean", Joints: map[string][]float64{RoleTorso: {30}}},
		{Label: "never", Joints: map[string][]float64{RoleTorso: {0}}},
	}
	err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleTorso: limb}}, steps, testPace(clock), nil)
	if err == nil || !strings.Contains(err.Error(), "did not reach target") || !strings.Contains(err.Error(), "lean") {
		t.Fatalf("err = %v, want the arm's error with the step's label", err)
	}
	if limb.calls != 2 {
		t.Errorf("%d calls after the failure, want none", limb.calls-2)
	}
}

func TestExecuteStopsWhenCancelled(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	ctx, cancel := context.WithCancel(context.Background())
	limb.onMove = func(ctx context.Context, n int) error {
		cancel()
		return ctx.Err()
	}
	steps := []Step{
		{Label: "a", Joints: map[string][]float64{RoleTorso: {60}}},
		{Label: "b", Joints: map[string][]float64{RoleTorso: {0}}},
	}
	err := Execute(ctx, Hardware{Limbs: map[string]Limb{RoleTorso: limb}}, steps, testPace(clock), nil)
	if !errors.Is(err, context.Canceled) {
		t.Fatalf("err = %v, want context.Canceled", err)
	}
	if limb.calls != 1 {
		t.Errorf("%d calls, want 1: none after the cancel", limb.calls)
	}
}

func TestExecuteRejectsAStepForMissingHardware(t *testing.T) {
	clock := &fakeClock{}
	for _, s := range []Step{
		{Label: "a", Joints: map[string][]float64{RoleHead: {1}}},
		{Label: "b", Grippers: map[string]string{RoleLeftGripper: GripOpen}},
		{Label: "c", Base: &BaseMove{BaseSpin, 10}},
	} {
		if err := Execute(context.Background(), Hardware{}, []Step{s}, testPace(clock), nil); err == nil {
			t.Errorf("step %s: want an error", s.Label)
		}
	}
}

// Found on the sandbox: with the right elbow folded, the G2's shoulder joint settles 0.5 degrees
// off its target, just outside the isaac-sim arm's own tolerance, so the arm never reports the
// move done and fails it after 30 s.

// arrive puts the limb short of the last waypoint by `short` degrees on joint 1, as a drive under
// load does, without the arm call returning.
func arrive(limb *fakeLimb, path [][]referenceframe.Input, short float64) {
	limb.mu.Lock()
	defer limb.mu.Unlock()
	last := path[len(path)-1]
	limb.pos = make([]float64, len(last))
	for i, v := range last {
		limb.pos[i] = v * 180 / math.Pi
	}
	limb.pos[0] -= short
}

func TestExecuteAcceptsALimbThatSettledWithinToleranceWhileTheArmStillWaits(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(2)
	cancelled := make(chan struct{})
	limb.onPath = func(ctx context.Context, path [][]referenceframe.Input) error {
		arrive(limb, path, 0.5)
		<-ctx.Done() // the arm waits for a convergence that never comes
		close(cancelled)
		return ctx.Err()
	}
	var notes []string
	obs := &Observer{Note: func(role string, joint int, off float64, _ string) {
		notes = append(notes, sprintf("%s joint %d off %.1f", role, joint, off))
	}}
	steps := []Step{{Label: "fold", Joints: map[string][]float64{RoleRightArm: {0, -133}}}}
	done := make(chan error, 1)
	go func() {
		done <- Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleRightArm: limb}}, steps, testPace(clock), obs)
	}()
	select {
	case err := <-done:
		if err != nil {
			t.Fatalf("err = %v, want the step accepted", err)
		}
	case <-time.After(5 * time.Second):
		t.Fatal("Execute waited for the arm instead of accepting the settled limb")
	}
	select {
	case <-cancelled:
	case <-time.After(5 * time.Second):
		t.Error("the arm's call was left running")
	}
	if len(notes) != 1 || notes[0] != "right_arm joint 1 off 0.5" {
		t.Errorf("notes = %v, want one saying how far off the right arm settled", notes)
	}
}

func TestExecuteKeepsWaitingWhileALimbIsOutsideToleranceOrStillMoving(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	release := make(chan struct{})
	limb.onPath = func(ctx context.Context, path [][]referenceframe.Input) error {
		arrive(limb, path, 5) // 5 degrees short: not there
		select {
		case <-release:
			arrive(limb, path, 0)
			return nil
		case <-ctx.Done():
			return ctx.Err()
		}
	}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleHead: {30}}}}
	done := make(chan error, 1)
	go func() {
		done <- Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleHead: limb}}, steps, testPace(clock), nil)
	}()
	select {
	case err := <-done:
		t.Fatalf("Execute returned (%v) with the limb 5 degrees short", err)
	case <-time.After(100 * time.Millisecond):
	}
	close(release)
	if err := <-done; err != nil {
		t.Fatal(err)
	}
}

func TestExecuteAcceptsAnArmErrorOnlyWhenTheLimbIsWithinTolerance(t *testing.T) {
	timeout := errors.New("arm right-arm did not converge on final waypoint 67/67 within 30.0s (stuck joints: j0: at -0.5 want 0.0)")
	result := func(short float64) error {
		clock := &fakeClock{}
		limb := newFakeLimb(1)
		limb.onPath = func(_ context.Context, path [][]referenceframe.Input) error {
			// the limb is still drifting when the arm gives up, so the settle rule has not fired
			limb.mu.Lock()
			limb.drift = 0.2
			limb.mu.Unlock()
			arrive(limb, path, short)
			return timeout
		}
		steps := []Step{{Label: "a", Joints: map[string][]float64{RoleRightArm: {30}}}}
		return Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleRightArm: limb}}, steps, testPace(clock), nil)
	}
	if err := result(1.0); err != nil {
		t.Errorf("1 degree short: err = %v, want the step accepted", err)
	}
	if err := result(4.0); err == nil || !strings.Contains(err.Error(), "did not converge") {
		t.Errorf("4 degrees short: err = %v, want the arm's error", err)
	}
}

// Review finding 7: a limb that passes through the target without stopping is not there yet.
func TestExecuteDoesNotAcceptALimbStillMovingInsideTheTolerance(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	release := make(chan struct{})
	limb.onPath = func(ctx context.Context, path [][]referenceframe.Input) error {
		arrive(limb, path, 0)
		limb.mu.Lock()
		limb.drift = 0.2 // every read finds it 0.2 degrees from the last: inside the tolerance, never still
		limb.mu.Unlock()
		select {
		case <-release:
			return nil
		case <-ctx.Done():
			return ctx.Err()
		}
	}
	var notes int
	obs := &Observer{Note: func(string, int, float64, string) { notes++ }}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleHead: {30}}}}
	done := make(chan error, 1)
	go func() {
		done <- Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleHead: limb}}, steps, testPace(clock), obs)
	}()
	select {
	case err := <-done:
		t.Fatalf("Execute returned (%v) while the limb was still moving", err)
	case <-time.After(150 * time.Millisecond):
	}
	close(release)
	if err := <-done; err != nil {
		t.Fatal(err)
	}
	if notes != 0 {
		t.Errorf("%d moves accepted on the service's tolerance, want none", notes)
	}
}

// Review nit 1: a limb exactly on target has no "joint 0".
func TestANoteNamesARealJointWhenTheLimbIsExactlyOnTarget(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(2)
	limb.onPath = func(ctx context.Context, path [][]referenceframe.Input) error {
		arrive(limb, path, 0)
		<-ctx.Done()
		return ctx.Err()
	}
	joint := -1
	obs := &Observer{Note: func(_ string, j int, _ float64, _ string) { joint = j }}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleHead: {10, 20}}}}
	if err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleHead: limb}}, steps, testPace(clock), obs); err != nil {
		t.Fatal(err)
	}
	if joint < 1 || joint > 2 {
		t.Errorf("note names joint %d; joints are numbered from 1", joint)
	}
}

func TestExecuteRecordsWhereAProbedJointStarted(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(2)
	limb.pos = []float64{0, 12}
	var got []ProbeResult
	obs := &Observer{Probe: func(r ProbeResult) { got = append(got, r) }}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleTorso: {0, -30}}, Probe: &Probe{Role: RoleTorso, Joint: 1, End: "min"}}}
	if err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleTorso: limb}}, steps, testPace(clock), obs); err != nil {
		t.Fatal(err)
	}
	if len(got) != 1 || !near(got[0].StartDeg, 12) {
		t.Errorf("probe = %+v, want StartDeg 12", got)
	}
}
