package motiondemo

import (
	"context"
	"errors"
	"math"
	"sort"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/golang/geo/r3"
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
	return nil
}

// fakeLimb is an arm-like component that reaches every target at once and
// records it.
type fakeLimb struct {
	mu        sync.Mutex
	pos       []float64   // degrees
	moves     [][]float64 // degrees
	stops     int
	limits    []Limit // served as kinematics when set
	kinErr    error
	onMove    func(ctx context.Context, n int) error // n counts moves from 1
	shortBy   float64                                // stop this many degrees short of each target
	log       *eventLog
	name      string
	moveDelay time.Duration
}

func newFakeLimb(dof int) *fakeLimb { return &fakeLimb{pos: make([]float64, dof)} }

func (f *fakeLimb) JointPositions(context.Context, map[string]interface{}) ([]referenceframe.Input, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	out := make([]referenceframe.Input, len(f.pos))
	for i, v := range f.pos {
		out[i] = v * math.Pi / 180
	}
	return out, nil
}

func (f *fakeLimb) MoveToJointPositions(ctx context.Context, p []referenceframe.Input, _ map[string]interface{}) error {
	f.mu.Lock()
	n := len(f.moves) + 1
	hook := f.onMove
	f.mu.Unlock()
	if hook != nil {
		if err := hook(ctx, n); err != nil {
			return err
		}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	deg := make([]float64, len(p))
	for i, v := range p {
		deg[i] = v * 180 / math.Pi
	}
	f.moves = append(f.moves, deg)
	f.pos = make([]float64, len(deg))
	for i, v := range deg {
		f.pos[i] = v - f.shortBy
	}
	f.log.add(f.name + " move")
	return nil
}

func (f *fakeLimb) Kinematics(context.Context) (referenceframe.Model, error) {
	if f.kinErr != nil {
		return nil, f.kinErr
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

func (f *fakeLimb) Stop(context.Context, map[string]interface{}) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.stops++
	return nil
}

func (f *fakeLimb) moveCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return len(f.moves)
}

func (f *fakeLimb) stopCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.stops
}

type eventLog struct {
	mu     sync.Mutex
	events []string
}

func (l *eventLog) add(e string) {
	if l == nil {
		return
	}
	l.mu.Lock()
	defer l.mu.Unlock()
	l.events = append(l.events, e)
}

type fakeGripper struct {
	mu    sync.Mutex
	calls []string
	stops int
	err   error
}

func (g *fakeGripper) Open(context.Context, map[string]interface{}) error {
	g.mu.Lock()
	defer g.mu.Unlock()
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
	return Pace{Speed: 0.5, MaxJointDegS: 60, TickHz: 10, MaxBaseMmS: 300, MaxBaseDegS: 40, Now: clock.Now, Sleep: clock.Sleep}
}

func TestExecutePacesAJointMoveAtTheAskedSpeed(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(2)
	hw := Hardware{Limbs: map[string]Limb{RoleTorso: limb}}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleTorso: {90, -45}}}}
	start := clock.Now()
	if err := Execute(context.Background(), hw, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	// 90 degrees at 0.5 x 60 deg/s is 3 s: 30 waypoints at 10 Hz, 3 degrees apart on the
	// joint that moves furthest, and the other joint arrives at the same time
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
	if got := clock.Now().Sub(start); got != 3*time.Second {
		t.Errorf("took %v of paced time, want 3s", got)
	}
}

func TestExecuteSpeedScalesTheStepSize(t *testing.T) {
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

func TestExecuteSendsOneMoveWhenAlreadyAtTheTarget(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleHead: {0}}}}
	if err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleHead: limb}}, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	if len(limb.moves) != 1 {
		t.Errorf("%d moves, want 1", len(limb.moves))
	}
}

func TestExecuteMovesLimbsOfOneStepTogether(t *testing.T) {
	clock := &fakeClock{}
	log := &eventLog{}
	left, right := newFakeLimb(1), newFakeLimb(1)
	left.name, left.log, right.name, right.log = "left", log, "right", log
	hw := Hardware{Limbs: map[string]Limb{RoleLeftArm: left, RoleRightArm: right}}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleLeftArm: {30}, RoleRightArm: {-15}}}}
	if err := Execute(context.Background(), hw, steps, testPace(clock), nil); err != nil {
		t.Fatal(err)
	}
	if len(left.moves) != 10 || len(right.moves) != 10 {
		t.Fatalf("waypoints = %d and %d, want 10 each", len(left.moves), len(right.moves))
	}
	// interleaved tick by tick: never two ticks of one arm before the other's
	for i := 0; i < len(log.events); i += 2 {
		pair := []string{log.events[i], log.events[i+1]}
		sort.Strings(pair)
		if pair[0] != "left move" || pair[1] != "right move" {
			t.Fatalf("tick %d moved %v", i/2, pair)
		}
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
	// speed 0.5: 150 mm/s and 20 deg/s; the strafe holds a sideways velocity for 300/150 = 2 s, then stops
	want := "straight -400 at 150,spin -90 at 20,velocity x=-150 y=0 z=0,stop,stop"
	if got := strings.Join(base.calls, ","); got != want {
		t.Errorf("base calls = %s\nwant        %s", got, want)
	}
	if got := clock.Now().Sub(start); got != 3*time.Second {
		t.Errorf("paced time = %v, want 2s of strafe and 1s of pause", got)
	}
}

func TestExecuteStopsAtTheFirstError(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	limb.onMove = func(_ context.Context, n int) error {
		if n == 3 {
			return errors.New("arm torso did not reach target within 30.0s")
		}
		return nil
	}
	steps := []Step{
		{Label: "lean", Joints: map[string][]float64{RoleTorso: {30}}},
		{Label: "never", Joints: map[string][]float64{RoleTorso: {0}}},
	}
	err := Execute(context.Background(), Hardware{Limbs: map[string]Limb{RoleTorso: limb}}, steps, testPace(clock), nil)
	if err == nil || !strings.Contains(err.Error(), "did not reach target") || !strings.Contains(err.Error(), "lean") {
		t.Fatalf("err = %v, want the arm's error with the step's label", err)
	}
	if len(limb.moves) != 2 {
		t.Errorf("%d moves after the failure, want none", len(limb.moves)-2)
	}
}

func TestExecuteStopsWhenCancelled(t *testing.T) {
	clock := &fakeClock{}
	limb := newFakeLimb(1)
	ctx, cancel := context.WithCancel(context.Background())
	limb.onMove = func(_ context.Context, n int) error {
		if n == 4 {
			cancel()
		}
		return nil
	}
	steps := []Step{{Label: "a", Joints: map[string][]float64{RoleTorso: {60}}}}
	err := Execute(ctx, Hardware{Limbs: map[string]Limb{RoleTorso: limb}}, steps, testPace(clock), nil)
	if !errors.Is(err, context.Canceled) {
		t.Fatalf("err = %v, want context.Canceled", err)
	}
	if len(limb.moves) != 4 {
		t.Errorf("%d moves, want 4: none after the cancel", len(limb.moves))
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
