package motiondemo

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sort"
	"strings"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

// Commands are the DoCommands the service answers.
const Commands = "list, run, status, stop, home, limits"

// DefaultNames are the component names of the agibot-g2-isaac fragment.
func DefaultNames() map[string]string {
	return map[string]string{
		RoleLeftArm: "left-arm", RoleRightArm: "right-arm", RoleTorso: "torso", RoleHead: "head",
		RoleLeftGripper: "left-gripper", RoleRightGripper: "right-gripper", RoleBase: "base",
	}
}

// Settings is the service's configuration after defaults.
type Settings struct {
	Names             map[string]string               // role -> component name
	LimitsDeg         map[string][]*Limit             // per-joint overrides; nil keeps the model's
	Home              map[string][]float64            // home_deg
	Poses             map[string]map[string][]float64 // poses
	Sweep             map[string][]*Limit             // sweep_deg: range-of-motion windows
	Listing           *Listing                        // fallback limits; nil for none
	ReachToleranceDeg float64                         // the service's own "the limb is there" tolerance
	MinClearanceMm    float64                         // floor check; 0 turns it off
	TorsoTopMm        float64                         // highest point above the torso's end frame
	FloorZMm          float64                         // the floor's height in the torso's frame
	MaxJointDegS      float64                         // joint speed at speed 1
	MaxBaseMmS        float64                         // base speed at speed 1
	MaxBaseDegS       float64                         // base turn rate at speed 1
	WaypointHz        float64                         // rate the arm streams waypoints at
	DefaultSpeed      float64
	DefaultMargin     float64
	Strafe            bool
	StrafeLeadSec     float64
	StopTimeout       time.Duration // how long stop waits for each component\'s Stop
	DriveDistanceMm   float64
	DriveAngleDeg     float64
	Now               func() time.Time
	Sleep             func(ctx context.Context, d time.Duration) error
}

// DefaultSettings returns the settings of an empty config, without a listing.
func DefaultSettings() Settings {
	return Settings{
		Names:        DefaultNames(),
		MaxJointDegS: 100, MaxBaseMmS: 300, MaxBaseDegS: 45, WaypointHz: 50, ReachToleranceDeg: 2.5,
		DefaultSpeed: 0.5, DefaultMargin: 0.05,
		MinClearanceMm: 300, TorsoTopMm: 750, FloorZMm: -40,
		Strafe: true, StrafeLeadSec: 0.8, StopTimeout: 5 * time.Second, DriveDistanceMm: 500, DriveAngleDeg: 90,
		Now: time.Now, Sleep: RealSleep,
	}
}

// Demo answers the DoCommands and runs one routine at a time in the
// background.
type Demo struct {
	hw       Hardware
	settings Settings

	opMu sync.Mutex // serializes run, home, stop and Close

	mu    sync.Mutex // guards everything below
	seq   int
	state string // idle, running, done, done_with_warnings, stopped, failed, error
	// stopGen counts stop commands; a run that was being prepared when one
	// arrived does not start. preparing holds the cancel of each such run.
	stopGen   int
	prepSeq   int
	preparing map[int]context.CancelFunc
	run       runState
	cancel    context.CancelFunc
	done      chan struct{}
	moved     map[string]bool
}

// acceptance counts the moves of one joint the service accepted on its own
// tolerance.
type acceptance struct {
	moves int
	worst float64
}

type runState struct {
	id        string
	routine   string
	speed     float64
	margin    float64
	steps     int
	step      int // 1-based index of the current step; 0 before the first
	stepName  string
	completed int
	lastError string
	skipped   []string
	sources   map[string]string
	floor     string
	report    []ProbeResult
	notes     map[string]*acceptance
	noteKeys  []string
	started   time.Time
	ended     time.Time
}

// NewDemo returns a Demo for the hardware. It moves nothing.
func NewDemo(hw Hardware, settings Settings) *Demo {
	return &Demo{hw: hw, settings: settings, state: "idle", moved: map[string]bool{}, preparing: map[int]context.CancelFunc{}}
}

// Do answers one DoCommand. Every command returns promptly: run and home
// start the routine in the background and return its run id.
func (d *Demo) Do(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	name, ok := cmd["command"].(string)
	if !ok {
		return nil, fmt.Errorf(`need {"command": "<name>"}; the commands are %s`, Commands)
	}
	switch name {
	case "list":
		return d.list(), nil
	case "status":
		return d.status(), nil
	case "limits":
		return d.limits(ctx), nil
	case "stop":
		return d.stop(), nil
	case "run":
		routine, ok := cmd["routine"].(string)
		if !ok || routine == "" {
			return nil, fmt.Errorf(`run needs "routine": the name of a routine; {"command": "list"} names them`)
		}
		return d.start(ctx, routine, cmd, false)
	case "home":
		return d.start(ctx, "home", cmd, true)
	}
	return nil, fmt.Errorf("no command named %q; the commands are %s", name, Commands)
}

func (d *Demo) list() map[string]interface{} {
	routines := []interface{}{}
	for _, info := range Routines() {
		routines = append(routines, map[string]interface{}{"name": info.Name, "description": info.Description})
	}
	return map[string]interface{}{"routines": routines}
}

// number reads an optional number from a command.
func number(cmd map[string]interface{}, key string, fallback float64) (float64, error) {
	raw, ok := cmd[key]
	if !ok || raw == nil {
		return fallback, nil
	}
	switch v := raw.(type) {
	case float64:
		return v, nil
	case int:
		return float64(v), nil
	}
	return 0, fmt.Errorf("%s must be a number, got %v", key, raw)
}

// limbLimits resolves the limits of one limb from config, its kinematics or
// the listing.
func (d *Demo) limbLimits(ctx context.Context, role string) (LimbLimits, error) {
	limb := d.hw.Limbs[role]
	positions, err := limb.JointPositions(ctx, nil)
	if err != nil {
		return LimbLimits{}, fmt.Errorf("%s (%s) joint positions: %w", role, d.settings.Names[role], err)
	}
	kinematics := func() ([]Limit, error) {
		model, err := limb.Kinematics(ctx)
		if err != nil {
			return nil, err
		}
		if model == nil {
			return nil, errors.New("the component served no model")
		}
		return ModelLimits(model), nil
	}
	return ResolveLimits(role, len(positions), d.settings.LimitsDeg[role], kinematics, d.settings.Listing)
}

func (d *Demo) robot(ctx context.Context) (Robot, error) {
	r := Robot{
		Limits: map[string]LimbLimits{}, Grippers: map[string]bool{},
		HasBase: d.hw.Base != nil, Strafe: d.settings.Strafe,
		Home: d.settings.Home, Poses: d.settings.Poses, Sweep: d.settings.Sweep,
		DriveDistanceMm: d.settings.DriveDistanceMm, DriveAngleDeg: d.settings.DriveAngleDeg,
	}
	for _, role := range LimbRoles {
		if _, ok := d.hw.Limbs[role]; !ok {
			continue
		}
		limits, err := d.limbLimits(ctx, role)
		if err != nil {
			return Robot{}, err
		}
		r.Limits[role] = limits
	}
	for role := range d.hw.Grippers {
		r.Grippers[role] = true
	}
	return r, nil
}

func (d *Demo) limits(ctx context.Context) map[string]interface{} {
	out := map[string]interface{}{}
	for _, role := range LimbRoles {
		if _, ok := d.hw.Limbs[role]; !ok {
			continue
		}
		entry := map[string]interface{}{"component": d.settings.Names[role]}
		limits, err := d.limbLimits(ctx, role)
		if err != nil {
			entry["error"] = err.Error()
		} else {
			joints := []interface{}{}
			for _, l := range limits.Joints {
				joints = append(joints, map[string]interface{}{"min_deg": l.Min, "max_deg": l.Max})
			}
			entry["source"], entry["joints"] = limits.Source, joints
		}
		out[role] = entry
	}
	return out
}

func (d *Demo) start(ctx context.Context, routine string, cmd map[string]interface{}, preempt bool) (map[string]interface{}, error) {
	speed, err := number(cmd, "speed", d.settings.DefaultSpeed)
	if err != nil {
		return nil, err
	}
	if !(speed > 0 && speed <= 1) {
		return nil, fmt.Errorf("speed must be above 0 and at most 1, got %v", speed)
	}
	margin, err := number(cmd, "margin", d.settings.DefaultMargin)
	if err != nil {
		return nil, err
	}

	// Reading the machine and planning happen without the operation lock, so a
	// stop never waits behind them. A stop that arrives meanwhile cancels the
	// reads and keeps this run from starting.
	prepCtx, prepCancel := context.WithCancel(ctx)
	d.mu.Lock()
	gen := d.stopGen
	d.prepSeq++
	token := d.prepSeq
	d.preparing[token] = prepCancel
	running, current := d.state == "running", d.run.routine
	d.mu.Unlock()
	defer func() {
		d.mu.Lock()
		delete(d.preparing, token)
		d.mu.Unlock()
		prepCancel()
	}()
	stopArrived := func() bool {
		d.mu.Lock()
		defer d.mu.Unlock()
		return d.stopGen != gen
	}
	errStopped := fmt.Errorf("a stop arrived while routine %s was being prepared; nothing was started", routine)
	busy := func(current string) error {
		return fmt.Errorf(`routine %s is running; send {"command": "stop"} first, or {"command": "status"} to follow it`, current)
	}
	if running && !preempt {
		return nil, busy(current)
	}

	robot, err := d.robot(prepCtx)
	if err != nil {
		if stopArrived() {
			return nil, errStopped
		}
		return nil, err
	}
	steps, skipped, err := Plan(routine, robot, margin)
	if err != nil {
		var missing *MissingRoleError
		if errors.As(err, &missing) {
			return nil, fmt.Errorf("%w (this service's config names it %q)", err, d.settings.Names[missing.Role])
		}
		return nil, err
	}
	floor, err := d.floorCheck(prepCtx, steps, robot, margin)
	if err != nil {
		if stopArrived() {
			return nil, errStopped
		}
		return nil, err
	}

	d.opMu.Lock()
	defer d.opMu.Unlock()
	if stopArrived() {
		return nil, errStopped
	}
	d.mu.Lock()
	running, current = d.state == "running", d.run.routine
	d.mu.Unlock()
	if running && !preempt {
		return nil, busy(current)
	}
	if running {
		d.halt()
	}

	sources := map[string]string{}
	for role, limits := range robot.Limits {
		sources[role] = limits.Source
	}
	runCtx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	d.mu.Lock()
	d.seq++
	id := fmt.Sprintf("%s-%d", d.settings.Now().UTC().Format("20060102T150405"), d.seq)
	d.state = "running"
	d.run = runState{
		id: id, routine: routine, speed: speed, margin: margin, steps: len(steps),
		skipped: skipped, sources: sources, floor: floor, started: d.settings.Now(),
		notes: map[string]*acceptance{},
	}
	d.cancel, d.done = cancel, done
	d.moved = map[string]bool{}
	d.mu.Unlock()

	pace := Pace{
		Speed: speed, MaxJointDegS: d.settings.MaxJointDegS, WaypointHz: d.settings.WaypointHz,
		ReachToleranceDeg: d.settings.ReachToleranceDeg, SettlePoll: 300 * time.Millisecond,
		MaxBaseMmS: d.settings.MaxBaseMmS, MaxBaseDegS: d.settings.MaxBaseDegS, StrafeLeadSec: d.settings.StrafeLeadSec,
		Now: d.settings.Now, Sleep: d.settings.Sleep,
	}
	obs := &Observer{
		Step: func(i int, s Step) {
			d.mu.Lock()
			d.run.completed, d.run.step, d.run.stepName = i, i+1, s.Label
			d.mu.Unlock()
		},
		Moved: func(role string) {
			d.mu.Lock()
			d.moved[role] = true
			d.mu.Unlock()
		},
		Note: func(role string, joint int, off float64, why string) {
			d.mu.Lock()
			defer d.mu.Unlock()
			key := fmt.Sprintf("%s joint %d: %s", role, joint, why)
			a, ok := d.run.notes[key]
			if !ok {
				a = &acceptance{}
				d.run.notes[key] = a
				d.run.noteKeys = append(d.run.noteKeys, key)
			}
			a.moves++
			a.worst = math.Max(a.worst, off)
		},
		Probe: func(r ProbeResult) {
			d.mu.Lock()
			d.run.report = append(d.run.report, r)
			d.mu.Unlock()
		},
	}
	go func() {
		defer close(done)
		defer cancel()
		err := func() (err error) {
			defer func() {
				if r := recover(); r != nil {
					err = &PanicError{Value: fmt.Sprint(r)}
				}
			}()
			return Execute(runCtx, d.hw, steps, pace, obs)
		}()
		var notStopped []stopFailure
		if err != nil && !errors.Is(err, context.Canceled) {
			_, notStopped = d.stopMoved() // a failed move leaves nothing running
		}
		d.mu.Lock()
		defer d.mu.Unlock()
		d.run.ended = d.settings.Now()
		var panicked *PanicError
		switch {
		case err == nil:
			d.state, d.run.completed = "done", len(steps)
			if len(d.warnings()) > 0 {
				d.state = "done_with_warnings"
			}
		case errors.Is(err, context.Canceled):
			d.state = "stopped"
		case errors.As(err, &panicked):
			d.state, d.run.lastError = "error", err.Error()
		default:
			d.state, d.run.lastError = "failed", err.Error()
		}
		for _, f := range notStopped {
			d.run.lastError += fmt.Sprintf("; %s did not stop: %s", f.name, f.err)
		}
	}()

	return map[string]interface{}{
		"run_id": id, "routine": routine, "steps": float64(len(steps)),
		"speed": speed, "margin": margin, "skipped": toList(skipped), "floor_check": floor,
	}, nil
}

// halt cancels the running routine, stops what it moved, and waits for the
// routine to end. The caller holds opMu.
func (d *Demo) halt() ([]string, []stopFailure) {
	d.mu.Lock()
	cancel, done := d.cancel, d.done
	d.mu.Unlock()
	if cancel == nil {
		return d.stopMoved()
	}
	// Stop goes out as soon as the routine is cancelled. Waiting for the
	// routine's own component call to return first would leave a component
	// moving for as long as a client took to notice the cancel.
	cancel()
	stopped, failed := d.stopMoved()
	<-done
	return stopped, failed
}

// stopFailure is a component whose Stop returned an error or did not answer.
type stopFailure struct {
	name string
	err  string
}

// stopMoved calls Stop on every component the current run has moved, all at
// once and each with its own time limit, and returns the names of those that
// stopped and of those that did not.
func (d *Demo) stopMoved() ([]string, []stopFailure) {
	d.mu.Lock()
	roles := sortedKeys(d.moved)
	d.mu.Unlock()
	limit := d.settings.StopTimeout
	type outcome struct {
		name string
		err  error
	}
	results := make(chan outcome, len(roles))
	calls := 0
	for _, role := range roles {
		var stop func(context.Context, map[string]interface{}) error
		switch {
		case role == RoleBase && d.hw.Base != nil:
			stop = d.hw.Base.Stop
		case d.hw.Limbs[role] != nil:
			stop = d.hw.Limbs[role].Stop
		case d.hw.Grippers[role] != nil:
			stop = d.hw.Grippers[role].Stop
		default:
			continue
		}
		calls++
		name := d.settings.Names[role]
		go func() {
			ctx, cancel := context.WithTimeout(context.Background(), limit)
			defer cancel()
			answered := make(chan error, 1)
			go func() {
				defer func() {
					if r := recover(); r != nil {
						answered <- fmt.Errorf("panic: %v", r)
					}
				}()
				answered <- stop(ctx, nil)
			}()
			select {
			case err := <-answered:
				if err != nil && ctx.Err() != nil {
					err = fmt.Errorf("Stop did not answer within %v", limit)
				}
				results <- outcome{name, err}
			case <-ctx.Done():
				results <- outcome{name, fmt.Errorf("Stop did not answer within %v", limit)}
			}
		}()
	}
	stopped, failed := []string{}, []stopFailure{}
	for i := 0; i < calls; i++ {
		r := <-results
		if r.err != nil {
			failed = append(failed, stopFailure{r.name, r.err.Error()})
		} else {
			stopped = append(stopped, r.name)
		}
	}
	sort.Strings(stopped)
	sort.Slice(failed, func(i, j int) bool { return failed[i].name < failed[j].name })
	return stopped, failed
}

// stop cancels any run being prepared, ends the running routine, and calls
// Stop on what it moved. stopped is true only if every Stop succeeded.
func (d *Demo) stop() map[string]interface{} {
	d.mu.Lock()
	d.stopGen++
	for _, cancel := range d.preparing {
		cancel()
	}
	d.mu.Unlock()

	d.opMu.Lock()
	defer d.opMu.Unlock()
	stopped, failed := d.halt()
	notStopped := []interface{}{}
	for _, f := range failed {
		notStopped = append(notStopped, map[string]interface{}{"component": f.name, "error": f.err})
	}
	return map[string]interface{}{"stopped": len(failed) == 0, "components": toList(stopped), "failed": notStopped}
}

// Close stops a running routine and the components it moved.
func (d *Demo) Close() {
	d.mu.Lock()
	d.stopGen++
	for _, cancel := range d.preparing {
		cancel()
	}
	d.mu.Unlock()
	d.opMu.Lock()
	defer d.opMu.Unlock()
	d.mu.Lock()
	running := d.state == "running"
	d.mu.Unlock()
	if running {
		d.halt()
	}
}

func toList(items []string) []interface{} {
	out := make([]interface{}, len(items))
	for i, s := range items {
		out[i] = s
	}
	return out
}

func (d *Demo) status() map[string]interface{} {
	d.mu.Lock()
	defer d.mu.Unlock()
	run := d.run
	out := map[string]interface{}{
		"state": d.state, "run_id": run.id, "routine": run.routine,
		"step": float64(run.step), "steps": float64(run.steps), "step_name": run.stepName,
		"progress": 0.0, "last_error": run.lastError, "skipped": toList(run.skipped),
		"speed": run.speed, "margin": run.margin, "elapsed_s": 0.0, "floor_check": run.floor,
	}
	if run.steps > 0 {
		out["progress"] = float64(run.completed) / float64(run.steps)
	}
	if !run.started.IsZero() {
		end := run.ended
		if d.state == "running" {
			end = d.settings.Now()
		}
		out["elapsed_s"] = end.Sub(run.started).Seconds()
	}
	sources := map[string]interface{}{}
	for role, source := range run.sources {
		sources[role] = source
	}
	out["limits_source"] = sources
	report := []interface{}{}
	for _, r := range run.report {
		note := ""
		if r.Window != nil {
			note = fmt.Sprintf("limited by sweep_deg: this joint sweeps %g to %g deg alone", r.Window.Min, r.Window.Max)
		}
		report = append(report, map[string]interface{}{
			"short": d.short(r),
			"note":  note,
			"limb":  r.Role, "joint": float64(r.Joint + 1), "end": r.End,
			"target_deg": r.TargetDeg, "reached_deg": r.ReachedDeg,
		})
	}
	out["report"] = report
	out["warnings"] = toList(d.warnings())
	notes := []interface{}{}
	for _, key := range run.noteKeys {
		role, why, _ := strings.Cut(key, ": ")
		a := run.notes[key]
		notes = append(notes, fmt.Sprintf(
			"%s: accepted up to %.1f deg from the target in %d moves; %s", role, a.worst, a.moves, why))
	}
	out["notes"] = notes
	return out
}

// MissingRoleError says a routine needs a role the machine lacks.
type MissingRoleError struct {
	Routine string
	Role    string
}

func (e *MissingRoleError) Error() string {
	return fmt.Sprintf("routine %s needs %s, which this machine does not have", e.Routine, e.Role)
}

// short says a swept joint did not get where it was sent: it ended more than
// the reach tolerance from its target, or covered less than half the way.
func (d *Demo) short(r ProbeResult) bool {
	planned, travelled := math.Abs(r.TargetDeg-r.StartDeg), math.Abs(r.ReachedDeg-r.StartDeg)
	return math.Abs(r.ReachedDeg-r.TargetDeg) > d.settings.ReachToleranceDeg ||
		(planned > stillDeg && travelled < planned/2)
}

// warnings lists the short rows of the current run's report. The caller holds mu.
func (d *Demo) warnings() []string {
	out := []string{}
	for _, r := range d.run.report {
		if d.short(r) {
			out = append(out, fmt.Sprintf(
				"%s joint %d %s: short. Target %.1f deg, reached %.1f deg (%.1f deg off), from %.1f deg",
				r.Role, r.Joint+1, r.End, r.TargetDeg, r.ReachedDeg, math.Abs(r.ReachedDeg-r.TargetDeg), r.StartDeg))
		}
	}
	return out
}

// builtInTorsoPoses are the poses in which the torso's joints may combine
// when the floor check cannot run.
var builtInTorsoPoses = []string{"bow", "squat", "squat_hip"}

// safeWithoutCheck is the gate for a torso that serves no kinematics, so that
// the floor check cannot run. It lets the torso go only where it has been on
// the simulated robot. A target that moves one joint from the built-in home
// must keep that joint inside the model listing's sweep window, which was
// measured with that joint moving alone. A target that moves more than one
// joint must be a built-in pose as shipped, at the command's margin.
func (d *Demo) safeWithoutCheck(steps []Step, robot Robot, margin float64) (string, error) {
	var windows []*Limit
	if d.settings.Listing != nil {
		windows = d.settings.Listing.Sweep[RoleTorso]
	}
	if windows == nil {
		return "skipped (no kinematics, and no measured-safe windows for this robot)", nil
	}
	shipped := Robot{Limits: robot.Limits} // no home_deg or poses from config
	home := shipped.home(RoleTorso)
	limits := robot.Limits[RoleTorso].Joints
	same := func(a, b []float64) bool {
		if len(a) != len(b) {
			return false
		}
		for j := range a {
			if math.Abs(a[j]-b[j]) > 0.01 {
				return false
			}
		}
		return true
	}
	const refused = "Refused. Set min_clearance_mm to 0 to run without the check"
	for i, step := range steps {
		target, moves := step.Joints[RoleTorso]
		if !moves || len(target) != len(home) {
			continue
		}
		// A pose keeps margin clear of every limit, so a joint whose home sits
		// on a limit (torso joints 1 and 2 on the G2) is nudged off it. Such a
		// joint has not left home.
		var away []string
		for j := range target {
			nudged := limits[j].Clamp(home[j], margin)
			if math.Abs(target[j]-home[j]) > 0.01 && math.Abs(target[j]-nudged) > 0.01 {
				away = append(away, fmt.Sprint(j+1))
			}
		}
		if len(away) > 1 {
			builtIn := false
			for _, name := range builtInTorsoPoses {
				builtIn = builtIn || same(target, shipped.pose(name, RoleTorso, margin))
			}
			if builtIn {
				continue
			}
			return "", fmt.Errorf(
				"the floor check cannot run (the torso serves no kinematics), and step %d (%s) moves more than one torso joint from home "+
					"(joints %s) to a pose that is not built in. Without the check, torso joints may combine only in the built-in bow and squat poses, "+
					"because each joint's safe range was measured with that joint moving alone. %s",
				i+1, step.Label, strings.Join(away[:len(away)-1], ", ")+" and "+away[len(away)-1], refused)
		}
		for j, w := range windows {
			if w == nil || j >= len(target) || (target[j] >= w.Min-0.01 && target[j] <= w.Max+0.01) {
				continue
			}
			return "", fmt.Errorf(
				"the floor check cannot run (the torso serves no kinematics), and step %d (%s) takes torso joint %d to %.1f deg: "+
					"outside %g to %g, the range this joint was held at alone on the simulated robot. %s",
				i+1, step.Label, j+1, target[j], w.Min, w.Max, refused)
		}
	}
	return "skipped (no kinematics), plan within safe windows", nil
}

// floorSamples is how many points of each torso move the floor check tests.
const floorSamples = 8

// torsoClearance returns how far above the floor the lower of two points is,
// in mm, with the torso's joints at deg: the origin of the torso's end frame,
// and the point TorsoTopMm along that frame's z axis (the top of the head).
func (d *Demo) torsoClearance(model referenceframe.Model, deg []float64) (float64, error) {
	end, err := model.Transform(toRad(deg))
	if err != nil {
		return 0, err
	}
	top := spatialmath.Compose(end, spatialmath.NewPoseFromPoint(r3.Vector{Z: d.settings.TorsoTopMm}))
	return math.Min(end.Point().Z, top.Point().Z) - d.settings.FloorZMm, nil
}

// floorCheck refuses a plan that would bring the torso within MinClearanceMm
// of the floor at any point of any step. It walks the torso through the steps
// with the torso's own kinematic model, from where the torso is now. It
// returns "passed", "off", or "skipped (<why>)". When the torso serves no
// kinematics it falls back to safeWithoutCheck.
func (d *Demo) floorCheck(ctx context.Context, steps []Step, robot Robot, margin float64) (string, error) {
	if d.settings.MinClearanceMm <= 0 {
		return "off", nil
	}
	torso, ok := d.hw.Limbs[RoleTorso]
	if !ok {
		return "skipped: no torso", nil
	}
	model, err := torso.Kinematics(ctx)
	if err != nil || model == nil {
		return d.safeWithoutCheck(steps, robot, margin)
	}
	now, err := torso.JointPositions(ctx, nil)
	if err != nil {
		return "", fmt.Errorf("%s joint positions: %w", RoleTorso, err)
	}
	at := toDeg(now)
	for i, step := range steps {
		target, moves := step.Joints[RoleTorso]
		if !moves {
			continue
		}
		if len(target) != len(at) {
			return "", fmt.Errorf("%s reports %d joints; step %d has %d", RoleTorso, len(at), i+1, len(target))
		}
		for k := 1; k <= floorSamples; k++ {
			pose := make([]float64, len(at))
			for j := range at {
				pose[j] = at[j] + float64(k)/floorSamples*(target[j]-at[j])
			}
			if i == 0 && k < floorSamples {
				continue // the way from wherever the torso is now to home is not planned; only home itself is checked
			}
			clearance, err := d.torsoClearance(model, pose)
			if err != nil {
				return "skipped: " + err.Error(), nil
			}
			if clearance < d.settings.MinClearanceMm {
				return "", fmt.Errorf(
					"step %d (%s) would bring the torso or head within %.0f mm of the floor; the limit is min_clearance_mm = %.0f. "+
						"Change the pose or sweep_deg, or set min_clearance_mm to 0 to turn the check off",
					i+1, step.Label, clearance, d.settings.MinClearanceMm)
			}
		}
		at = target
	}
	return "passed", nil
}
