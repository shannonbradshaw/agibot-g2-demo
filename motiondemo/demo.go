package motiondemo

import (
	"context"
	"errors"
	"fmt"
	"sort"
	"sync"
	"time"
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
	Names           map[string]string               // role -> component name
	LimitsDeg       map[string][]*Limit             // per-joint overrides; nil keeps the model's
	Home            map[string][]float64            // home_deg
	Poses           map[string]map[string][]float64 // poses
	Listing         *Listing                        // fallback limits; nil for none
	MaxJointDegS    float64                         // joint speed at speed 1
	MaxBaseMmS      float64                         // base speed at speed 1
	MaxBaseDegS     float64                         // base turn rate at speed 1
	WaypointHz      float64                         // rate the arm streams waypoints at
	DefaultSpeed    float64
	DefaultMargin   float64
	Strafe          bool
	DriveDistanceMm float64
	DriveAngleDeg   float64
	Now             func() time.Time
	Sleep           func(ctx context.Context, d time.Duration) error
}

// DefaultSettings returns the settings of an empty config, without a listing.
func DefaultSettings() Settings {
	return Settings{
		Names:        DefaultNames(),
		MaxJointDegS: 40, MaxBaseMmS: 300, MaxBaseDegS: 45, WaypointHz: 50,
		DefaultSpeed: 0.5, DefaultMargin: 0.05,
		Strafe: true, DriveDistanceMm: 500, DriveAngleDeg: 90,
		Now: time.Now, Sleep: RealSleep,
	}
}

// Demo answers the DoCommands and runs one routine at a time in the
// background.
type Demo struct {
	hw       Hardware
	settings Settings

	opMu sync.Mutex // serializes run, home, stop and Close

	mu     sync.Mutex // guards everything below
	seq    int
	state  string // idle, running, done, stopped, failed
	run    runState
	cancel context.CancelFunc
	done   chan struct{}
	moved  map[string]bool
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
	report    []ProbeResult
	started   time.Time
	ended     time.Time
}

// NewDemo returns a Demo for the hardware. It moves nothing.
func NewDemo(hw Hardware, settings Settings) *Demo {
	return &Demo{hw: hw, settings: settings, state: "idle", moved: map[string]bool{}}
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
		Home: d.settings.Home, Poses: d.settings.Poses,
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

	d.opMu.Lock()
	defer d.opMu.Unlock()
	d.mu.Lock()
	running, current := d.state == "running", d.run.routine
	d.mu.Unlock()
	if running && !preempt {
		return nil, fmt.Errorf(`routine %s is running; send {"command": "stop"} first, or {"command": "status"} to follow it`, current)
	}

	robot, err := d.robot(ctx)
	if err != nil {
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
		skipped: skipped, sources: sources, started: d.settings.Now(),
	}
	d.cancel, d.done = cancel, done
	d.moved = map[string]bool{}
	d.mu.Unlock()

	pace := Pace{
		Speed: speed, MaxJointDegS: d.settings.MaxJointDegS, WaypointHz: d.settings.WaypointHz,
		MaxBaseMmS: d.settings.MaxBaseMmS, MaxBaseDegS: d.settings.MaxBaseDegS,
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
		Probe: func(r ProbeResult) {
			d.mu.Lock()
			d.run.report = append(d.run.report, r)
			d.mu.Unlock()
		},
	}
	go func() {
		defer close(done)
		defer cancel()
		err := Execute(runCtx, d.hw, steps, pace, obs)
		if err != nil && !errors.Is(err, context.Canceled) {
			d.stopMoved() // a failed move leaves nothing running
		}
		d.mu.Lock()
		defer d.mu.Unlock()
		d.run.ended = d.settings.Now()
		switch {
		case err == nil:
			d.state, d.run.completed = "done", len(steps)
		case errors.Is(err, context.Canceled):
			d.state = "stopped"
		default:
			d.state, d.run.lastError = "failed", err.Error()
		}
	}()

	return map[string]interface{}{
		"run_id": id, "routine": routine, "steps": float64(len(steps)),
		"speed": speed, "margin": margin, "skipped": toList(skipped),
	}, nil
}

// halt cancels the running routine, waits for it to end, and stops what it
// moved. The caller holds opMu.
func (d *Demo) halt() []string {
	d.mu.Lock()
	cancel, done := d.cancel, d.done
	d.mu.Unlock()
	if cancel != nil {
		cancel()
		<-done
	}
	return d.stopMoved()
}

// stopMoved calls Stop on every component the current run has moved and
// returns their names.
func (d *Demo) stopMoved() []string {
	d.mu.Lock()
	roles := sortedKeys(d.moved)
	d.mu.Unlock()
	ctx, cancel := context.WithTimeout(context.Background(), 10*time.Second)
	defer cancel()
	names := []string{}
	for _, role := range roles {
		switch {
		case role == RoleBase && d.hw.Base != nil:
			_ = d.hw.Base.Stop(ctx, nil)
		case d.hw.Limbs[role] != nil:
			_ = d.hw.Limbs[role].Stop(ctx, nil)
		case d.hw.Grippers[role] != nil:
			_ = d.hw.Grippers[role].Stop(ctx, nil)
		default:
			continue
		}
		names = append(names, d.settings.Names[role])
	}
	sort.Strings(names)
	return names
}

func (d *Demo) stop() map[string]interface{} {
	d.opMu.Lock()
	defer d.opMu.Unlock()
	names := d.halt()
	return map[string]interface{}{"stopped": true, "components": toList(names)}
}

// Close stops a running routine and the components it moved.
func (d *Demo) Close() {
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
		"speed": run.speed, "margin": run.margin, "elapsed_s": 0.0,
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
		report = append(report, map[string]interface{}{
			"limb": r.Role, "joint": float64(r.Joint + 1), "end": r.End,
			"target_deg": r.TargetDeg, "reached_deg": r.ReachedDeg,
		})
	}
	out["report"] = report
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
