package motiondemo

import (
	"fmt"
	"math"
	"sort"
	"strings"
)

// Gripper actions.
const (
	GripOpen  = "open"
	GripClose = "close"
)

// Base move kinds. Amount is millimetres for straight and strafe (positive is
// forward and right) and degrees for spin (positive is left, counterclockwise
// seen from above).
const (
	BaseStraight = "straight"
	BaseSpin     = "spin"
	BaseStrafe   = "strafe"
	BaseStop     = "stop"
)

// BaseMove is one move of the base.
type BaseMove struct {
	Kind   string
	Amount float64
}

// Probe marks a step whose reached joint position is measured and reported.
type Probe struct {
	Role  string
	Joint int    // index into the limb's joints
	End   string // "min" or "max"
	// Window is the sweep_deg window when it, not the joint limit and
	// margin, set this step's target.
	Window *Limit
}

// Step is one move of a routine. Everything in a step happens together; the
// step ends when all of it is done.
type Step struct {
	Label    string
	Joints   map[string][]float64 // role -> target of every joint, degrees
	Grippers map[string]string    // role -> GripOpen or GripClose
	Base     *BaseMove
	PauseSec float64 // hold after the moves finish
	Probe    *Probe
}

// Robot is what planning knows about the machine: which roles are present,
// their limits, and the settings from config.
type Robot struct {
	Limits          map[string]LimbLimits // limbs present
	Grippers        map[string]bool       // grippers present
	HasBase         bool
	Strafe          bool                            // the base can move sideways
	Home            map[string][]float64            // config: home_deg
	Poses           map[string]map[string][]float64 // config: poses
	Sweep           map[string][]*Limit             // sweep_deg: range-of-motion windows
	DriveDistanceMm float64
	DriveAngleDeg   float64
}

// RoutineInfo names a routine for the list command.
type RoutineInfo struct {
	Name        string
	Description string
}

// Routines returns every routine, in the order list shows them.
func Routines() []RoutineInfo {
	return []RoutineInfo{
		{"range-of-motion", "Each joint of each limb, one at a time, from home to near its minimum, near its maximum and back: left arm, right arm, torso, head; then each gripper closes and opens."},
		{"wave", "The right arm rises and waves three times."},
		{"look-around", "The head looks left, right and down, then tilts to each side."},
		{"bow", "The torso bows forward, holds, and straightens."},
		{"squat", "The torso's three pitch joints fold together to their far ends in two held poses, the body staying upright over the base, then it stands up."},
		{"reach", "Both arms reach forward together, the grippers close and open, and the arms return."},
		{"drive", "The base drives forward and back, turns left and right, and strafes right and left if it can."},
		{"full-demo", "Every routine above in order, ending at home."},
		{"home", "All limbs to the neutral pose, grippers open, base stopped."},
	}
}

// defaultPoses are joint targets in degrees for an AgiBot G2. A value outside
// a joint's limits is moved inside them, so "90" on a joint that reaches 45
// means "as far as it goes". Config can replace any of them (poses).
var defaultPoses = map[string]map[string][]float64{
	// right arm out to the side, forearm up; the elbow rocks the forearm
	"wave_up":  {RoleRightArm: {0, 0, 90, -90, 0, 0, 0}},
	"wave_out": {RoleRightArm: {0, 0, 90, -60, 0, 0, 0}},
	"wave_in":  {RoleRightArm: {0, 0, 90, -115, 0, 0, 0}},
	// head joint 1 turns (positive is left), 2 tilts (positive is right), 3 nods (positive is down)
	"look_left":  {RoleHead: {90, 0, 0}},
	"look_right": {RoleHead: {-90, 0, 0}},
	"look_down":  {RoleHead: {0, 0, 90}},
	"tilt_left":  {RoleHead: {0, -90, 0}},
	"tilt_right": {RoleHead: {0, 90, 0}},
	// knees a little forward, hips back, upper body pitched forward
	"bow": {RoleTorso: {-15, 30, 35, 0, 0}},
	// torso joints 1 to 3 are pitch joints; in both squat poses they cancel, so the
	// body stays upright. The first takes joint 1 to its minimum and joint 2 to its
	// maximum; the second brings the hips forward to take joint 3 to its minimum
	"squat":     {RoleTorso: {-59, 144, -85, 0, 0}},
	"squat_hip": {RoleTorso: {-44, 145, -101, 0, 0}},
	// both hands forward at shoulder height, 0.47 m apart
	"reach": {RoleLeftArm: {0, -75, 0, -30, 0, 0, 0}, RoleRightArm: {0, -75, 0, -30, 0, 0, 0}},
}

// PoseNames returns the names config may use under poses.
func PoseNames() []string {
	names := make([]string, 0, len(defaultPoses))
	for name := range defaultPoses {
		names = append(names, name)
	}
	sort.Strings(names)
	return names
}

// home returns the neutral pose of a limb: the config's home_deg, else zero,
// moved inside the joint limits.
func (r Robot) home(role string) []float64 {
	limits := r.Limits[role].Joints
	out := make([]float64, len(limits))
	for i, l := range limits {
		v := 0.0
		if h, ok := r.Home[role]; ok && i < len(h) {
			v = h[i]
		}
		out[i] = l.Clamp(v, 0)
	}
	return out
}

func (r Robot) validate() error {
	for role, h := range r.Home {
		if limits, ok := r.Limits[role]; ok && len(h) != len(limits.Joints) {
			return fmt.Errorf("home_deg.%s has %d values; the limb has %d joints", role, len(h), len(limits.Joints))
		}
	}
	for role, windows := range r.Sweep {
		if limits, ok := r.Limits[role]; ok && len(windows) != len(limits.Joints) {
			return fmt.Errorf("sweep_deg.%s has %d entries; the limb has %d joints", role, len(windows), len(limits.Joints))
		}
	}
	for name, byRole := range r.Poses {
		if _, ok := defaultPoses[name]; !ok {
			return fmt.Errorf("poses.%s: no such pose; the poses are %s", name, strings.Join(PoseNames(), ", "))
		}
		for role, values := range byRole {
			if limits, ok := r.Limits[role]; ok && len(values) != len(limits.Joints) {
				return fmt.Errorf("poses.%s.%s has %d values; the limb has %d joints", name, role, len(values), len(limits.Joints))
			}
		}
	}
	return nil
}

// pose returns the named pose for a role: the config's, else the default,
// with missing joints at home, every joint kept margin clear of its limits.
func (r Robot) pose(name, role string, margin float64) []float64 {
	values, ok := r.Poses[name][role]
	if !ok {
		values = defaultPoses[name][role]
	}
	out := r.home(role)
	for i, l := range r.Limits[role].Joints {
		if i < len(values) {
			out[i] = l.Clamp(values[i], margin)
		}
	}
	return out
}

func (r Robot) homeStep() Step {
	s := Step{Label: "home", Joints: map[string][]float64{}, Grippers: map[string]string{}}
	for role := range r.Limits {
		s.Joints[role] = r.home(role)
	}
	for role := range r.Grippers {
		s.Grippers[role] = GripOpen
	}
	if r.HasBase {
		s.Base = &BaseMove{Kind: BaseStop}
	}
	return s
}

func (r Robot) need(routine string, roles ...string) error {
	for _, role := range roles {
		_, limb := r.Limits[role]
		if !limb && !r.Grippers[role] && !(role == RoleBase && r.HasBase) {
			return &MissingRoleError{Routine: routine, Role: role}
		}
	}
	return nil
}

func (r Robot) poseStep(label, name string, margin float64, roles ...string) Step {
	s := Step{Label: label, Joints: map[string][]float64{}}
	for _, role := range roles {
		s.Joints[role] = r.pose(name, role, margin)
	}
	return s
}

// body returns a routine's steps without the opening home step, and the roles
// or routines it left out because the machine lacks them.
func (r Robot) body(routine string, margin float64) ([]Step, []string, error) {
	var steps, parts []Step
	var skipped []string
	home := r.homeStep()
	switch routine {
	case "home":
		return nil, nil, nil

	case "range-of-motion":
		for _, role := range LimbRoles {
			limits, ok := r.Limits[role]
			if !ok {
				skipped = append(skipped, role)
				continue
			}
			for j, l := range limits.Joints {
				lo, hi := l.Near(margin)
				var window *Limit
				if w := r.Sweep[role]; j < len(w) {
					window = w[j]
				}
				for _, end := range []struct {
					name   string
					target float64
				}{{"min", lo}, {"max", hi}} {
					probe := &Probe{Role: role, Joint: j, End: end.name}
					label := fmt.Sprintf("%s joint %d to near %s", role, j+1, end.name)
					at := end.target
					if window != nil && (window.Max < l.Min || window.Min > l.Max) {
						return nil, nil, fmt.Errorf(
							"sweep_deg.%s joint %d: the window %g to %g is outside the joint's limits %g to %g",
							role, j+1, window.Min, window.Max, l.Min, l.Max)
					}
					if window != nil && (at < window.Min || at > window.Max) {
						// the window narrows the sweep; it never widens it past the limits and margin
						at = math.Min(math.Max(math.Min(math.Max(at, window.Min), window.Max), lo), hi)
						probe.Window = window
						label = fmt.Sprintf("%s joint %d toward %s, limited by sweep_deg", role, j+1, end.name)
					}
					target := r.home(role)
					target[j] = at
					steps = append(steps, Step{
						Label:  fmt.Sprintf("%s (%.1f deg)", label, at),
						Joints: map[string][]float64{role: target},
						Probe:  probe,
					})
				}
				steps = append(steps, Step{
					Label:  fmt.Sprintf("%s joint %d back to home", role, j+1),
					Joints: map[string][]float64{role: r.home(role)},
				})
			}
		}
		for _, role := range GripperRoles {
			if !r.Grippers[role] {
				skipped = append(skipped, role)
				continue
			}
			steps = append(steps,
				Step{Label: role + " close", Grippers: map[string]string{role: GripClose}},
				Step{Label: role + " open", Grippers: map[string]string{role: GripOpen}})
		}
		if len(steps) == 0 {
			return nil, nil, fmt.Errorf("routine range-of-motion needs a limb or a gripper, and this machine has none")
		}
		// the last sweep already ended at home; close with the full home step
		return append(steps, home), skipped, nil

	case "wave":
		if err := r.need(routine, RoleRightArm); err != nil {
			return nil, nil, err
		}
		steps = append(steps, r.poseStep("raise the right arm", "wave_up", margin, RoleRightArm))
		for i := 1; i <= 3; i++ {
			steps = append(steps,
				r.poseStep(fmt.Sprintf("wave out %d", i), "wave_out", margin, RoleRightArm),
				r.poseStep(fmt.Sprintf("wave in %d", i), "wave_in", margin, RoleRightArm))
		}

	case "look-around":
		if err := r.need(routine, RoleHead); err != nil {
			return nil, nil, err
		}
		for _, p := range []string{"look_left", "look_right", "look_down", "tilt_left", "tilt_right"} {
			steps = append(steps, r.poseStep(strings.Replace(p, "_", " ", 1), p, margin, RoleHead))
		}

	case "bow":
		if err := r.need(routine, RoleTorso); err != nil {
			return nil, nil, err
		}
		bow := r.poseStep("bow", "bow", margin, RoleTorso)
		bow.PauseSec = 1
		steps = append(steps, bow)

	case "squat":
		if err := r.need(routine, RoleTorso); err != nil {
			return nil, nil, err
		}
		squat := r.poseStep("squat: torso joints 1 and 2 to their far ends", "squat", margin, RoleTorso)
		hips := r.poseStep("squat: hips forward, torso joint 3 to its far end", "squat_hip", margin, RoleTorso)
		squat.PauseSec, hips.PauseSec = 2, 2
		steps = append(steps, squat, hips)

	case "reach":
		if err := r.need(routine, RoleLeftArm, RoleRightArm); err != nil {
			return nil, nil, err
		}
		reach := r.poseStep("both arms reach forward", "reach", margin, RoleLeftArm, RoleRightArm)
		steps = append(steps, reach)
		if len(r.Grippers) > 0 {
			closing := Step{Label: "grippers close", Grippers: map[string]string{}}
			opening := Step{Label: "grippers open", Grippers: map[string]string{}}
			for role := range r.Grippers {
				closing.Grippers[role], opening.Grippers[role] = GripClose, GripOpen
			}
			steps = append(steps, closing, opening)
		}

	case "drive":
		if err := r.need(routine, RoleBase); err != nil {
			return nil, nil, err
		}
		d, a := r.DriveDistanceMm, r.DriveAngleDeg
		steps = append(steps,
			Step{Label: fmt.Sprintf("drive forward %.0f mm", d), Base: &BaseMove{BaseStraight, d}},
			Step{Label: fmt.Sprintf("drive back %.0f mm", d), Base: &BaseMove{BaseStraight, -d}},
			Step{Label: fmt.Sprintf("turn left %.0f deg", a), Base: &BaseMove{BaseSpin, a}},
			Step{Label: fmt.Sprintf("turn right %.0f deg", a), Base: &BaseMove{BaseSpin, -a}})
		if r.Strafe {
			steps = append(steps,
				Step{Label: fmt.Sprintf("strafe right %.0f mm", d/2), Base: &BaseMove{BaseStrafe, d / 2}},
				Step{Label: fmt.Sprintf("strafe left %.0f mm", d/2), Base: &BaseMove{BaseStrafe, -d / 2}})
		}

	case "full-demo":
		for _, part := range []string{"range-of-motion", "wave", "look-around", "bow", "squat", "reach", "drive"} {
			var partSkipped []string
			var err error
			parts, partSkipped, err = r.body(part, margin)
			if err != nil {
				skipped = append(skipped, part)
				continue
			}
			skipped = append(skipped, partSkipped...)
			steps = append(steps, parts...)
		}
		if len(steps) == 0 {
			return nil, nil, fmt.Errorf("routine full-demo: this machine has nothing a routine can move")
		}
		return steps, skipped, nil

	default:
		names := make([]string, 0, len(Routines()))
		for _, info := range Routines() {
			names = append(names, info.Name)
		}
		return nil, nil, fmt.Errorf("no routine named %q; the routines are %s", routine, strings.Join(names, ", "))
	}
	return append(steps, home), skipped, nil
}

// Plan returns the steps of a routine for this robot, and the roles or
// sub-routines it leaves out because the machine lacks them. margin is the
// fraction of each joint's range kept clear of each limit.
func Plan(routine string, r Robot, margin float64) ([]Step, []string, error) {
	if !(margin >= 0 && margin < 0.5) {
		return nil, nil, fmt.Errorf("margin must be at least 0 and below 0.5, got %v", margin)
	}
	if err := r.validate(); err != nil {
		return nil, nil, err
	}
	steps, skipped, err := r.body(routine, margin)
	if err != nil {
		return nil, nil, err
	}
	return append([]Step{r.homeStep()}, steps...), skipped, nil
}
