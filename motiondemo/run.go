package motiondemo

import (
	"context"
	"fmt"
	"math"
	"sort"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"
)

// Limb is the part of an arm component the routines use. Joint values are
// radians, as in the Viam arm API.
type Limb interface {
	JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error)
	MoveThroughJointPositions(
		ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, extra map[string]interface{},
	) error
	Kinematics(ctx context.Context) (referenceframe.Model, error)
	Stop(ctx context.Context, extra map[string]interface{}) error
}

// Gripper is the part of a gripper component the routines use.
type Gripper interface {
	Open(ctx context.Context, extra map[string]interface{}) error
	Grab(ctx context.Context, extra map[string]interface{}) (bool, error)
	Stop(ctx context.Context, extra map[string]interface{}) error
}

// Base is the part of a base component the routines use.
type Base interface {
	MoveStraight(ctx context.Context, distanceMm int, mmPerSec float64, extra map[string]interface{}) error
	Spin(ctx context.Context, angleDeg, degsPerSec float64, extra map[string]interface{}) error
	SetVelocity(ctx context.Context, linear, angular r3.Vector, extra map[string]interface{}) error
	Stop(ctx context.Context, extra map[string]interface{}) error
}

// Hardware is the components on the machine, by role. A role that is absent
// from the machine is absent here.
type Hardware struct {
	Limbs    map[string]Limb
	Grippers map[string]Gripper
	Base     Base
}

// Pace sets how fast steps run. Speed (above 0, at most 1) scales the three
// maximums. A joint move is one MoveThroughJointPositions call per limb, a
// straight line in joint space cut into waypoints Speed x MaxJointDegS /
// WaypointHz degrees apart on the joint that travels furthest. An arm that
// streams waypoints to its drives at WaypointHz (viam-labs:isaac-sim does, at
// 50 Hz) then moves at the asked speed. The same speed goes in the call's
// MaxVelRads option for arms that plan their own timing.
type Pace struct {
	Speed        float64
	MaxJointDegS float64
	WaypointHz   float64
	MaxBaseMmS   float64
	MaxBaseDegS  float64
	// StrafeLeadSec is added to the time a strafe holds its velocity, for the
	// wheels of a swerve base to turn sideways before the base moves.
	StrafeLeadSec float64
	// ReachToleranceDeg and SettlePoll are the service's own test for "the
	// limb is there": every joint within ReachToleranceDeg of the target and
	// still for settlePolls reads SettlePoll apart. It ends a move the arm is
	// still waiting on, and decides whether an arm's error is a failure.
	ReachToleranceDeg float64
	SettlePoll        time.Duration
	Now               func() time.Time
	Sleep             func(ctx context.Context, d time.Duration) error
}

// ProbeResult is where a joint was after a range-of-motion step.
type ProbeResult struct {
	Role       string
	Joint      int
	End        string
	TargetDeg  float64
	ReachedDeg float64
	Window     *Limit  // set when sweep_deg limited the target
	StartDeg   float64 // where the joint was before the step
}

// Observer receives progress from Execute. Any field may be nil.
type Observer struct {
	Step  func(index int, step Step)
	Moved func(role string)
	// Note reports a move the service accepted on its own tolerance: the
	// limb, the joint furthest from its target, how far, and why.
	Note  func(role string, joint int, offDeg float64, why string)
	Probe func(result ProbeResult)
}

// RealSleep waits for d or until ctx ends.
func RealSleep(ctx context.Context, d time.Duration) error {
	timer := time.NewTimer(d)
	defer timer.Stop()
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-timer.C:
		return nil
	}
}

func toDeg(rad []referenceframe.Input) []float64 {
	out := make([]float64, len(rad))
	for i, v := range rad {
		out[i] = v * 180 / math.Pi
	}
	return out
}

func toRad(deg []float64) []referenceframe.Input {
	out := make([]referenceframe.Input, len(deg))
	for i, v := range deg {
		out[i] = v * math.Pi / 180
	}
	return out
}

func sortedKeys[V any](m map[string]V) []string {
	keys := make([]string, 0, len(m))
	for k := range m {
		keys = append(keys, k)
	}
	sort.Strings(keys)
	return keys
}

// Execute runs the steps in order and returns the first error, with the
// step's label. It returns ctx's error as soon as ctx ends. It does not stop
// the components on error; the caller does.
func Execute(ctx context.Context, hw Hardware, steps []Step, pace Pace, obs *Observer) error {
	if obs == nil {
		obs = &Observer{}
	}
	for i, step := range steps {
		if err := ctx.Err(); err != nil {
			return err
		}
		if obs.Step != nil {
			obs.Step(i, step)
		}
		if err := executeStep(ctx, hw, step, pace, obs); err != nil {
			if ctx.Err() != nil {
				return ctx.Err()
			}
			return fmt.Errorf("step %d of %d (%s): %w", i+1, len(steps), step.Label, err)
		}
	}
	return nil
}

func executeStep(ctx context.Context, hw Hardware, step Step, pace Pace, obs *Observer) error {
	moved := func(role string) {
		if obs.Moved != nil {
			obs.Moved(role)
		}
	}
	probeStart := 0.0
	if p := step.Probe; p != nil {
		limb, ok := hw.Limbs[p.Role]
		if !ok {
			return fmt.Errorf("no %s on this machine", p.Role)
		}
		before, err := limb.JointPositions(ctx, nil)
		if err != nil {
			return fmt.Errorf("%s joint positions: %w", p.Role, err)
		}
		if p.Joint >= len(before) {
			return fmt.Errorf("%s reports %d joints; the step measures joint %d", p.Role, len(before), p.Joint+1)
		}
		probeStart = before[p.Joint] * 180 / math.Pi
	}
	if len(step.Joints) > 0 {
		if err := moveJoints(ctx, hw, step.Joints, pace, moved, obs.Note); err != nil {
			return err
		}
	}
	for _, role := range sortedKeys(step.Grippers) {
		gripper, ok := hw.Grippers[role]
		if !ok {
			return fmt.Errorf("no %s on this machine", role)
		}
		moved(role)
		var err error
		if step.Grippers[role] == GripClose {
			_, err = gripper.Grab(ctx, nil)
		} else {
			err = gripper.Open(ctx, nil)
		}
		if err != nil {
			return fmt.Errorf("%s %s: %w", role, step.Grippers[role], err)
		}
	}
	if step.Base != nil {
		if hw.Base == nil {
			return fmt.Errorf("no %s on this machine", RoleBase)
		}
		if err := moveBase(ctx, hw.Base, *step.Base, pace, moved); err != nil {
			return fmt.Errorf("base %s: %w", step.Base.Kind, err)
		}
	}
	if step.PauseSec > 0 {
		if err := pace.Sleep(ctx, time.Duration(step.PauseSec*float64(time.Second))); err != nil {
			return err
		}
	}
	if p := step.Probe; p != nil && obs.Probe != nil {
		now, err := hw.Limbs[p.Role].JointPositions(ctx, nil)
		if err != nil {
			return fmt.Errorf("%s joint positions: %w", p.Role, err)
		}
		if p.Joint >= len(now) {
			return fmt.Errorf("%s reports %d joints; the step measures joint %d", p.Role, len(now), p.Joint+1)
		}
		obs.Probe(ProbeResult{
			Role: p.Role, Joint: p.Joint, End: p.End, Window: p.Window, StartDeg: probeStart,
			TargetDeg: step.Joints[p.Role][p.Joint], ReachedDeg: now[p.Joint] * 180 / math.Pi,
		})
	}
	return nil
}

// moveJoints moves every limb in targets (degrees) from where it is to its
// target along a straight line in joint space, all arriving together.
func moveJoints(
	ctx context.Context, hw Hardware, targets map[string][]float64, pace Pace, moved func(string), note func(string, int, float64, string),
) error {
	roles := sortedKeys(targets)
	start := map[string][]float64{}
	furthest := 0.0
	for _, role := range roles {
		limb, ok := hw.Limbs[role]
		if !ok {
			return fmt.Errorf("no %s on this machine", role)
		}
		now, err := limb.JointPositions(ctx, nil)
		if err != nil {
			return fmt.Errorf("%s joint positions: %w", role, err)
		}
		if len(now) != len(targets[role]) {
			return fmt.Errorf("%s reports %d joints; the step has %d", role, len(now), len(targets[role]))
		}
		start[role] = toDeg(now)
		for i, v := range start[role] {
			furthest = math.Max(furthest, math.Abs(targets[role][i]-v))
		}
	}
	degS := pace.Speed * pace.MaxJointDegS
	count := int(math.Max(1, math.Ceil(furthest/(degS/pace.WaypointHz)-1e-9)))
	options := &arm.MoveOptions{MaxVelRads: degS * math.Pi / 180}
	var wg sync.WaitGroup
	errs := make([]error, len(roles))
	for r, role := range roles {
		path := make([][]referenceframe.Input, count)
		for k := 1; k <= count; k++ {
			fraction := float64(k) / float64(count)
			waypoint := make([]float64, len(targets[role]))
			for i, target := range targets[role] {
				waypoint[i] = start[role][i] + fraction*(target-start[role][i])
			}
			if k == count {
				copy(waypoint, targets[role]) // exactly the target, no rounding
			}
			path[k-1] = toRad(waypoint)
		}
		moved(role)
		wg.Add(1)
		go func() {
			defer wg.Done()
			defer func() {
				if rec := recover(); rec != nil {
					errs[r] = fmt.Errorf("%s: %w", role, &PanicError{Value: fmt.Sprint(rec)})
				}
			}()
			if err := moveLimb(ctx, hw.Limbs[role], role, path, targets[role], options, pace, note); err != nil {
				errs[r] = fmt.Errorf("%s: %w", role, err)
			}
		}()
	}
	wg.Wait()
	for _, err := range errs {
		if err != nil {
			return err
		}
	}
	return nil
}

// PanicError is a panic in a component call or in the routine's own code,
// caught so that it ends the routine and not the module.
type PanicError struct{ Value string }

func (e *PanicError) Error() string { return "panic: " + e.Value }

// settlePolls is how many reads in a row must find the limb at the target and
// still before the service calls the move done itself.
const settlePolls = 5

// stillDeg is how little a joint may move between two reads to count as still.
const stillDeg = 0.05

// offTarget returns the largest distance of any joint from its target, in
// degrees, and that joint's number, counted from 1.
func offTarget(now, target []float64) (float64, int) {
	worst, joint := 0.0, 1
	for i := range target {
		if i < len(now) && math.Abs(now[i]-target[i]) > worst {
			worst, joint = math.Abs(now[i]-target[i]), i+1
		}
	}
	return worst, joint
}

// moveLimb sends one limb along the path and returns when the arm reports the
// move done, or when the limb has settled within the service's tolerance of
// the target while the arm still waits. An arm whose drives settle a little
// off target under load never reports done; isaac-sim fails such a move after
// 30 s. An error from the arm counts only if the limb is outside the tolerance.
func moveLimb(
	ctx context.Context, limb Limb, role string, path [][]referenceframe.Input, target []float64,
	options *arm.MoveOptions, pace Pace, note func(string, int, float64, string),
) error {
	callCtx, cancel := context.WithCancel(ctx)
	defer cancel()
	result := make(chan error, 1)
	go func() {
		defer func() {
			if r := recover(); r != nil {
				result <- &PanicError{Value: fmt.Sprint(r)}
			}
		}()
		result <- limb.MoveThroughJointPositions(callCtx, path, options, nil)
	}()

	accepted := func(off float64, joint int, why string) {
		if note != nil {
			note(role, joint, off, why)
		}
	}
	finished := func(err error) error {
		if err == nil {
			return nil
		}
		if ctx.Err() != nil {
			return ctx.Err()
		}
		if now, perr := limb.JointPositions(ctx, nil); perr == nil && len(now) == len(target) {
			if off, joint := offTarget(toDeg(now), target); off <= pace.ReachToleranceDeg {
				accepted(off, joint, "the arm reported an error")
				return nil
			}
		}
		return err
	}
	var prev []float64
	calm := 0
	for {
		select {
		case err := <-result:
			return finished(err)
		default:
		}
		if err := pace.Sleep(ctx, pace.SettlePoll); err != nil {
			cancel()
			<-result
			return err
		}
		raw, err := limb.JointPositions(ctx, nil)
		if err != nil || len(raw) != len(target) {
			calm = 0
			continue
		}
		now := toDeg(raw)
		off, joint := offTarget(now, target)
		moved, _ := offTarget(now, prev)
		if prev != nil && off <= pace.ReachToleranceDeg && moved <= stillDeg {
			calm++
		} else {
			calm = 0
		}
		prev = now
		if calm >= settlePolls {
			select {
			case err := <-result:
				return finished(err)
			default:
			}
			cancel()
			<-result
			accepted(off, joint, "the limb had settled and the arm had not reported the move done")
			return nil
		}
	}
}

func moveBase(ctx context.Context, base Base, move BaseMove, pace Pace, moved func(string)) error {
	moved(RoleBase)
	mmS := pace.Speed * pace.MaxBaseMmS
	switch move.Kind {
	case BaseStop:
		return base.Stop(ctx, nil)
	case BaseStraight:
		return base.MoveStraight(ctx, int(math.Round(move.Amount)), mmS, nil)
	case BaseSpin:
		return base.Spin(ctx, move.Amount, pace.Speed*pace.MaxBaseDegS, nil)
	case BaseStrafe:
		// the Viam base API has no sideways move of a set distance: hold a
		// sideways velocity (+x is right) for distance / speed plus the lead, then stop
		velocity := math.Copysign(mmS, move.Amount)
		if err := base.SetVelocity(ctx, r3.Vector{X: velocity}, r3.Vector{}, nil); err != nil {
			return err
		}
		sleepErr := pace.Sleep(ctx, time.Duration((math.Abs(move.Amount)/mmS+pace.StrafeLeadSec)*float64(time.Second)))
		if err := base.Stop(context.WithoutCancel(ctx), nil); err != nil {
			return err
		}
		return sleepErr
	}
	return fmt.Errorf("unknown base move %q", move.Kind)
}
