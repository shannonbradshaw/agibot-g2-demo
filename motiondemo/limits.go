// Package motiondemo plans and runs demonstration routines on a robot with
// arm-like limbs, grippers and a base, and serves them as DoCommands.
package motiondemo

import (
	"embed"
	"encoding/json"
	"fmt"
	"math"

	"go.viam.com/rdk/referenceframe"
)

// Roles are the parts of the robot a routine can move. Each maps to one
// component name in the service's config.
const (
	RoleLeftArm      = "left_arm"
	RoleRightArm     = "right_arm"
	RoleTorso        = "torso"
	RoleHead         = "head"
	RoleLeftGripper  = "left_gripper"
	RoleRightGripper = "right_gripper"
	RoleBase         = "base"
)

// LimbRoles are the jointed roles, in the order range-of-motion visits them.
var LimbRoles = []string{RoleLeftArm, RoleRightArm, RoleTorso, RoleHead}

// GripperRoles are the gripper roles, in the order routines visit them.
var GripperRoles = []string{RoleLeftGripper, RoleRightGripper}

// Limit is one joint's range in degrees.
type Limit struct {
	Min float64 `json:"min_deg"`
	Max float64 `json:"max_deg"`
}

// Near returns the positions a fraction margin of the range inside each limit.
func (l Limit) Near(margin float64) (lo, hi float64) {
	keep := margin * (l.Max - l.Min)
	return l.Min + keep, l.Max - keep
}

// Clamp returns v moved inside the range, margin kept clear of each limit.
func (l Limit) Clamp(v, margin float64) float64 {
	lo, hi := l.Near(margin)
	return math.Min(math.Max(v, lo), hi)
}

func (l Limit) valid() bool {
	return !math.IsNaN(l.Min) && !math.IsNaN(l.Max) && !math.IsInf(l.Min, 0) && !math.IsInf(l.Max, 0) && l.Min < l.Max
}

// LimbLimits is the joint limits of one limb and where they came from:
// "kinematics", "listing:<name>", "config", or "<one of the first two>+config".
type LimbLimits struct {
	Source string
	Joints []Limit
}

// Listing is a robot model's joint limits per role, shipped with the module
// for limbs whose component serves no kinematics.
type Listing struct {
	Name  string             `json:"model"`
	Limbs map[string][]Limit `json:"limbs"`
	// Sweep is the default range-of-motion window per joint for this robot:
	// nil for a joint that can sweep its whole range alone.
	Sweep map[string][]*Limit `json:"sweep_deg"`
}

//go:embed data/*.limits.json
var listings embed.FS

// LoadListing returns the named listing. An empty name means no listing.
func LoadListing(name string) (*Listing, error) {
	if name == "" {
		return nil, nil
	}
	raw, err := listings.ReadFile("data/" + name + ".limits.json")
	if err != nil {
		return nil, fmt.Errorf("no model listing named %q ships with this module", name)
	}
	var listing Listing
	if err := json.Unmarshal(raw, &listing); err != nil {
		return nil, fmt.Errorf("model listing %q: %w", name, err)
	}
	return &listing, nil
}

// ModelLimits reads each joint's limits, in degrees, from a kinematic model.
func ModelLimits(model referenceframe.Model) []Limit {
	dof := model.DoF()
	out := make([]Limit, len(dof))
	for i, l := range dof {
		out[i] = Limit{Min: l.Min * 180 / math.Pi, Max: l.Max * 180 / math.Pi}
	}
	return out
}

// ResolveLimits picks the limits of a limb with dof joints. A joint with a
// config override uses it. The rest come from the limb's own kinematics when
// they have dof joints, else from the listing when it has dof joints for the
// role.
func ResolveLimits(
	role string, dof int, override []*Limit, kinematics func() ([]Limit, error), listing *Listing,
) (LimbLimits, error) {
	overridden := 0
	if override != nil {
		if len(override) != dof {
			return LimbLimits{}, fmt.Errorf(
				"limits_deg.%s has %d entries; the limb has %d joints", role, len(override), dof)
		}
		for i, o := range override {
			if o == nil {
				continue
			}
			if !o.valid() {
				return LimbLimits{}, fmt.Errorf(
					"limits_deg.%s joint %d: need finite numbers with min below max, got [%v, %v]", role, i+1, o.Min, o.Max)
			}
			overridden++
		}
	}
	apply := func(base []Limit) []Limit {
		out := make([]Limit, dof)
		copy(out, base)
		for i, o := range override {
			if o != nil {
				out[i] = *o
			}
		}
		return out
	}
	if overridden == dof {
		return LimbLimits{Source: "config", Joints: apply(nil)}, nil
	}

	var base []Limit
	source := ""
	kinProblem := "no kinematics"
	if kinematics != nil {
		got, err := kinematics()
		switch {
		case err != nil:
			kinProblem = "kinematics: " + err.Error()
		case len(got) != dof:
			kinProblem = fmt.Sprintf("kinematics describe %d joints", len(got))
		default:
			base, source = got, "kinematics"
		}
	}
	if base == nil && listing != nil && len(listing.Limbs[role]) == dof {
		base, source = listing.Limbs[role], "listing:"+listing.Name
	}
	if base == nil {
		return LimbLimits{}, fmt.Errorf(
			"no joint limits for %s (%d joints): %s, and no model listing fits; set limits_deg.%s in the service config",
			role, dof, kinProblem, role)
	}
	joints := apply(base)
	for i, l := range joints {
		if !l.valid() {
			return LimbLimits{}, fmt.Errorf("%s joint %d: %s gives an empty range [%v, %v]", role, i+1, source, l.Min, l.Max)
		}
	}
	if overridden > 0 {
		source += "+config"
	}
	return LimbLimits{Source: source, Joints: joints}, nil
}
