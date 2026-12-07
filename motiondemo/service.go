package motiondemo

import (
	"context"
	"fmt"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/generic"
)

// Model is the generic service this module serves.
var Model = resource.NewModel("shannon", "agibot-g2-demo", "motion-demo")

func init() {
	resource.RegisterService(generic.API, Model, resource.Registration[resource.Resource, *Config]{
		Constructor: newService,
	})
}

// Config is the service's attributes. Every field is optional.
type Config struct {
	// Component names. Unset means the agibot-g2-isaac fragment's name; ""
	// means the machine has no such part.
	LeftArm      *string `json:"left_arm,omitempty"`
	RightArm     *string `json:"right_arm,omitempty"`
	Torso        *string `json:"torso,omitempty"`
	Head         *string `json:"head,omitempty"`
	LeftGripper  *string `json:"left_gripper,omitempty"`
	RightGripper *string `json:"right_gripper,omitempty"`
	Base         *string `json:"base,omitempty"`

	// LimitsDeg overrides joint limits per limb: one [min, max] in degrees
	// per joint, or null to keep the model's value for that joint.
	LimitsDeg map[string][]*[2]float64 `json:"limits_deg,omitempty"`
	// SweepDeg narrows range-of-motion per joint, in the same form as
	// LimitsDeg, for joints that cannot sweep their whole range alone. A limb
	// named here replaces the model listing's windows for that limb.
	SweepDeg map[string][]*[2]float64 `json:"sweep_deg,omitempty"`
	// MinClearanceMm is the floor check: a routine is refused when it would
	// bring the torso's end or head closer to the floor than this. Default
	// 300; 0 turns the check off.
	MinClearanceMm *float64 `json:"min_clearance_mm,omitempty"`
	// TorsoTopMm is the height of the top of the head above the torso's end
	// frame. Default 750.
	TorsoTopMm float64 `json:"torso_top_mm,omitempty"`
	// FloorZMm is the floor's height in the torso's frame. Default -40.
	FloorZMm *float64 `json:"floor_z_mm,omitempty"`
	// HomeDeg is the neutral pose per limb, in degrees. Default: zeros.
	HomeDeg map[string][]float64 `json:"home_deg,omitempty"`
	// Poses replaces routine poses: pose name -> limb -> degrees.
	Poses map[string]map[string][]float64 `json:"poses,omitempty"`
	// ModelListing names the limits listing used for a limb that serves no
	// kinematics. Default "g2_crsb_omnipicker"; "" for none.
	ModelListing *string `json:"model_listing,omitempty"`

	MaxJointDegS float64 `json:"max_joint_deg_s,omitempty"`
	// ReachToleranceDeg is how close to its target the service accepts a
	// limb that has stopped moving while the arm has not reported the move
	// done. Default 2.5.
	ReachToleranceDeg float64 `json:"reach_tolerance_deg,omitempty"`
	// WaypointHz is the rate the arms stream MoveThroughJointPositions
	// waypoints to their drives. Default 50, the isaac-sim arm's.
	WaypointHz    float64  `json:"waypoint_hz,omitempty"`
	MaxBaseMmS    float64  `json:"max_base_mm_s,omitempty"`
	MaxBaseDegS   float64  `json:"max_base_deg_s,omitempty"`
	DefaultSpeed  float64  `json:"default_speed,omitempty"`
	DefaultMargin *float64 `json:"default_margin,omitempty"`
	BaseStrafe    *bool    `json:"base_strafe,omitempty"`
	// StrafeLeadSec is extra time a strafe holds its velocity, for a swerve
	// base\'s wheels to turn sideways first. Default 0.8.
	StrafeLeadSec   *float64 `json:"strafe_lead_s,omitempty"`
	DriveDistanceMm float64  `json:"drive_distance_mm,omitempty"`
	DriveAngleDeg   float64  `json:"drive_angle_deg,omitempty"`
}

func isLimb(role string) bool {
	for _, r := range LimbRoles {
		if r == role {
			return true
		}
	}
	return false
}

// ranges reads a per-limb list of [min, max] pairs, null for "not set".
func ranges(key string, raw map[string][]*[2]float64) (map[string][]*Limit, error) {
	out := map[string][]*Limit{}
	for role, pairs := range raw {
		if !isLimb(role) {
			return nil, fmt.Errorf("%s.%s: not a limb; the limbs are %v", key, role, LimbRoles)
		}
		limits := make([]*Limit, len(pairs))
		for i, pair := range pairs {
			if pair == nil {
				continue
			}
			l := Limit{Min: pair[0], Max: pair[1]}
			if !l.valid() {
				return nil, fmt.Errorf("%s.%s joint %d: need [min, max] with min below max, got %v", key, role, i+1, *pair)
			}
			limits[i] = &l
		}
		out[role] = limits
	}
	return out, nil
}

// settings applies defaults and checks everything that needs no machine.
func (c *Config) settings() (Settings, error) {
	s := DefaultSettings()
	for role, name := range map[string]*string{
		RoleLeftArm: c.LeftArm, RoleRightArm: c.RightArm, RoleTorso: c.Torso, RoleHead: c.Head,
		RoleLeftGripper: c.LeftGripper, RoleRightGripper: c.RightGripper, RoleBase: c.Base,
	} {
		if name != nil {
			s.Names[role] = *name
		}
	}
	seen := map[string]string{}
	for _, role := range sortedKeys(s.Names) {
		name := s.Names[role]
		if name == "" {
			continue
		}
		if other, ok := seen[name]; ok {
			return s, fmt.Errorf("%s and %s both name component %q", other, role, name)
		}
		seen[name] = role
	}

	var err error
	if s.LimitsDeg, err = ranges("limits_deg", c.LimitsDeg); err != nil {
		return s, err
	}
	sweep, err := ranges("sweep_deg", c.SweepDeg)
	if err != nil {
		return s, err
	}
	for role := range c.HomeDeg {
		if !isLimb(role) {
			return s, fmt.Errorf("home_deg.%s: not a limb; the limbs are %v", role, LimbRoles)
		}
	}
	s.Home = c.HomeDeg
	for name, byRole := range c.Poses {
		if _, ok := defaultPoses[name]; !ok {
			return s, fmt.Errorf("poses.%s: no such pose; the poses are %v", name, PoseNames())
		}
		for role := range byRole {
			if !isLimb(role) {
				return s, fmt.Errorf("poses.%s.%s: not a limb; the limbs are %v", name, role, LimbRoles)
			}
		}
	}
	s.Poses = c.Poses

	listing := "g2_crsb_omnipicker"
	if c.ModelListing != nil {
		listing = *c.ModelListing
	}
	if s.Listing, err = LoadListing(listing); err != nil {
		return s, fmt.Errorf("model_listing: %w", err)
	}
	s.Sweep = map[string][]*Limit{}
	if s.Listing != nil {
		for role, windows := range s.Listing.Sweep {
			s.Sweep[role] = windows
		}
	}
	for role, windows := range sweep {
		s.Sweep[role] = windows
	}
	if c.MinClearanceMm != nil {
		s.MinClearanceMm = *c.MinClearanceMm
	}
	if c.FloorZMm != nil {
		s.FloorZMm = *c.FloorZMm
	}
	if s.MinClearanceMm < 0 {
		return s, fmt.Errorf("min_clearance_mm must be 0 or more, got %v", s.MinClearanceMm)
	}

	for key, field := range map[string]struct {
		value float64
		into  *float64
	}{
		"torso_top_mm":        {c.TorsoTopMm, &s.TorsoTopMm},
		"max_joint_deg_s":     {c.MaxJointDegS, &s.MaxJointDegS},
		"waypoint_hz":         {c.WaypointHz, &s.WaypointHz},
		"reach_tolerance_deg": {c.ReachToleranceDeg, &s.ReachToleranceDeg},
		"max_base_mm_s":       {c.MaxBaseMmS, &s.MaxBaseMmS},
		"max_base_deg_s":      {c.MaxBaseDegS, &s.MaxBaseDegS},
		"drive_distance_mm":   {c.DriveDistanceMm, &s.DriveDistanceMm},
		"drive_angle_deg":     {c.DriveAngleDeg, &s.DriveAngleDeg},
		"default_speed":       {c.DefaultSpeed, &s.DefaultSpeed},
	} {
		if field.value < 0 {
			return s, fmt.Errorf("%s must be positive, got %v", key, field.value)
		}
		if field.value > 0 {
			*field.into = field.value
		}
	}
	if s.DefaultSpeed > 1 {
		return s, fmt.Errorf("default_speed must be above 0 and at most 1, got %v", s.DefaultSpeed)
	}
	if c.DefaultMargin != nil {
		s.DefaultMargin = *c.DefaultMargin
	}
	if !(s.DefaultMargin >= 0 && s.DefaultMargin < 0.5) {
		return s, fmt.Errorf("default_margin must be at least 0 and below 0.5, got %v", s.DefaultMargin)
	}
	if c.BaseStrafe != nil {
		s.Strafe = *c.BaseStrafe
	}
	if c.StrafeLeadSec != nil {
		s.StrafeLeadSec = *c.StrafeLeadSec
	}
	if s.StrafeLeadSec < 0 {
		return s, fmt.Errorf("strafe_lead_s must be 0 or more, got %v", s.StrafeLeadSec)
	}
	return s, nil
}

// Validate checks the config and names every component as an optional
// dependency, so the service builds on a machine that lacks some of them.
func (c *Config) Validate(path string) ([]string, []string, error) {
	s, err := c.settings()
	if err != nil {
		return nil, nil, fmt.Errorf("%s: %w", path, err)
	}
	var optional []string
	for _, role := range sortedKeys(s.Names) {
		if s.Names[role] != "" {
			optional = append(optional, s.Names[role])
		}
	}
	return nil, optional, nil
}

type service struct {
	resource.Named
	resource.AlwaysRebuild
	demo *Demo
}

func newService(_ context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (resource.Resource, error) {
	c, err := resource.NativeConfig[*Config](conf)
	if err != nil {
		return nil, err
	}
	s, err := c.settings()
	if err != nil {
		return nil, err
	}
	hw := Hardware{Limbs: map[string]Limb{}, Grippers: map[string]Gripper{}}
	var missing []string
	for _, role := range LimbRoles {
		if s.Names[role] == "" {
			continue
		}
		if a, err := arm.FromDependencies(deps, s.Names[role]); err == nil {
			hw.Limbs[role] = a
		} else {
			missing = append(missing, s.Names[role])
		}
	}
	for _, role := range GripperRoles {
		if s.Names[role] == "" {
			continue
		}
		if g, err := gripper.FromDependencies(deps, s.Names[role]); err == nil {
			hw.Grippers[role] = g
		} else {
			missing = append(missing, s.Names[role])
		}
	}
	if name := s.Names[RoleBase]; name != "" {
		if b, err := base.FromDependencies(deps, name); err == nil {
			hw.Base = b
		} else {
			missing = append(missing, name)
		}
	}
	if len(missing) > 0 {
		logger.Infof("components not on this machine (yet): %v; routines that need them are refused or skip them", missing)
	}
	return &service{Named: conf.ResourceName().AsNamed(), demo: NewDemo(hw, s)}, nil
}

func (s *service) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return s.demo.Do(ctx, cmd)
}

func (s *service) Close(context.Context) error {
	s.demo.Close()
	return nil
}
