package motiondemo

import (
	"context"
	"encoding/json"
	"sort"
	"strings"
	"testing"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/testutils/inject"
)

func parseConfig(t *testing.T, raw string) *Config {
	t.Helper()
	var conf Config
	if err := json.Unmarshal([]byte(raw), &conf); err != nil {
		t.Fatal(err)
	}
	return &conf
}

func TestAnEmptyConfigNamesTheFragmentsComponentsAsOptionalDependencies(t *testing.T) {
	conf := parseConfig(t, `{}`)
	required, optional, err := conf.Validate("services.0")
	if err != nil {
		t.Fatal(err)
	}
	if len(required) != 0 {
		t.Errorf("required = %v; a machine without one of the parts must still build the service", required)
	}
	sort.Strings(optional)
	if got := strings.Join(optional, ","); got != "base,head,left-arm,left-gripper,right-arm,right-gripper,torso" {
		t.Errorf("optional = %s", got)
	}
	s, err := conf.settings()
	if err != nil {
		t.Fatal(err)
	}
	if s.Listing == nil || s.Listing.Name != "g2_crsb_omnipicker" {
		t.Errorf("listing = %v, want the G2's by default", s.Listing)
	}
	if w := s.Sweep[RoleTorso]; len(w) != 5 || w[1] == nil {
		t.Errorf("sweep windows = %v, want the G2 listing's by default", s.Sweep)
	}
	if s.MinClearanceMm != 300 || s.TorsoTopMm != 750 || s.FloorZMm != -40 {
		t.Errorf("floor check defaults = %v, %v, %v", s.MinClearanceMm, s.TorsoTopMm, s.FloorZMm)
	}
	if s.DefaultSpeed != 0.5 || s.DefaultMargin != 0.05 || s.MaxJointDegS != 100 || s.WaypointHz != 50 || s.ReachToleranceDeg != 1.5 || s.StrafeLeadSec != 0.8 || !s.Strafe {
		t.Errorf("defaults = %+v", s)
	}
}

func TestConfigRenamesAndTurnsOffRolesAndSetsEverythingElse(t *testing.T) {
	conf := parseConfig(t, `{
		"left_arm": "arm-l", "base": "", "model_listing": "",
		"limits_deg": {"head": [[-10, 10], null, [-1, 20]]},
		"home_deg": {"head": [1, 2, 3]},
		"sweep_deg": {"torso": [null, [0, 90], null, null, null]},
		"min_clearance_mm": 0, "torso_top_mm": 500, "floor_z_mm": -10,
		"poses": {"bow": {"torso": [0, 0, 20, 0, 0]}},
		"max_joint_deg_s": 25, "waypoint_hz": 20, "reach_tolerance_deg": 0.8, "max_base_mm_s": 200, "max_base_deg_s": 30,
		"default_speed": 0.3, "default_margin": 0.1,
		"base_strafe": false, "strafe_lead_s": 0, "drive_distance_mm": 250, "drive_angle_deg": 45
	}`)
	_, optional, err := conf.Validate("services.0")
	if err != nil {
		t.Fatal(err)
	}
	sort.Strings(optional)
	if got := strings.Join(optional, ","); got != "arm-l,head,left-gripper,right-arm,right-gripper,torso" {
		t.Errorf("optional = %s", got)
	}
	s, err := conf.settings()
	if err != nil {
		t.Fatal(err)
	}
	if s.Names[RoleLeftArm] != "arm-l" || s.Names[RoleBase] != "" || s.Listing != nil {
		t.Errorf("names = %v, listing = %v", s.Names, s.Listing)
	}
	head := s.LimitsDeg[RoleHead]
	if len(head) != 3 || *head[0] != (Limit{-10, 10}) || head[1] != nil || *head[2] != (Limit{-1, 20}) {
		t.Errorf("limits_deg.head = %v", head)
	}
	if w := s.Sweep[RoleTorso]; len(w) != 5 || *w[1] != (Limit{0, 90}) || w[2] != nil {
		t.Errorf("sweep_deg.torso = %v, want the config's in place of the listing's", w)
	}
	if s.MinClearanceMm != 0 || s.TorsoTopMm != 500 || s.FloorZMm != -10 {
		t.Errorf("floor check = %v, %v, %v", s.MinClearanceMm, s.TorsoTopMm, s.FloorZMm)
	}
	if s.Home[RoleHead][2] != 3 || s.Poses["bow"][RoleTorso][2] != 20 {
		t.Errorf("home = %v, poses = %v", s.Home, s.Poses)
	}
	if s.MaxJointDegS != 25 || s.WaypointHz != 20 || s.ReachToleranceDeg != 0.8 || s.MaxBaseMmS != 200 || s.MaxBaseDegS != 30 || s.DefaultSpeed != 0.3 ||
		s.DefaultMargin != 0.1 || s.Strafe || s.StrafeLeadSec != 0 || s.DriveDistanceMm != 250 || s.DriveAngleDeg != 45 {
		t.Errorf("settings = %+v", s)
	}
}

func TestValidateRejectsWhatCannotWork(t *testing.T) {
	cases := map[string]string{
		`{"limits_deg": {"left_leg": [[0, 1]]}}`:    "left_leg",
		`{"limits_deg": {"head": [[5, 5]]}}`:        "min",
		`{"sweep_deg": {"base": [[0, 1]]}}`:         "base",
		`{"sweep_deg": {"head": [[3, 1]]}}`:         "min",
		`{"torso_top_mm": -1}`:                      "torso_top_mm",
		`{"home_deg": {"base": [0]}}`:               "base",
		`{"poses": {"moonwalk": {"torso": [0]}}}`:   "moonwalk",
		`{"poses": {"bow": {"left_gripper": [0]}}}`: "left_gripper",
		`{"model_listing": "r2d2"}`:                 "r2d2",
		`{"default_speed": 2}`:                      "default_speed",
		`{"default_margin": 0.5}`:                   "default_margin",
		`{"max_joint_deg_s": -1}`:                   "max_joint_deg_s",
		`{"drive_distance_mm": -5}`:                 "drive_distance_mm",
		`{"left_arm": "arm", "right_arm": "arm"}`:   "arm",
	}
	for raw, want := range cases {
		_, _, err := parseConfig(t, raw).Validate("services.0")
		if err == nil || !strings.Contains(err.Error(), want) {
			t.Errorf("%s: err = %v, want one naming %s", raw, err, want)
		}
	}
}

func TestTheServiceBuildsWithTheComponentsThatExistAndAnswersDoCommands(t *testing.T) {
	head := inject.NewArm("head")
	pos := []referenceframe.Input{0, 0, 0}
	head.JointPositionsFunc = func(context.Context, map[string]interface{}) ([]referenceframe.Input, error) {
		return pos, nil
	}
	head.MoveThroughJointPositionsFunc = func(
		_ context.Context, path [][]referenceframe.Input, _ *arm.MoveOptions, _ map[string]interface{},
	) error {
		pos = path[len(path)-1]
		return nil
	}
	head.StopFunc = func(context.Context, map[string]interface{}) error { return nil }
	deps := resource.Dependencies{arm.Named("head"): head}
	conf := resource.Config{
		Name: "motion-demo", API: generic.API, Model: Model,
		ConvertedAttributes: parseConfig(t, `{"limits_deg": {"head": [[-40, 40], [-8, 8], [-1, 30]]}}`),
	}
	svc, err := newService(context.Background(), deps, conf, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	defer svc.Close(context.Background())

	limits, err := svc.DoCommand(context.Background(), map[string]interface{}{"command": "limits"})
	if err != nil {
		t.Fatal(err)
	}
	if len(limits) != 1 || limits[RoleHead].(map[string]interface{})["source"] != "config" {
		t.Errorf("limits = %v, want only the head, from config", limits)
	}
	_, err = svc.DoCommand(context.Background(), map[string]interface{}{"command": "run", "routine": "drive"})
	if err == nil || !strings.Contains(err.Error(), `"base"`) {
		t.Errorf("drive without a base: err = %v", err)
	}
	if _, err := svc.DoCommand(context.Background(), map[string]interface{}{"command": "home", "speed": 1.0}); err != nil {
		t.Errorf("home with only a head: %v", err)
	}
}
