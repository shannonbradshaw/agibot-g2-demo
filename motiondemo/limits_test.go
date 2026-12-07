package motiondemo

import (
	"errors"
	"math"
	"strings"
	"testing"

	"go.viam.com/rdk/referenceframe"
)

func near(a, b float64) bool { return math.Abs(a-b) < 1e-6 }

func lim(min, max float64) *Limit { return &Limit{Min: min, Max: max} }

func kinOK(limits ...Limit) func() ([]Limit, error) {
	return func() ([]Limit, error) { return limits, nil }
}

func kinErr() ([]Limit, error) { return nil, errors.New("no kinematics file known for arm torso") }

var twoJointListing = &Listing{Name: "testbot", Limbs: map[string][]Limit{
	RoleTorso: {{Min: -10, Max: 10}, {Min: 0, Max: 90}},
}}

func TestResolveLimitsPrefersKinematics(t *testing.T) {
	got, err := ResolveLimits(RoleTorso, 2, nil, kinOK(Limit{-20, 20}, Limit{-5, 50}), twoJointListing)
	if err != nil {
		t.Fatal(err)
	}
	if got.Source != "kinematics" {
		t.Fatalf("source = %q, want kinematics", got.Source)
	}
	if got.Joints[0] != (Limit{-20, 20}) || got.Joints[1] != (Limit{-5, 50}) {
		t.Fatalf("joints = %v", got.Joints)
	}
}

func TestResolveLimitsFallsBackToListingWhenKinematicsFail(t *testing.T) {
	got, err := ResolveLimits(RoleTorso, 2, nil, kinErr, twoJointListing)
	if err != nil {
		t.Fatal(err)
	}
	if got.Source != "listing:testbot" {
		t.Fatalf("source = %q, want listing:testbot", got.Source)
	}
	if got.Joints[1] != (Limit{0, 90}) {
		t.Fatalf("joints = %v", got.Joints)
	}
}

func TestResolveLimitsFallsBackWhenKinematicsHaveAnotherJointCount(t *testing.T) {
	got, err := ResolveLimits(RoleTorso, 2, nil, kinOK(Limit{-1, 1}), twoJointListing)
	if err != nil {
		t.Fatal(err)
	}
	if got.Source != "listing:testbot" {
		t.Fatalf("source = %q", got.Source)
	}
}

func TestResolveLimitsErrorsWithNoSource(t *testing.T) {
	// the listing has two torso joints, the arm reports three; nothing fits
	_, err := ResolveLimits(RoleTorso, 3, nil, kinErr, twoJointListing)
	if err == nil {
		t.Fatal("want an error")
	}
	for _, want := range []string{"torso", "limits_deg", "no kinematics file known"} {
		if !strings.Contains(err.Error(), want) {
			t.Errorf("error %q does not mention %q", err, want)
		}
	}
	if _, err := ResolveLimits(RoleHead, 2, nil, kinErr, nil); err == nil {
		t.Fatal("want an error with no listing")
	}
}

func TestResolveLimitsFullOverrideNeedsNoOtherSource(t *testing.T) {
	called := false
	kin := func() ([]Limit, error) { called = true; return nil, errors.New("boom") }
	got, err := ResolveLimits(RoleTorso, 2, []*Limit{lim(-1, 1), lim(-2, 2)}, kin, nil)
	if err != nil {
		t.Fatal(err)
	}
	if got.Source != "config" || called {
		t.Fatalf("source = %q, kinematics called = %v", got.Source, called)
	}
	if got.Joints[1] != (Limit{-2, 2}) {
		t.Fatalf("joints = %v", got.Joints)
	}
}

func TestResolveLimitsPartialOverrideKeepsTheModelForTheRest(t *testing.T) {
	got, err := ResolveLimits(RoleTorso, 2, []*Limit{nil, lim(-2, 2)}, kinOK(Limit{-20, 20}, Limit{-5, 50}), nil)
	if err != nil {
		t.Fatal(err)
	}
	if got.Source != "kinematics+config" {
		t.Fatalf("source = %q", got.Source)
	}
	if got.Joints[0] != (Limit{-20, 20}) || got.Joints[1] != (Limit{-2, 2}) {
		t.Fatalf("joints = %v", got.Joints)
	}
}

func TestResolveLimitsRejectsBadOverrides(t *testing.T) {
	if _, err := ResolveLimits(RoleTorso, 2, []*Limit{lim(-1, 1)}, kinErr, nil); err == nil ||
		!strings.Contains(err.Error(), "2 joints") {
		t.Errorf("wrong length: err = %v", err)
	}
	if _, err := ResolveLimits(RoleTorso, 1, []*Limit{lim(5, 5)}, kinErr, nil); err == nil ||
		!strings.Contains(err.Error(), "min") {
		t.Errorf("min == max: err = %v", err)
	}
	if _, err := ResolveLimits(RoleTorso, 1, []*Limit{lim(math.NaN(), 5)}, kinErr, nil); err == nil {
		t.Errorf("NaN: want an error")
	}
}

func TestResolveLimitsRejectsAnEmptyRangeFromTheModel(t *testing.T) {
	// a model that reports min >= max for a joint cannot be swept
	_, err := ResolveLimits(RoleTorso, 1, nil, kinOK(Limit{3, 3}), nil)
	if err == nil {
		t.Fatal("want an error")
	}
}

func TestModelLimitsConvertsRadiansToDegrees(t *testing.T) {
	sva := []byte(`{"name":"t","kinematic_param_type":"SVA","links":[{"id":"base","parent":"world"},{"id":"l1","parent":"j1","translation":{"x":0,"y":0,"z":100}}],
"joints":[{"id":"j1","type":"revolute","parent":"base","axis":{"x":0,"y":0,"z":1},"max":90,"min":-45}]}`)
	model, err := referenceframe.UnmarshalModelJSON(sva, "t")
	if err != nil {
		t.Fatal(err)
	}
	got := ModelLimits(model)
	if len(got) != 1 || !near(got[0].Min, -45) || !near(got[0].Max, 90) {
		t.Fatalf("limits = %v", got)
	}
}

func TestG2ListingHasEveryLimb(t *testing.T) {
	listing, err := LoadListing("g2_crsb_omnipicker")
	if err != nil {
		t.Fatal(err)
	}
	for role, want := range map[string]int{RoleTorso: 5, RoleHead: 3, RoleLeftArm: 7, RoleRightArm: 7} {
		if got := len(listing.Limbs[role]); got != want {
			t.Errorf("%s: %d joints, want %d", role, got, want)
		}
	}
	// spot check against AgiBot's file: the elbow is not symmetric
	if elbow := listing.Limbs[RoleLeftArm][3]; !near(elbow.Min, -143.0045) || !near(elbow.Max, 58.0005) {
		t.Errorf("left elbow = %v", elbow)
	}
	if _, err := LoadListing("no-such-robot"); err == nil {
		t.Error("unknown listing: want an error")
	}
	if l, err := LoadListing(""); err != nil || l != nil {
		t.Errorf("empty name turns the listing off: got %v, %v", l, err)
	}
}

func TestLimitNearAndClamp(t *testing.T) {
	l := Limit{Min: -100, Max: 100}
	lo, hi := l.Near(0.1)
	if !near(lo, -80) || !near(hi, 80) {
		t.Fatalf("near = %v, %v", lo, hi)
	}
	if got := l.Clamp(95, 0.1); !near(got, 80) {
		t.Errorf("clamp high = %v", got)
	}
	if got := l.Clamp(-500, 0); !near(got, -100) {
		t.Errorf("clamp low = %v", got)
	}
	if got := l.Clamp(12, 0.1); !near(got, 12) {
		t.Errorf("clamp inside = %v", got)
	}
}
