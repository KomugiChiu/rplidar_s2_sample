package main

import (
	"encoding/json"
	"errors"
	"os"
	"path/filepath"
	"slices"
	"strings"
)

func mapDir() string { return envOr("MAP_DIR", "/nvt_ros2_example/maps") }
func keepoutMask() string {
	return filepath.Join(envOr("NAV2_DIR", "/nvt_ros2_example/nav2"), "maps", "keepout_mask.yaml")
}
func demoRoot() string { return envOr("DEMO_RUN_DIR", "/tmp/demo_script") }
func demoMaps() []string {
	files, _ := os.ReadDir(mapDir())
	maps := []string{}
	for _, f := range files {
		if f.Type().IsRegular() && strings.HasSuffix(f.Name(), ".yaml") && f.Name() != "keepout_mask.yaml" {
			maps = append(maps, f.Name())
		}
	}
	return maps
}

type demoOptions struct {
	Mode    string `json:"mode"`
	Map     string `json:"map"`
	AI      bool   `json:"ai"`
	Fast    bool   `json:"fast"` // Accepted for compatibility. Startup is always parallel.
	Deskew  bool   `json:"deskew"`
	Keepout bool   `json:"keepout"`
}

func (o demoOptions) args() ([]string, error) {
	if !slices.Contains([]string{"mapping", "localization", "amcl"}, o.Mode) ||
		(o.Mode != "amcl" && o.Map != "") || (o.Mode == "localization" && o.Deskew) {
		return nil, errors.New("invalid demo mode or options")
	}
	args := []string{"--mode", o.Mode}
	if o.Mode == "amcl" {
		if !slices.Contains(demoMaps(), o.Map) {
			return nil, errors.New("select an existing YAML map")
		}
		args = append(args, "--map", filepath.Join(mapDir(), o.Map))
	}
	if o.AI {
		args = append(args, "--ai")
	} else {
		args = append(args, "--no-ai")
	}
	if o.Keepout {
		args = append(args, "--keepout")
	} else {
		args = append(args, "--no-keepout")
	}
	if o.Deskew {
		args = append(args, "--deskew")
	}
	return args, nil
}

type demoState struct {
	Map     string `json:"map"`
	Status  string `json:"status"`
	Mode    string `json:"mode"`
	AI      int    `json:"ai"`
	Fast    int    `json:"fast"`
	Deskew  int    `json:"deskew"`
	Keepout int    `json:"keepout"`
	Updated int64  `json:"updated"`
}

func readDemo() demoState {
	var d demoState
	b, err := os.ReadFile(filepath.Join(demoRoot(), "state.json"))
	if err != nil || json.Unmarshal(b, &d) != nil || d.Status == "" {
		return demoState{Status: "UNKNOWN"}
	}
	return d
}
func (d demoState) required(name string, core bool) bool {
	switch name {
	case "slam_toolbox":
		return d.Mode == "mapping" || d.Mode == "localization"
	case "amcl", "map_server":
		return d.Mode == "amcl"
	case "scan_deskew":
		return d.Deskew == 1
	case "demo_manager", "person_recovery", "ai_human_detection":
		return d.AI == 1
	case "keepout_container":
		return d.Keepout == 1
	}
	return core
}

func deskewAvailable(raw json.RawMessage) bool {
	var rates map[string]struct {
		Pubs    int
		Hz      float64
		Age     *float64
		Sampled bool
	}
	if json.Unmarshal(raw, &rates) != nil {
		return false
	}
	r := rates["/scan_deskew"]
	return r.Pubs > 0 && r.Hz > 0 && r.Age != nil && (*r.Age < 2 || (r.Sampled && *r.Age < 20))
}
