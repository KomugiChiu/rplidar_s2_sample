package main

import (
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"testing"
)

func TestDemoOptions(t *testing.T) {
	local, err := (demoOptions{Mode: "localization", Fast: true}).args()
	if err != nil || slices.Contains(local, "--fast") {
		t.Fatalf("fast localization: %v %v", local, err)
	}
	dir := t.TempDir()
	t.Setenv("MAP_DIR", dir)
	if err := os.WriteFile(filepath.Join(dir, "lab map.yaml"), nil, 0600); err != nil {
		t.Fatal(err)
	}
	args, err := (demoOptions{Mode: "amcl", Map: "lab map.yaml", Deskew: true, Fast: true, AI: true, Keepout: true}).args()
	if err != nil || !slices.Equal(args, []string{"--mode", "amcl", "--map", filepath.Join(dir, "lab map.yaml"), "--ai", "--keepout", "--deskew"}) {
		t.Fatal(args, err)
	}
	h := NewHub()
	server := Server{scripts: NewScriptRunner(dir, h)}
	mux := http.NewServeMux()
	mux.HandleFunc("POST /api/stack/{name}", server.handleStack)
	for _, tc := range []struct {
		name, body string
		code       int
	}{
		{"start_demo", `{"mode":"amcl","map":"../lab map.yaml"}`, 400},
		{"start_demo", `{"mode":"localization","deskew":true}`, 400},
		{"start_demo", `{"mode":"amcl","args":"--help"}`, 400},
		{"start_all", "{}", 409}, {"start_ai", "{}", 409}, {"stop_all", "{}", 409}, {"stop_ai", "{}", 409},
	} {
		w := httptest.NewRecorder()
		mux.ServeHTTP(w, httptest.NewRequest("POST", "/api/stack/"+tc.name, strings.NewReader(tc.body)))
		if w.Code != tc.code {
			t.Errorf("%s %s: %d", tc.name, tc.body, w.Code)
		}
	}
}
func TestDemoMonitoring(t *testing.T) {
	d := demoState{Mode: "amcl", Deskew: 1}
	if d.required("slam_toolbox", true) || !d.required("amcl", false) || !d.required("map_server", false) || !d.required("scan_deskew", false) || d.required("demo_manager", false) {
		t.Fatal("wrong process requirements")
	}
	if deskewAvailable([]byte(`{"/scan":{"pubs":1,"hz":10,"age":0}}`)) || !deskewAvailable([]byte(`{"/scan_deskew":{"pubs":1,"hz":10,"age":5,"sampled":true}}`)) {
		t.Fatal("deskew data check")
	}
	root := t.TempDir()
	t.Setenv("DEMO_RUN_DIR", root)
	if err := os.Mkdir(filepath.Join(root, "logs"), 0700); err != nil {
		t.Fatal(err)
	}
	logs := NewLogStore(NewHub())
	for path, owner := range map[string]string{"logs/startup.log": "CONSOLE", "logs/scan_deskew.log": "LIDAR", "person_recovery.log": "DEMO", "logs/nav2.log": "NAV2"} {
		p := filepath.Join(root, path)
		if err := os.WriteFile(p, []byte("sample\n"), 0600); err != nil {
			t.Fatal(err)
		}
		logs.discover(false)
		logs.readAll()
		if !slices.ContainsFunc(logs.ring, func(l LogEntry) bool { return l.Src == "file:"+p && l.Owner == owner }) {
			t.Errorf("missing %s", p)
		}
	}
}

func TestRenamedDemoEntrypoints(t *testing.T) {
	for _, tc := range []struct {
		options demoOptions
		script  string
	}{
		{demoOptions{Mode: "mapping"}, "start_demo.sh"},
		{demoOptions{Mode: "mapping", AI: true, Deskew: true}, "start_mapping_deskew.sh"},
		{demoOptions{Mode: "localization"}, "start_demo_localization.sh"},
		{demoOptions{Mode: "amcl", Map: "sample.yaml"}, "start_demo_amcl.sh"},
		{demoOptions{Mode: "amcl", Map: "sample.yaml", Deskew: true}, "start_demo_amcl_deskew.sh"},
	} {
		dir := t.TempDir()
		t.Setenv("MAP_DIR", dir)
		if err := os.WriteFile(filepath.Join(dir, "sample.yaml"), nil, 0600); err != nil {
			t.Fatal(err)
		}
		args, err := tc.options.args()
		if err != nil {
			t.Fatal(err)
		}
		script, got := demoEntrypoint(args)
		if script != tc.script || slices.Contains(got, "--deskew") {
			t.Fatalf("%s %v", script, got)
		}
		if tc.options.AI && !slices.Contains(got, "--ai") {
			t.Fatal("lost --ai")
		}
		if tc.options.Mode == "amcl" && !slices.Contains(got, filepath.Join(dir, "sample.yaml")) {
			t.Fatal("lost map path")
		}
	}
}

func TestKeepoutServerIdentification(t *testing.T) {
	d := demoState{Keepout: 1}
	for _, cmd := range []string{"component_container --ros-args -r __node:=keepout_container", "nav2_map_server/map_server --ros-args -r __node:=keepout_filter_mask_server"} {
		found := false
		for _, def := range procDefs {
			if strings.Contains(cmd, def.Match) {
				if def.Name != "keepout" || !d.required(def.Name, def.Core) {
					t.Fatal("misidentified keepout", cmd, def.Name)
				}
				found = true
				break
			}
		}
		if !found {
			t.Fatal("missing keepout", cmd)
		}
	}
}
