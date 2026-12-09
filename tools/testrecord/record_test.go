/*
This file is part of rclgo

Copyright © 2026 Merlin Drones

Licensed under the Apache License, Version 2.0 (the "License");
    http://www.apache.org/licenses/LICENSE-2.0
*/

package main

import (
	"bytes"
	"encoding/json"
	"os"
	"path/filepath"
	"reflect"
	"strings"
	"testing"
)

// A stream as go test -json writes it for: a package with a passing test, a
// failing test with a subtest and a skipped test (shuffled); a package without
// test files; a package that does not build; and a non-JSON line.
const stream = `{"Action":"start","Package":"example/a"}
{"Action":"output","Package":"example/a","Output":"-test.shuffle 1765000000123\n"}
{"Action":"run","Package":"example/a","Test":"TestOK"}
{"Action":"output","Package":"example/a","Test":"TestOK","Output":"=== RUN   TestOK\n"}
{"Action":"output","Package":"example/a","Test":"TestOK","Output":"noise from a passing test\n"}
{"Action":"pass","Package":"example/a","Test":"TestOK","Elapsed":0.01}
{"Action":"run","Package":"example/a","Test":"TestBad"}
{"Action":"output","Package":"example/a","Test":"TestBad","Output":"    bad_test.go:9: wanted 1, got 2\n"}
{"Action":"run","Package":"example/a","Test":"TestBad/sub"}
{"Action":"fail","Package":"example/a","Test":"TestBad/sub","Elapsed":0}
{"Action":"fail","Package":"example/a","Test":"TestBad","Elapsed":0.02}
{"Action":"skip","Package":"example/a","Test":"TestSkip","Elapsed":0}
{"Action":"output","Package":"example/a","Output":"FAIL\texample/a\t0.05s\n"}
{"Action":"fail","Package":"example/a","Elapsed":0.05}
{"Action":"output","Package":"example/empty","Output":"?   \texample/empty\t[no test files]\n"}
{"Action":"skip","Package":"example/empty","Elapsed":0}
{"ImportPath":"example/broken","Action":"build-output","Output":"broken.go:3:1: syntax error\n"}
{"ImportPath":"example/broken","Action":"build-fail"}
{"Action":"output","Package":"example/broken","Output":"FAIL\texample/broken [build failed]\n"}
{"Action":"fail","Package":"example/broken","Elapsed":0}
not json: go: downloading something
`

func TestCollector(t *testing.T) {
	var term, raw bytes.Buffer
	c := newCollector(&term)
	if err := c.read(strings.NewReader(stream), &raw); err != nil {
		t.Fatal(err)
	}
	if raw.String() != stream {
		t.Errorf("raw copy differs from the stream:\n%s", raw.String())
	}

	got := c.results()
	want := Results{
		Packages: []PackageResult{
			{Package: "example/a", Result: "fail", ElapsedS: 0.05, ShuffleSeed: "1765000000123", Passed: 1, Failed: 1, Skipped: 1},
			{Package: "example/broken", Result: "fail"},
			{Package: "example/empty", Result: "skip"},
		},
		Passed: 1, Failed: 1, Skipped: 1,
		FailedTests:    []string{"example/a TestBad"},
		FailedPackages: []string{"example/broken"},
	}
	if !reflect.DeepEqual(got, want) {
		t.Errorf("results:\n got %+v\nwant %+v", got, want)
	}

	out := term.String()
	for _, s := range []string{"wanted 1, got 2", "FAIL\texample/a", "syntax error", "[build failed]", "not json"} {
		if !strings.Contains(out, s) {
			t.Errorf("terminal output lacks %q:\n%s", s, out)
		}
	}
	if strings.Contains(out, "noise from a passing test") {
		t.Errorf("terminal output shows a passing test's output:\n%s", out)
	}
}

func TestCollectorUnfinishedPackage(t *testing.T) {
	// The test binary was killed (timeout, crash): no final package event.
	c := newCollector(&bytes.Buffer{})
	in := `{"Action":"run","Package":"example/a","Test":"TestHang"}` + "\n"
	if err := c.read(strings.NewReader(in), &bytes.Buffer{}); err != nil {
		t.Fatal(err)
	}
	r := c.results()
	if r.Packages[0].Result != "fail" || !reflect.DeepEqual(r.FailedPackages, []string{"example/a"}) {
		t.Errorf("an unfinished package must count as failed: %+v", r)
	}
	if verdict(0, r) != "fail" {
		t.Error("verdict must be fail when a package did not finish, whatever the exit code")
	}
}

func TestVerdict(t *testing.T) {
	ok := Results{Passed: 3, FailedPackages: []string{}}
	for _, tc := range []struct {
		code int
		r    Results
		want string
	}{
		{0, ok, "pass"},
		{1, ok, "fail"}, // go test failed for a reason the stream doesn't show
		{0, Results{Failed: 1}, "fail"},
		{0, Results{FailedPackages: []string{"x"}}, "fail"},
	} {
		if got := verdict(tc.code, tc.r); got != tc.want {
			t.Errorf("verdict(%d, %+v) = %s, want %s", tc.code, tc.r, got, tc.want)
		}
	}
}

// TestRun runs the whole command on a throwaway module and checks the record.
func TestRun(t *testing.T) {
	if testing.Short() {
		t.Skip("runs go test in a temporary module")
	}
	mod := t.TempDir()
	write := func(name, body string) {
		if err := os.WriteFile(filepath.Join(mod, name), []byte(body), 0o644); err != nil {
			t.Fatal(err)
		}
	}
	write("go.mod", "module example\n\ngo 1.21\n")
	write("x_test.go", "package x\nimport \"testing\"\nfunc TestA(t *testing.T) {}\nfunc TestB(t *testing.T) { t.Fatal(\"boom\") }\n")
	t.Chdir(mod)
	t.Setenv("RCLGO_EXAMPLE", "1")
	t.Setenv("GOFLAGS", "-mod=mod")

	dir := filepath.Join(t.TempDir(), "rec")
	var stdout, stderr bytes.Buffer
	code := run([]string{"-dir", dir, "-count=1", "-shuffle=on", "."}, &stdout, &stderr)
	if code == 0 {
		t.Fatalf("exit code 0 for a failing test; stdout:\n%s\nstderr:\n%s", stdout.String(), stderr.String())
	}
	b, err := os.ReadFile(filepath.Join(dir, "run.json"))
	if err != nil {
		t.Fatal(err)
	}
	var rec Run
	if err := json.Unmarshal(b, &rec); err != nil {
		t.Fatal(err)
	}
	if rec.Verdict != "fail" || rec.ExitCode != code || rec.Results.Passed != 1 || rec.Results.Failed != 1 {
		t.Errorf("record: verdict %s, exit %d (want %d), passed %d, failed %d",
			rec.Verdict, rec.ExitCode, code, rec.Results.Passed, rec.Results.Failed)
	}
	if rec.Results.Packages[0].ShuffleSeed == "" {
		t.Error("shuffle seed not recorded")
	}
	if rec.Env["RCLGO_EXAMPLE"] != "1" || rec.Env["GOFLAGS"] != "-mod=mod" {
		t.Errorf("env not recorded: %v", rec.Env)
	}
	if rec.Toolchain.GoVersion == "" || rec.Machine.CPUs == 0 || rec.Started.IsZero() || rec.DurationS <= 0 {
		t.Errorf("run facts missing: %+v %+v", rec.Toolchain, rec.Machine)
	}
	if !strings.Contains(stdout.String(), "boom") || !strings.Contains(stdout.String(), "testrecord: fail") {
		t.Errorf("terminal output:\n%s", stdout.String())
	}

	// A second run into the same directory is refused.
	if code := run([]string{"-dir", dir, "."}, &stdout, &stderr); code != 2 {
		t.Errorf("reusing a record directory: exit %d, want 2", code)
	}
}

func TestParseArgs(t *testing.T) {
	for _, tc := range []struct {
		in       []string
		dir      string
		rest     []string
		wantFail bool
	}{
		{[]string{"-dir", "d", "-race", "./..."}, "d", []string{"-race", "./..."}, false},
		{[]string{"-dir=d", "--", "-run", "X"}, "d", []string{"-run", "X"}, false},
		{[]string{"-dir", "d"}, "d", []string{}, false},
		{[]string{"-race", "-dir", "d"}, "", nil, true},
		{nil, "", nil, true},
	} {
		dir, rest, err := parseArgs(tc.in)
		if (err != nil) != tc.wantFail || dir != tc.dir || (!tc.wantFail && len(rest)+len(tc.rest) > 0 && !reflect.DeepEqual(rest, tc.rest)) {
			t.Errorf("parseArgs(%q) = %q, %q, %v", tc.in, dir, rest, err)
		}
	}
}
