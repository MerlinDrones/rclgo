/*
This file is part of rclgo

Copyright © 2026 Merlin Drones

Licensed under the Apache License, Version 2.0 (the "License");
    http://www.apache.org/licenses/LICENSE-2.0
*/

// Command testrecord runs `go test -json` and leaves a record of the run in a
// directory: what ran, on what, and what came out.
//
//	go run ./tools/testrecord -dir <dir> [--] [go test flags and packages]
//
// The directory gets test.jsonl (the go test -json stream as it came),
// stderr.log, and run.json (rclgo commit, Go version, ROS distribution, RMW,
// flags, shuffle seeds, CPU count and load, duration, per-package results and
// the verdict). The terminal shows package results and the output of failed
// tests only. The exit code is go test's. The make test targets use it when
// RECORD=<dir> is set.
package main

import (
	"bytes"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"os"
	"os/exec"
	"path/filepath"
	"regexp"
	"runtime"
	"strings"
	"time"
)

// Run is the content of run.json. Bump SchemaVersion on incompatible changes.
type Run struct {
	SchemaVersion int               `json:"schema_version"`
	Started       time.Time         `json:"started"`
	Ended         time.Time         `json:"ended"`
	DurationS     float64           `json:"duration_s"`
	GoTestArgs    []string          `json:"go_test_args"`
	ExitCode      int               `json:"exit_code"`
	Verdict       string            `json:"verdict"`
	Source        Source            `json:"source"`
	Toolchain     Toolchain         `json:"toolchain"`
	ROS           ROS               `json:"ros"`
	Machine       Machine           `json:"machine"`
	Env           map[string]string `json:"env"`
	Results       Results           `json:"results"`
}

type Source struct {
	Commit   string `json:"commit"`
	Describe string `json:"describe"`
	Dirty    bool   `json:"dirty"`
}

type Toolchain struct {
	GoVersion string `json:"go_version"`
	GOOS      string `json:"goos"`
	GOARCH    string `json:"goarch"`
}

type ROS struct {
	Distro string `json:"distro"`
	// RMW_IMPLEMENTATION as set for the run; empty means the distribution's
	// default. This is what was asked for, not proof of what was loaded.
	RMWRequested string `json:"rmw_requested"`
	RMWVersion   string `json:"rmw_package_version,omitempty"`
}

type Machine struct {
	CPUs         int       `json:"cpus"`
	LoadAvgStart []float64 `json:"loadavg_start,omitempty"`
	LoadAvgEnd   []float64 `json:"loadavg_end,omitempty"`
}

// envKeys are recorded when set: they change what or how the tests run.
var envKeys = []string{
	"GOFLAGS", "GOMAXPROCS", "GODEBUG", "GOGC", "CGO_ENABLED",
	"ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY",
	"MALLOC_PERTURB_",
}

func main() {
	os.Exit(run(os.Args[1:], os.Stdout, os.Stderr))
}

func run(args []string, stdout, stderr io.Writer) int {
	dir, testArgs, err := parseArgs(args)
	if err != nil {
		fmt.Fprintln(stderr, "testrecord:", err)
		fmt.Fprintln(stderr, "usage: testrecord -dir <dir> [go test flags and packages]")
		return 2
	}
	if err := makeEmptyDir(dir); err != nil {
		fmt.Fprintln(stderr, "testrecord:", err)
		return 2
	}
	if len(testArgs) == 0 {
		testArgs = []string{"./..."}
	}

	rec := Run{
		SchemaVersion: 1,
		GoTestArgs:    testArgs,
		Source:        source(),
		Toolchain:     toolchain(),
		ROS:           ros(),
		Machine:       Machine{CPUs: runtime.NumCPU(), LoadAvgStart: loadAvg()},
		Env:           env(),
		Started:       time.Now().UTC(),
	}

	code, results, err := runTests(dir, testArgs, stdout, stderr)
	if err != nil {
		fmt.Fprintln(stderr, "testrecord:", err)
		if code == 0 {
			code = 1
		}
	}
	rec.Ended = time.Now().UTC()
	rec.DurationS = rec.Ended.Sub(rec.Started).Round(time.Millisecond).Seconds()
	rec.Machine.LoadAvgEnd = loadAvg()
	rec.ExitCode, rec.Results = code, results
	rec.Verdict = verdict(code, results)
	if err != nil {
		rec.Verdict = "fail"
	}

	b, _ := json.MarshalIndent(rec, "", "  ")
	if werr := os.WriteFile(filepath.Join(dir, "run.json"), append(b, '\n'), 0o644); werr != nil {
		fmt.Fprintln(stderr, "testrecord:", werr)
		return 1
	}
	fmt.Fprintf(stdout, "testrecord: %s: %d passed, %d failed, %d skipped; record in %s\n",
		rec.Verdict, results.Passed, results.Failed, results.Skipped, dir)
	return code
}

// parseArgs takes -dir (first, as "-dir x" or "-dir=x") and leaves every
// other argument, unparsed, for go test.
func parseArgs(args []string) (dir string, rest []string, err error) {
	switch {
	case len(args) >= 2 && (args[0] == "-dir" || args[0] == "--dir"):
		dir, rest = args[1], args[2:]
	case len(args) >= 1 && (strings.HasPrefix(args[0], "-dir=") || strings.HasPrefix(args[0], "--dir=")):
		_, dir, _ = strings.Cut(args[0], "=")
		rest = args[1:]
	}
	if dir == "" {
		return "", nil, errors.New("-dir <dir> must come first")
	}
	if len(rest) > 0 && rest[0] == "--" {
		rest = rest[1:]
	}
	return dir, rest, nil
}

func makeEmptyDir(dir string) error {
	if err := os.MkdirAll(dir, 0o755); err != nil {
		return err
	}
	entries, err := os.ReadDir(dir)
	if err != nil {
		return err
	}
	if len(entries) > 0 {
		return fmt.Errorf("%s is not empty; give a new directory for each run", dir)
	}
	return nil
}

// runTests runs go test -json and returns its exit code and the results.
func runTests(dir string, args []string, stdout, stderr io.Writer) (int, Results, error) {
	raw, err := os.Create(filepath.Join(dir, "test.jsonl"))
	if err != nil {
		return 1, Results{}, err
	}
	defer raw.Close()
	errLog, err := os.Create(filepath.Join(dir, "stderr.log"))
	if err != nil {
		return 1, Results{}, err
	}
	defer errLog.Close()

	cmd := exec.Command("go", append([]string{"test", "-json"}, args...)...)
	cmd.Stderr = io.MultiWriter(stderr, errLog)
	out, err := cmd.StdoutPipe()
	if err != nil {
		return 1, Results{}, err
	}
	if err := cmd.Start(); err != nil {
		return 1, Results{}, err
	}
	c := newCollector(stdout)
	readErr := c.read(out, raw)
	waitErr := cmd.Wait()
	code := 0
	var exitErr *exec.ExitError
	switch {
	case errors.As(waitErr, &exitErr):
		code = exitErr.ExitCode()
	case waitErr != nil:
		return 1, c.results(), waitErr
	}
	return code, c.results(), readErr
}

func output(name string, args ...string) string {
	b, err := exec.Command(name, args...).Output()
	if err != nil {
		return ""
	}
	return strings.TrimSpace(string(b))
}

func source() Source {
	return Source{
		Commit:   output("git", "rev-parse", "HEAD"),
		Describe: output("git", "describe", "--tags", "--always", "--dirty"),
		Dirty:    output("git", "status", "--porcelain", "--untracked-files=no") != "",
	}
}

func toolchain() Toolchain {
	f := strings.Fields(output("go", "env", "GOVERSION", "GOOS", "GOARCH"))
	for len(f) < 3 {
		f = append(f, "")
	}
	return Toolchain{GoVersion: f[0], GOOS: f[1], GOARCH: f[2]}
}

var versionRE = regexp.MustCompile(`<version>\s*([^<\s]+)\s*</version>`)

func ros() ROS {
	r := ROS{Distro: os.Getenv("ROS_DISTRO"), RMWRequested: os.Getenv("RMW_IMPLEMENTATION")}
	if r.RMWRequested != "" {
		r.RMWVersion = packageVersion(r.RMWRequested)
	}
	return r
}

// packageVersion reads a ROS package's version from its package.xml on the
// ament prefix path.
func packageVersion(pkg string) string {
	for _, prefix := range filepath.SplitList(os.Getenv("AMENT_PREFIX_PATH")) {
		b, err := os.ReadFile(filepath.Join(prefix, "share", pkg, "package.xml"))
		if err != nil {
			continue
		}
		if m := versionRE.FindSubmatch(b); m != nil {
			return string(m[1])
		}
	}
	return ""
}

func loadAvg() []float64 {
	b, err := os.ReadFile("/proc/loadavg")
	if err != nil {
		return nil
	}
	var l [3]float64
	if _, err := fmt.Sscan(string(bytes.TrimSpace(b)), &l[0], &l[1], &l[2]); err != nil {
		return nil
	}
	return l[:]
}

func env() map[string]string {
	m := map[string]string{}
	for _, kv := range os.Environ() {
		k, v, _ := strings.Cut(kv, "=")
		if strings.HasPrefix(k, "RCLGO_") {
			m[k] = v
		}
	}
	for _, k := range envKeys {
		if v, ok := os.LookupEnv(k); ok {
			m[k] = v
		}
	}
	return m // encoding/json writes map keys in sorted order
}
