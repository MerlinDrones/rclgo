/*
This file is part of rclgo

Copyright © 2026 Merlin Drones

Licensed under the Apache License, Version 2.0 (the "License");
    http://www.apache.org/licenses/LICENSE-2.0
*/

package main

import (
	"bufio"
	"encoding/json"
	"fmt"
	"io"
	"regexp"
	"sort"
	"strings"
	"time"
)

// event is one line of `go test -json` output (cmd/test2json).
type event struct {
	Time    time.Time `json:"Time"`
	Action  string    `json:"Action"`
	Package string    `json:"Package"`
	Test    string    `json:"Test"`
	Elapsed float64   `json:"Elapsed"`
	Output  string    `json:"Output"`
	// Set on build-output and build-fail events (Go 1.24+), which have no Package.
	ImportPath string `json:"ImportPath"`
}

// PackageResult is the outcome of one package's test binary.
type PackageResult struct {
	Package     string  `json:"package"`
	Result      string  `json:"result"` // pass, fail or skip (no test files)
	ElapsedS    float64 `json:"elapsed_s"`
	ShuffleSeed string  `json:"shuffle_seed,omitempty"`
	Passed      int     `json:"passed"`
	Failed      int     `json:"failed"`
	Skipped     int     `json:"skipped"`
}

// Results summarises a test stream.
type Results struct {
	Packages    []PackageResult `json:"packages"`
	Passed      int             `json:"tests_passed"`
	Failed      int             `json:"tests_failed"`
	Skipped     int             `json:"tests_skipped"`
	FailedTests []string        `json:"failed_tests"`
	// Packages that failed without a failing test: build errors, panics
	// outside a test, a timeout, a crash of the test binary.
	FailedPackages []string `json:"failed_packages_without_failed_test"`
}

var shuffleRE = regexp.MustCompile(`-test\.shuffle (\d+)`)

// collector reads the event stream, copies it to raw, writes a readable
// summary to term (package results and the output of failed tests only) and
// keeps the results.
type collector struct {
	term     io.Writer
	pkgs     map[string]*PackageResult
	order    []string
	failed   []string
	buffered map[string][]string // test output held until the test ends
}

func newCollector(term io.Writer) *collector {
	return &collector{term: term, pkgs: map[string]*PackageResult{}, buffered: map[string][]string{}}
}

func (c *collector) pkg(name string) *PackageResult {
	p, ok := c.pkgs[name]
	if !ok {
		p = &PackageResult{Package: name}
		c.pkgs[name] = p
		c.order = append(c.order, name)
	}
	return p
}

// read processes the stream until EOF. Lines that are not JSON events (go
// build errors are printed as plain text) are copied to raw and shown.
func (c *collector) read(in io.Reader, raw io.Writer) error {
	sc := bufio.NewScanner(in)
	sc.Buffer(make([]byte, 0, 1<<20), 64<<20)
	for sc.Scan() {
		line := sc.Bytes()
		if _, err := raw.Write(append(line, '\n')); err != nil {
			return err
		}
		var e event
		if len(line) == 0 || line[0] != '{' || json.Unmarshal(line, &e) != nil {
			fmt.Fprintln(c.term, string(line))
			continue
		}
		c.add(e)
	}
	return sc.Err()
}

func (c *collector) add(e event) {
	if e.Package == "" {
		if e.Action == "output" || e.Action == "build-output" {
			fmt.Fprint(c.term, e.Output) // compiler errors
		}
		return
	}
	p := c.pkg(e.Package)
	if m := shuffleRE.FindStringSubmatch(e.Output); m != nil && p.ShuffleSeed == "" {
		p.ShuffleSeed = m[1]
	}
	if e.Test == "" {
		switch e.Action {
		case "output":
			fmt.Fprint(c.term, e.Output) // "ok  pkg 1.2s", "FAIL pkg", panics, build errors
		case "pass", "fail", "skip":
			p.Result, p.ElapsedS = e.Action, e.Elapsed
		}
		return
	}
	key := e.Package + " " + e.Test
	switch e.Action {
	case "output":
		c.buffered[key] = append(c.buffered[key], e.Output)
	case "pass", "skip":
		delete(c.buffered, key)
		if !strings.Contains(e.Test, "/") { // count top-level tests only
			if e.Action == "pass" {
				p.Passed++
			} else {
				p.Skipped++
			}
		}
	case "fail":
		for _, o := range c.buffered[key] {
			fmt.Fprint(c.term, o)
		}
		delete(c.buffered, key)
		if !strings.Contains(e.Test, "/") {
			p.Failed++
			c.failed = append(c.failed, key)
		}
	}
}

func (c *collector) results() Results {
	r := Results{FailedTests: append([]string{}, c.failed...), FailedPackages: []string{}}
	names := append([]string{}, c.order...)
	sort.Strings(names)
	for _, n := range names {
		p := *c.pkgs[n]
		if p.Result == "" {
			p.Result = "fail" // the stream ended before the package did
		}
		r.Packages = append(r.Packages, p)
		r.Passed += p.Passed
		r.Failed += p.Failed
		r.Skipped += p.Skipped
		if p.Result == "fail" && p.Failed == 0 {
			r.FailedPackages = append(r.FailedPackages, n)
		}
	}
	sort.Strings(r.FailedTests)
	return r
}

// verdict is pass only when go test succeeded and nothing failed.
func verdict(exitCode int, r Results) string {
	if exitCode == 0 && r.Failed == 0 && len(r.FailedPackages) == 0 {
		return "pass"
	}
	return "fail"
}
