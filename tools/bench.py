#!/usr/bin/env python3
"""Run both benchmark sides and write docs/benchmarks.md.

Build Release first (BeefBuild -config=Release). Raw logs go to --logs.
--report-only re-renders from existing logs.
"""
import argparse, hashlib, os, platform, re, statistics, subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TALLOW = Path(os.environ.get("TALLOW", Path.home() / "GitWorktrees/tallow-dev"))
SCENES = ["pyramid-1000", "circles-5000", "ragdolls-128", "tiles-100k", "queries", "characters-100", "rollback", "ccd-wall"]
LABELS = {
	"pyramid-1000": "active pile; same scene, different solver",
	"circles-5000": "active pile; same scene, different solver",
	"ragdolls-128": "joints; different solver and CCD, compare anchor gaps",
	"tiles-100k": "static tiles; Rapier uses parentless colliders",
	"queries": "matched queries and outputs",
	"characters-100": "Stampede only",
	"rollback": "Stampede only",
	"ccd-wall": "same shots and 15 mm bound; different CCD method",
}


def parse(path):
	runs, header, last, stages = {}, [], None, {}
	for line in path.read_text().splitlines():
		f = line.split()
		if f[0] == "stages":
			stages[(f[1], f[2])] = {k: int(v) / 1000 for k, v in (x.split("=") for x in f[3:])}
		elif f[0] in ("sample", "audit"):
			run = runs.setdefault((f[1], f[2]), {"times": [], "medians": [], "build": [], "state": set()})
			if f[0] == "sample":
				run["build"].append(float(f[4]))
				run["state"].add(tuple(f[5:8]))
				last = run
			else:
				run["alloc"] = (int(f[3]), int(f[4]))
				run["bytes"] = f[5:7]
				run["state"].add(tuple(f[7:10]))
				run["check"], run["gap"] = float(f[7]), float(f[8])
		elif f[0] == "times":
			times = [float(x) for x in f[1:]]
			assert len(times) == 240, path
			last["times"] += times
			last["medians"].append(statistics.median(times))
		else:
			header.append(line)
	for key, run in runs.items():
		assert len(run["medians"]) == 5 and "alloc" in run, f"{path}: incomplete {key}"
		# Repeats must do identical work.
		assert len(run["state"]) == 1, f"{path}: repeats diverged {key}: {run['state']}"
	return header, runs, stages


def percentile(values, p):
	ordered = sorted(values)
	return ordered[min(len(ordered) - 1, int(p * len(ordered)))]


def stats(run):
	t, m = run["times"], run["medians"]
	return (f"{statistics.median(t) / 1000:.3f} | {percentile(t, 0.95) / 1000:.3f} | {percentile(t, 0.99) / 1000:.3f} | "
		f"{max(t) / 1000:.3f} | {min(m) / 1000:.3f}–{max(m) / 1000:.3f} | {statistics.median(run['build']) / 1000:.2f} | "
		f"{run['alloc'][0]} / {run['alloc'][1]}")


def sha(paths):
	digest = hashlib.sha256()
	for path in sorted(paths):
		digest.update(path.name.encode() + b"\0" + path.read_bytes())
	return digest.hexdigest()


def out(*command):
	return subprocess.run(command, cwd=ROOT, check=True, capture_output=True, text=True).stdout.strip()


def pins():
	cpu = next(l.split(":", 1)[1].strip() for l in open("/proc/cpuinfo") if l.startswith("model name"))
	governor = Path("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor")
	archive = TALLOW / "third_party/rapier2d/prebuilt/linux-x86_64/librapier2d_ffi.a"
	provider = TALLOW / "third_party/rapier2d"
	commit = re.search(r"commit\s+([0-9a-f]{40})", (TALLOW / "third_party/rapier/VERSION").read_text()).group(1)
	patches = [p for p in (TALLOW / "third_party/rapier/bindings-changes", provider / "provider-changes") for p in p.rglob("*") if p.is_file()]
	return [
		f"- CPU: {cpu}, {os.cpu_count()} logical, no affinity pinning, governor {governor.read_text().strip() if governor.exists() else 'unknown'}",
		f"- Kernel: {platform.release()}",
		f"- Source: HEAD `{out('git', 'rev-parse', 'HEAD')}` plus working tree; src sha256 `{sha(ROOT.glob('src/**/*.bf'))}`",
		f"- Harness sha256: `{sha([ROOT / 'Example/src/Benchmarks.bf', ROOT / 'tools/bench_rapier.cpp'])}`",
		f"- Beef: {out('BeefBuild', '-version')}, Release; Example binary sha256 `{sha([ROOT / 'build/Release_Linux64/Example/Example'])}`",
		f"- Rapier side: {out('g++', '--version').splitlines()[0]}, -O3; Tallow `{out('git', '-C', str(TALLOW), 'rev-parse', 'HEAD')}`",
		f"- Rapier pin: commit `{commit}`; 2D Cargo.lock sha256 `{sha([provider / 'Cargo.lock'])}`; patches sha256 `{sha(patches)}`",
		f"- Rapier archive sha256 `{sha([archive])}`",
	]


def report(logs):
	sh, s, stages = parse(logs / "stampede.log")
	rh, r, _ = parse(logs / "rapier.log")
	lines = ["# Benchmarks", "", "Written by `tools/bench.py` (Release); do not edit by hand.", ""]
	lines += (logs / "pins.txt").read_text().splitlines() + [f"- {h}" for h in sh + rh]
	lines += ["",
		"60 warm-up frames, 240 timed frames, 5 repeats; one further run counts heap calls and is not timed. dt 1/60, sleeping off.",
		"median/p95/p99/max pool all 1200 frames, in ms. repeats is the range of per-repeat medians. build is median construction ms.",
		"allocs is malloc+calloc+realloc calls during construction / during the 240 stepped frames; step time excludes construction.",
		"w = Stampede pool workers besides the caller. Stampede runs its default 8 velocity + 3 position iterations, scalar.",
		"Rapier is serial, 4 SIMD lanes, enhanced determinism. default-solver is its own 4 solver iterations; one-substep copies",
		"Stampede's iteration counts (1 / 8 PGS / 3 stabilization). Neither is equivalent solver work: the algorithms differ.",
		"A time ratio is throughput on the same scene, not proof of equal accuracy. rollback is one snapshot save + restore.",
		"check: lowest dynamic body or character y (m); queries: hits per 1200-query batch; ccd-wall: contact position error (m).",
		"gap: largest ragdoll joint anchor separation at the last frame (m).", "",
		"| scene | engine, config | median | p95 | p99 | max | repeats | build | allocs | check | gap |",
		"|---|---|---|---|---|---|---|---|---|---|---|"]
	for scene in SCENES:
		for engine, runs in (("stampede w", s), ("rapier ", r)):
			for (name, config), run in runs.items():
				if name == scene:
					lines.append(f"| {scene} | {engine}{config} | {stats(run)} | {run['check']:.3f} | {run['gap']:.3f} |")
	lines += ["", "| scene | comparability | w0 / Rapier default | w0 / Rapier one-substep | Stampede MiB before / after steps |", "|---|---|---|---|---|"]
	for scene in SCENES:
		mine = statistics.median(s[(scene, "0")]["times"])
		ratios = [f"{mine / statistics.median(r[(scene, p)]['times']):.2f}" if (scene, p) in r else "-" for p in ("default-solver", "one-substep")]
		before, after = (int(b) / 1048576 for b in s[(scene, "0")]["bytes"])
		lines.append(f"| {scene} | {LABELS[scene]} | {ratios[0]} | {ratios[1]} | {before:.2f} / {after:.2f} |")
		# Worker count must not change results.
		states = {frozenset(run["state"]) for (name, _), run in s.items() if name == scene}
		assert len(states) == 1, f"worker results differ: {scene}"
	lines += ["", "Stampede w0 mean stage ms per stepped frame (separate profiled run; stages under 2% of the step omitted):", ""]
	for (scene, workers), row in stages.items():
		if workers == "0":
			total = sum(row.values())
			parts = ", ".join(f"{k} {v:.3f}" for k, v in sorted(row.items(), key=lambda kv: -kv[1]) if v >= 0.02 * total)
			lines.append(f"- {scene} (total {total:.3f}): {parts}")
	(ROOT / "docs/benchmarks.md").write_text("\n".join(lines) + "\n")


def main():
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument("--logs", type=Path, default=ROOT / "build/bench")
	parser.add_argument("--report-only", action="store_true")
	args = parser.parse_args()
	logs = args.logs.resolve()
	if not args.report_only:
		logs.mkdir(parents=True, exist_ok=True)
		(logs / "pins.txt").write_text("\n".join(pins() + [f"- Load average before run: {os.getloadavg()[0]:.2f}"]) + "\n")
		with open(logs / "stampede.log", "w") as log:
			subprocess.run([ROOT / "build/Release_Linux64/Example/Example", "--bench"], cwd=ROOT, check=True, stdout=log)
		subprocess.run(["tools/bench_rapier.sh"], cwd=ROOT, check=True, stdout=subprocess.DEVNULL)
		(logs / "rapier.log").write_bytes((ROOT / "build/bench_rapier.txt").read_bytes())
	report(logs)


if __name__ == "__main__":
	main()
