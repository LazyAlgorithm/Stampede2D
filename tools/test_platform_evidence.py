#!/usr/bin/env python3
"""Checks that the matrix never counts weak, stale or failing evidence as a pass."""

import json
import tempfile
from pathlib import Path

import platform_evidence as pe

golden = pe.GOLDEN.read_text().splitlines()
hashes = golden + [f"joints {tick} 0x{tick:016X}" for tick in range(100, 601, 100)] + ["state bytes 123 0x123456789ABCDEF0"]
desktop_steps = [{"step": s, "exit": 0} for s in ("build", "golden-check", "run")]
base = {"target": "linux-x64", "method": "native", "problems": [], "replay_digest": "123",
	"hashes_sha256": pe.hash_digest(hashes), "date": "", "commit": "", "dirty_tree": False, "compiler": "", "host": {},
	"suites": dict.fromkeys(pe.SUITES, 0), "log": "", "steps": desktop_steps, "project_toml": pe.project_toml("linux-x64")}

with tempfile.TemporaryDirectory() as temp:
	temp = Path(temp)
	(temp / "work").mkdir()
	current = pe.stage(temp / "work")
	pe.RECORDS = temp / "records"
	pe.RECORDS.mkdir()

	def status(target, lines=hashes, **changes):
		reference = base | {"source_sha256": current}
		(pe.RECORDS / "linux-x64.json").write_text(json.dumps(reference))
		(pe.RECORDS / "linux-x64.txt").write_text("\n".join(hashes))
		record = reference | {"target": target, "project_toml": pe.project_toml(target),
			"hashes_sha256": pe.hash_digest(lines)} | changes
		(pe.RECORDS / f"{target}.json").write_text(json.dumps(record))
		(pe.RECORDS / f"{target}.txt").write_text("\n".join(lines))
		unmet, _ = pe.report(temp / "platforms.json")
		result = json.loads((temp / "platforms.json").read_text())["targets"][target]["status"]
		assert (target in unmet) == (result != "pass")
		(pe.RECORDS / f"{target}.json").unlink()
		return result

	assert status("windows-x64") == "pass"
	assert status("windows-x64", method="wine") == "insufficient"
	assert status("windows-x64", steps=desktop_steps[:1], lines=[], method="compile-only") == "insufficient"
	assert status("android-arm64", method="emulator-translation", steps=[*desktop_steps, {"step": "link", "exit": 0}]) == "insufficient"
	assert status("web-browser-threads", method="browser") == "fail"
	assert status("web-browser-threads", method="browser", host={"cross_origin_isolated": True, "shared_wasm_memory": False}) == "fail"
	assert status("web-browser-threads", method="browser", host={"cross_origin_isolated": True, "shared_wasm_memory": True}) == "pass"
	assert status("web-browser", method="browser", host={"shared_wasm_memory": True}) == "fail"
	assert status("web-browser", method="browser", host={"shared_wasm_memory": False}) == "pass"
	assert status("windows-x64", source_sha256="old") == "stale"
	assert status("windows-x64", steps=desktop_steps[:2] + [{"step": "run", "exit": 1}]) == "fail"
	assert status("windows-x64", lines=hashes[:-1] + ["state bytes 123 0x123456789ABCDEF1"]) == "fail"
	assert status("windows-x64", replay_digest="456") == "fail"
	assert status("windows-x64", hashes_sha256="bogus") == "fail"
	assert status("windows-x64", suites={}) == "fail"
	assert status("windows-x64", steps=[]) == "fail"
	assert status("linux-nothreads") == "pass"

assert pe.evaluate(base, hashes) == []
assert "golden hashes differ" in pe.evaluate(base, hashes[1:])
assert "missing or invalid joint or saved-state hashes" in pe.evaluate(base, golden)
assert "missing replay digest" in pe.evaluate(base | {"replay_digest": None}, hashes)
print("platform evidence: PASS")
