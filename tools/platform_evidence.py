#!/usr/bin/env python3
"""Per-target build, run and evidence record for the determinism matrix.

  python3 tools/platform_evidence.py [TARGET...] [--logs DIR] [--matrix FILE]
  python3 tools/platform_evidence.py --report [--matrix FILE]   (no builds)

Each target builds tools/golden/Program.bf with Release, runs it, and writes
<target>.json (+ .txt hashes) to --records DIR. The matrix file judges every
record against POLICY. Exit 1: a requested target failed. Exit 2 (with --report
or --require-all): a required target lacks qualifying evidence.

Needs: BeefBuild (BEEFBUILD). Other targets:
  windows-x64      on Windows, or wine with a Windows Beef (WIN_BEEF, WINEPREFIX)
  linux-arm64      on that host, or LINUX_ARM64_SSH, LINUX_ARM64_BEEFBUILD, LINUX_ARM64_PLATFORM
  macos-x64/arm64  on that Mac, or MACOS_X64_SSH / MACOS_ARM64_SSH ("-p 22 user@host")
                   with MACOS_X64_BEEFBUILD / MACOS_ARM64_BEEFBUILD
  android-*        adb device or emulator (ANDROID_SERIAL), NDK, ANDROID_RT
  web-*            the Emscripten configured in Beef; node (NODE) or a Chromium (BROWSER)
"""

import argparse
import datetime
import hashlib
import http.server
import json
import os
import platform
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RECORDS = ROOT / "Example/golden/matrix"
GOLDEN = ROOT / "Example/golden/linux-x64.txt"

# Support policy: the execution method each target needs. Do not drop a required
# target because it is inconvenient to run.
POLICY = {
	"linux-x64": ("required", "native"),
	"linux-nothreads": ("required", "native"),
	"windows-x64": ("required", "native"),
	"linux-arm64": ("required", "native"),
	"macos-x64": ("required", "native"),
	"macos-arm64": ("required", "native"),
	"android-arm64": ("required", "real-hardware"),
	"web-browser": ("required", "browser"),
	"web-browser-threads": ("required", "browser"),
	"web-node": ("informational", "node"),
	"android-x64": ("informational", "emulator"),
}
NOT_DECLARED = ["ios", "windows-arm64"]

RUNNER_SOURCES = ["DeterminismTests", "PortabilityTests", "HostingTests", "MTParityTests", "ContinuousTests",
	"SolverFixtureTests", "CheckpointTests", "BaselineTests", "CharacterTests", "DiagnosticsTests", "Benchmarks",
	"ExtensionCertificationTests"]
SUITES = ["portability", "hosting", "mt-parity", "ccd", "solver-fixtures", "checkpoint"]
NO_THREADS = {"linux-nothreads", "web-node", "web-browser"}
HASH_LINE = re.compile(r"^((?:extensions )?\d+ 0x[0-9A-F]{16}|joints \d+ 0x[0-9A-F]{16}|state bytes \d+ 0x[0-9A-F]{16})$")
REPLAY_LINE = re.compile(r"^checkpoint: \d+ bytes, \d+ pending, replay digest (\d+)$")
SUITE_LINE = re.compile(r"^suite (\S+) exit (-?\d+)$")


class Unavailable(Exception):
	pass


def stage(work):
	"""Copies a raylib-free workspace into work and returns its source hash."""
	shutil.copytree(ROOT / "src", work / "src")
	shutil.copy(ROOT / "BeefProj.toml", work)
	shutil.copy(GOLDEN, work / "Example.golden")
	(work / "Golden/src").mkdir(parents=True)
	shutil.copy(ROOT / "tools/golden/Program.bf", work / "Golden/src")
	for name in RUNNER_SOURCES:
		shutil.copy(ROOT / f"Example/src/{name}.bf", work / "Golden/src")
	(work / "BeefSpace.toml").write_text('FileVersion = 1\n[Workspace]\nStartupProject = "Golden"\n'
		'[Projects]\nStampede2D = {Path = "."}\nGolden = {Path = "Golden"}\n')
	digest = hashlib.sha256()
	for path in sorted(p for p in work.rglob("*") if p.is_file()):
		digest.update(path.relative_to(work).as_posix().encode() + b"\0")
		digest.update(path.read_bytes().replace(b"\r\n", b"\n") + b"\0")
	for target in POLICY:
		digest.update(target.encode() + b"\0" + project_toml(target).encode() + b"\0")
	return digest.hexdigest()


def project_toml(target):
	text = ('FileVersion = 1\n[Project]\nName = "Golden"\nStartupObject = "Example.Program"\n'
		'[Dependencies]\ncorlib = "*"\nStampede2D = "*"\n[Configs.Release.Linux64]\nCLibType = "Dynamic"\n')
	if target.startswith("web-"):
		flags = "$(LinkFlags) -s ALLOW_MEMORY_GROWTH=1 -s EXIT_RUNTIME=1"
		if target == "web-browser-threads":
			# The pool covers the 256-worker clamp test: the blocked main thread cannot start more.
			flags += " -s PTHREAD_POOL_SIZE=300"
		text += f'[Configs.Release.wasm32]\nOtherLinkFlags = "{flags}"\n'
		if target == "web-browser-threads":
			text += "[Platform.Wasm]\nEnableThreads = true\n"
	return text


class Run:
	"""One target's steps, with every command and exit code kept for the record."""

	def __init__(self, target, work, log, compile_only):
		self.target, self.work, self.log = target, work, log
		self.compile_only = compile_only
		self.steps = []
		self.output = ""

	def clean(self, text):
		return str(text).replace(str(self.work), "<work>").replace(str(Path.home()), "~")

	def step(self, name, command, cwd=None, env=None, stdin=None, timeout=1800):
		try:
			done = subprocess.run(command, cwd=cwd, env=env, stdin=stdin, timeout=timeout, capture_output=True)
			code, out = done.returncode, (done.stdout + done.stderr).decode(errors="replace")
			if name == "run":
				self.output = done.stdout.decode(errors="replace").replace("\r", "")
		except subprocess.TimeoutExpired as error:
			code, out = 124, (error.stdout or b"").decode(errors="replace") + "\ntimeout"
		except OSError as error:
			code, out = 126, str(error)
		details = shlex.join(map(str, command))
		if cwd is not None:
			details = f"cd {shlex.quote(str(cwd))} && {details}"
		if stdin is not None:
			details += f" < {shlex.quote(stdin.name)}"
		return self.note(name, details, code, out)

	def note(self, name, command, code, out):
		out = out.replace("\r", "")
		self.steps.append({"step": name, "command": self.clean(command), "exit": code})
		with open(self.log, "a") as f:
			f.write(f"== {name} (exit {code}): {self.clean(command)}\n")
			# Bounded: keep the ends of very long output.
			f.write(self.clean(out if len(out) < 200000 else out[:100000] + "\n[...]\n" + out[-100000:]) + "\n")
		return code, out


def command_output(command):
	try:
		return subprocess.run(command, capture_output=True, timeout=60).stdout.decode(errors="replace").strip()
	except (OSError, subprocess.TimeoutExpired):
		return ""


def local_host():
	cpu = platform.processor()
	virtual = "unknown"
	if sys.platform == "linux":
		match = re.search(r"model name\s*:\s*(.*)", Path("/proc/cpuinfo").read_text())
		cpu = match[1] if match else cpu
		virtual = command_output(["systemd-detect-virt"]) or "unknown"
	elif sys.platform == "darwin":
		cpu = command_output(["sysctl", "-n", "machdep.cpu.brand_string"])
		hidden = command_output(["sysctl", "-n", "kern.hv_vmm_present"])
		translated = command_output(["sysctl", "-n", "sysctl.proc_translated"])
		virtual = "translated" if translated == "1" else {"0": "none", "1": "vm"}.get(hidden, "unknown")
	elif sys.platform == "win32":
		model = command_output(["powershell", "-NoProfile", "-Command", "(Get-CimInstance Win32_ComputerSystem).Model"])
		virtual = ("vm" if re.search("virtual|vmware|kvm|qemu", model, re.I) else "none") if model else "unknown"
	return {"os": f"{platform.system()} {platform.release()}", "arch": platform.machine(), "cpu": cpu,
		"logical_cpus": os.cpu_count(), "virtualization": virtual}


def host_method(host, arch):
	if host["arch"].lower() not in arch:
		return "translation-or-wrong-arch"
	virt = host["virtualization"]
	if virt == "none":
		return "native"
	if virt in ("container-other", "docker", "podman", "lxc", "wsl", "systemd-nspawn"):
		return "container"
	return "vm-or-unknown"


def beefbuild():
	found = os.environ.get("BEEFBUILD") or shutil.which("BeefBuild")
	if not found:
		raise Unavailable("BeefBuild not found; set BEEFBUILD")
	return found


def build_args(workspace, plat, target):
	args = [f"-workspace={workspace}", "-config=Release", f"-platform={plat}", "-verbosity=quiet"]
	if target in NO_THREADS:
		args.append("-define=STAMPEDE_NO_THREADS")
	return args


ARM64 = ("aarch64", "arm64")
X64 = ("x86_64", "amd64")


def run_desktop(run, plat, arch, ssh_prefix):
	"""Linux, macOS and Windows: on this host when it matches, else over ssh (or wine)."""
	target, work = run.target, run.work
	system = {"linux": "linux", "macos": "darwin", "windows": "win32"}[target.split("-")[0]]
	exe = f"build/Release_{plat}/Golden/Golden"
	if sys.platform == system and platform.machine().lower() in arch:
		compiler = beefbuild()
		exe = work / (exe + (".exe" if system == "win32" else ""))
		run.compiler = command_output([compiler, "-version"])
		if run.step("build", [compiler, *build_args(work, plat, target)])[0] == 0 and not run.compile_only:
			run.step("golden-check", [exe, work / "Example.golden"])
			run.step("run", [exe])
		host = local_host()
		return "compile-only" if run.compile_only else host_method(host, arch), host

	if system == "win32":
		win_beef = os.environ.get("WIN_BEEF", str(Path.home() / ".local/share/tallow-win/beef/bin/BeefBuild.exe"))
		if not shutil.which("wine") or not Path(win_beef).exists():
			raise Unavailable("needs Windows, or wine with a Windows Beef in WIN_BEEF")
		env = dict(os.environ, WINEDEBUG="-all")
		env.setdefault("WINEPREFIX", str(Path.home() / ".local/share/tallow-win/wine"))
		windows = lambda path: "Z:" + str(path).replace("/", "\\")
		run.compiler = run.step("compiler", ["wine", win_beef, "-version"], env=env)[1].strip()
		binary = work / (exe + ".exe")
		if run.step("build", ["wine", win_beef, *build_args(windows(work), plat, target)], env=env)[0] == 0 and not run.compile_only:
			run.step("golden-check", ["wine", binary, windows(work / "Example.golden")], env=env)
			run.step("run", ["wine", binary], env=env)
		return "compile-only" if run.compile_only else "wine", dict(local_host(), runtime=command_output(["wine", "--version"]))

	ssh = os.environ.get(ssh_prefix + "_SSH")
	remote_beef = os.environ.get(ssh_prefix + "_BEEFBUILD")
	if not ssh or not remote_beef:
		raise Unavailable(f"needs a {target} host: run there, or set {ssh_prefix}_SSH and {ssh_prefix}_BEEFBUILD")
	ssh = ["ssh", "-o", "BatchMode=yes", *shlex.split(ssh)]
	code, output = run.step("remote-workspace", [*ssh, "mktemp -d /tmp/stampede-evidence.XXXXXXXX"])
	remote = output.strip()
	if code != 0 or not re.fullmatch(r"/tmp/stampede-evidence\.[a-zA-Z0-9]+", remote):
		raise Unavailable("could not create an isolated workspace over ssh")
	archive = work.parent / "work.tar"
	shutil.make_archive(str(archive.with_suffix("")), "tar", work)
	with open(archive, "rb") as f:
		sent, _ = run.step("copy-source", [*ssh, f"tar -C {remote} -xf -"], stdin=f)
	if sent != 0:
		raise Unavailable("could not copy the sources over ssh")
	probe = run.step("host-probe", [*ssh, "uname -sr; uname -m; "
		"sysctl -n machdep.cpu.brand_string 2>/dev/null || grep -m1 -E 'model name|Hardware' /proc/cpuinfo || echo unknown; "
		"getconf _NPROCESSORS_ONLN; "
		"if [ \"$(uname)\" = Darwin ]; then "
		"if [ \"$(sysctl -in sysctl.proc_translated)\" = 1 ]; then echo translated; "
		"else case $(sysctl -in kern.hv_vmm_present) in 0) echo none;; 1) echo vm;; *) echo unknown;; esac; fi; "
		"else systemd-detect-virt || true; fi"])[1].split("\n")
	probe += ["unknown"] * 5
	host = {"os": probe[0], "arch": probe[1], "cpu": probe[2], "logical_cpus": probe[3], "virtualization": probe[4]}
	remote_beef = shlex.quote(remote_beef)
	run.compiler = command_output([*ssh, f"{remote_beef} -version"])
	cd = f"cd {remote} && "
	args = shlex.join(build_args(".", plat, target))
	if run.step("build", [*ssh, f"{cd}{remote_beef} {args}"])[0] == 0 and not run.compile_only:
		run.step("golden-check", [*ssh, f"{cd}{exe} Example.golden"])
		run.step("run", [*ssh, cd + exe])
	method = host_method(host, arch) if host["os"].startswith({"linux": "Linux ", "darwin": "Darwin "}[system]) else "wrong-os"
	return "compile-only" if run.compile_only else method, host


def run_android(run, abi, triple):
	sdk = Path(os.environ.get("ANDROID_HOME", Path.home() / "Android/Sdk"))
	adb = str(sdk / "platform-tools/adb")
	rt = os.environ.get("ANDROID_RT")
	compilers = sorted(sdk.glob(f"ndk/*/toolchains/llvm/prebuilt/*/bin/{triple}29-clang++"),
		key=lambda p: [int(n) for n in re.findall(r"\d+", str(p.relative_to(sdk)).split(os.sep)[1])])
	if not rt or not compilers:
		raise Unavailable("needs an NDK and ANDROID_RT (beefrt-<abi>, ffi-<abi>)")
	method, host = "compile-only", local_host()
	if not run.compile_only:
		state = run.step("device-state", [adb, "get-state"])[1].strip()
		if state != "device":
			raise Unavailable("no single adb device; connect one or set ANDROID_SERIAL")
		prop = lambda name: command_output([adb, "shell", "getprop", name])
		abis = prop("ro.product.cpu.abilist").split(",")
		if abi not in abis:
			raise Unavailable(f"device does not run {abi} (has {abis})")
		hardware, model = prop("ro.hardware"), prop("ro.product.model")
		identity = " ".join([hardware, model, prop("ro.product.manufacturer"), prop("ro.build.fingerprint")])
		emulator = (prop("ro.kernel.qemu") == "1" or prop("ro.boot.qemu") == "1"
			or re.search(r"ranchu|goldfish|cuttlefish|sdk_gphone|vbox|genymotion", identity, re.I))
		method = "emulator" if emulator else "real-hardware" if hardware and model else "unknown-device"
		if prop("ro.product.cpu.abi") != abi:
			method = "emulator-translation" if emulator else "translation"
		host = {"os": f"Android {prop('ro.build.version.release')} (API {prop('ro.build.version.sdk')})", "arch": abis[0],
			"cpu": f"{model} {hardware}", "virtualization": "emulator" if emulator else "unknown" if method == "unknown-device" else "none"}

	work, plat = run.work, triple
	compiler = beefbuild()
	run.compiler = command_output([compiler, "-version"]) + "; " + command_output([str(compilers[-1]), "--version"]).split("\n")[0]
	if run.step("build", [compiler, *build_args(work, plat, run.target)])[0] != 0:
		return method, host
	objects = (work / f"build/Release_{plat}/Golden/ObjectArgs.txt").read_text().split()
	(work / "objects.rsp").write_text("".join(f'"{o}"\n' for o in objects))
	(work / "main.c").write_text("extern int BeefMain(int, char**); int main(int c, char** v) { return BeefMain(c, v); }\n")
	binary = work / f"golden-{abi}"
	if run.step("link", [compilers[-1], "-o", binary, "-x", "c", work / "main.c", "-x", "none", f"@{work / 'objects.rsp'}",
			"-Wl,--start-group", f"{rt}/beefrt-{abi}/Release/bin/libBeefRT.a", f"{rt}/ffi-{abi}/.libs/libffi.a",
			"-Wl,--end-group", "-static-libstdc++", "-llog", "-lm", "-ldl"])[0] != 0:
		return method, host
	if run.compile_only:
		return method, host
	tmp = f"/data/local/tmp/{work.parent.name}"
	if run.step("device-workspace", [adb, "shell", "mkdir", tmp])[0] != 0:
		return method, host
	if run.step("push", [adb, "push", binary, work / "Example.golden", tmp + "/"])[0] != 0:
		return method, host
	run.step("golden-check", [adb, "shell", f"cd {tmp} && ./{binary.name} Example.golden"])
	run.step("run", [adb, "shell", f"cd {tmp} && ./{binary.name}"])
	return method, host


PAGE = """<!doctype html><meta charset="utf-8"><script>
const lines = []; let sent = false;
function send(exit) {
	if (sent) return; sent = true;
	const heap = typeof HEAPU8 === "undefined" ? Module.HEAPU8 : HEAPU8;
	fetch("/result", {method: "POST", body: JSON.stringify({exit, lines, userAgent: navigator.userAgent,
		crossOriginIsolated, sharedWasmMemory: heap ? Object.prototype.toString.call(heap.buffer) === "[object SharedArrayBuffer]" : null,
		hardwareConcurrency: navigator.hardwareConcurrency})});
}
var Module = {print: t => lines.push(t), printErr: t => lines.push(t), onExit: send,
	onAbort: why => { lines.push("abort " + why); send(134); }};
onerror = message => { lines.push("error " + message); send(1); };
</script><script src="Golden"></script>
"""


def browser_command():
	if os.environ.get("BROWSER"):
		return shlex.split(os.environ["BROWSER"])
	for name in ("chromium", "chromium-browser", "google-chrome"):
		if shutil.which(name):
			return [name]
	if command_output(["flatpak", "info", "com.google.Chrome"]):
		return ["flatpak", "run", "com.google.Chrome"]
	raise Unavailable("no Chromium browser; set BROWSER")


def run_in_browser(directory, isolated, browser, profile, timeout=900):
	result = {}
	received = threading.Event()

	class Handler(http.server.SimpleHTTPRequestHandler):
		extensions_map = dict(http.server.SimpleHTTPRequestHandler.extensions_map,
			**{"": "text/javascript", ".wasm": "application/wasm"})

		def __init__(self, *args):
			super().__init__(*args, directory=str(directory))

		def end_headers(self):
			if isolated:
				self.send_header("Cross-Origin-Opener-Policy", "same-origin")
				self.send_header("Cross-Origin-Embedder-Policy", "require-corp")
			super().end_headers()

		def do_POST(self):
			result.update(json.loads(self.rfile.read(int(self.headers["Content-Length"]))))
			self.send_response(204)
			self.end_headers()
			received.set()

		def log_message(self, *args):
			pass

	(directory / "index.html").write_text(PAGE)
	server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
	threading.Thread(target=server.serve_forever, daemon=True).start()
	command = [*browser, "--headless=new", "--no-first-run", f"--user-data-dir={profile}",
		f"http://127.0.0.1:{server.server_port}/index.html"]
	process = None
	try:
		process = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
		deadline = time.monotonic() + timeout
		while not received.wait(0.25) and process.poll() is None and time.monotonic() < deadline:
			pass
		if not received.is_set() and process.poll() is not None:
			result.update(exit=process.returncode or 1, lines=["browser exited before posting results"])
	finally:
		if process is not None:
			try:
				if os.name == "posix":
					os.killpg(process.pid, signal.SIGKILL)
				else:
					process.kill()
			except ProcessLookupError:
				pass
			process.wait()
		server.shutdown()
		server.server_close()
	return command, result


def run_web(run):
	work, target = run.work, run.target
	compiler = beefbuild()
	run.compiler = command_output([compiler, "-version"])
	node = os.environ.get("NODE", "node")
	browser = None
	if not run.compile_only and target == "web-node":
		if not shutil.which(node):
			raise Unavailable("node not found; set NODE")
	elif not run.compile_only:
		browser = browser_command()
	built = run.step("build", [compiler, *build_args(work, "wasm32", target)])[0] == 0
	if run.compile_only:
		return "compile-only", local_host()
	directory = work / "build/Release_wasm32/Golden"
	# The JS loader is named Golden.js or just Golden, by Beef version and settings.
	if (directory / "Golden.js").exists():
		(directory / "Golden.js").rename(directory / "Golden")
	host = local_host()
	if target == "web-node":
		host["runtime"] = "node " + command_output([node, "--version"])
		if built:
			run.step("run", [node, "./Golden"], cwd=directory)
		return "node", host
	if built:
		try:
			command, result = run_in_browser(directory, target == "web-browser-threads", browser, work.parent / "profile")
		except OSError as error:
			run.note("browser-setup", f"serve wasm at 127.0.0.1 and launch {shlex.join(browser)}", 126, str(error))
			return "compile-only", host
		isolated = result.get("crossOriginIsolated")
		host.update(runtime=result.get("userAgent", "no result"), cross_origin_isolated=isolated,
			shared_wasm_memory=result.get("sharedWasmMemory"),
			hardware_concurrency=result.get("hardwareConcurrency"))
		run.output = "\n".join(result.get("lines", []))
		run.note("run", shlex.join(command), result.get("exit", 124), run.output or "no result posted")
		if target == "web-browser-threads" and not isolated:
			return "browser-not-isolated", host
	return "browser", host


def execute(target, work):
	def go(run):
		if target.startswith("web-"):
			return run_web(run)
		if target.startswith("android-"):
			return run_android(run, *{"android-arm64": ("arm64-v8a", "aarch64-linux-android"),
				"android-x64": ("x86_64", "x86_64-linux-android")}[target])
		plat, arch, prefix = {
			"linux-x64": ("Linux64", X64, "LINUX_X64"),
			"linux-nothreads": ("Linux64", X64, "LINUX_X64"),
			"linux-arm64": (os.environ.get("LINUX_ARM64_PLATFORM", "Linux64"), ARM64, "LINUX_ARM64"),
			"windows-x64": ("Win64", X64, None),
			"macos-x64": ("macOS", X64, "MACOS_X64"),
			"macos-arm64": ("macOS", ARM64, "MACOS_ARM64"),
		}[target]
		return run_desktop(run, plat, arch, prefix)
	return go


def evaluate(record, lines):
	"""Problems with a record's own results; empty means every test passed and the hashes match."""
	problems = [f"{s['step']} exit {s['exit']}" for s in record["steps"] if s["exit"] != 0]
	steps = {s["step"] for s in record["steps"]}
	if "build" not in steps:
		problems.append("never built")
	if record["target"].startswith("android-") and "link" not in steps:
		problems.append("never linked")
	if record["method"] == "compile-only":
		return problems
	if "run" not in steps:
		return problems + ["never ran"]
	if not record["target"].startswith("web-") and "golden-check" not in steps:
		problems.append("missing golden-check exit")
	if record["target"] == "web-browser-threads":
		if record["host"].get("cross_origin_isolated") is not True or record["host"].get("shared_wasm_memory") is not True:
			problems.append("threaded browser requires cross-origin isolation and a shared wasm heap")
	elif record["target"] == "web-browser" and record["host"].get("shared_wasm_memory") is not False:
		problems.append("single-threaded browser requires an unshared wasm heap")
	suites = record["suites"]
	for name in SUITES:
		if suites.get(name) != 0:
			problems.append(f"suite {name}: {suites.get(name, 'no result')}")
	golden = GOLDEN.read_text().splitlines()
	if lines[:len(golden)] != golden:
		problems.append("golden hashes differ")
	extra = lines[len(golden):]
	if len(extra) != 7 or [line.split()[:2] for line in extra] != (
		[["joints", str(tick)] for tick in range(100, 601, 100)] + [["state", "bytes"]]
	) or not all(HASH_LINE.fullmatch(line) for line in extra):
		problems.append("missing or invalid joint or saved-state hashes")
	if not re.fullmatch(r"\d+", str(record.get("replay_digest"))):
		problems.append("missing replay digest")
	return problems


def hash_digest(lines):
	return hashlib.sha256("\n".join(lines).encode()).hexdigest()


def record_target(target, logs, compile_only):
	log = logs / f"platform-{target}.log"
	log.write_text("")
	RECORDS.mkdir(parents=True, exist_ok=True)
	with tempfile.TemporaryDirectory(prefix="stampede-evidence-") as temp:
		work = Path(temp) / "work"
		work.mkdir()
		source = stage(work)
		toml = project_toml(target)
		(work / "Golden/BeefProj.toml").write_text(toml)
		run = Run(target, work, log, compile_only)
		run.compiler = ""
		try:
			method, host = execute(target, work)(run)
		except (Unavailable, OSError) as reason:
			# Keep an earlier record from the machine that could run this target.
			with log.open("a") as stream:
				stream.write(f"unavailable: {reason}\n")
			print(f"{target}: UNAVAILABLE ({reason})")
			return None
	out = run.output.splitlines()
	hashes = [line for line in out if HASH_LINE.match(line)]
	replay = [match[1] for match in map(REPLAY_LINE.fullmatch, out) if match]
	suite_results = [(match[1], int(match[2])) for match in map(SUITE_LINE.fullmatch, out) if match]
	record = {
		"target": target,
		"date": datetime.date.today().isoformat(),
		"commit": command_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"]),
		"dirty_tree": bool(command_output(["git", "--no-optional-locks", "-C", str(ROOT), "status", "--porcelain", "--", "src", "Example/src", "tools"])),
		"source_sha256": source,
		"compiler": run.compiler,
		"project_toml": toml,
		"method": method,
		"host": host,
		"steps": run.steps,
		"suites": dict(suite_results),
		"replay_digest": replay[0] if len(replay) == 1 else None,
		"hash_lines": len(hashes),
		"hashes_sha256": hash_digest(hashes),
		"log": str(log.resolve()),
	}
	record["problems"] = evaluate(record, hashes)
	if len(suite_results) != len(record["suites"]):
		record["problems"].append("duplicate suite result")
	(RECORDS / f"{target}.txt").write_text("".join(line + "\n" for line in hashes))
	(RECORDS / f"{target}.json").write_text(json.dumps(record, indent=1) + "\n")
	print(f"{target}: {'FAIL ' + str(record['problems']) if record['problems'] else 'PASS'} [{method}]")
	return record


def report(path, logs=None):
	with tempfile.TemporaryDirectory() as temp:
		current = stage(Path(temp))
	records = {t: json.loads((RECORDS / f"{t}.json").read_text()) for t in POLICY if (RECORDS / f"{t}.json").exists()}
	def problems_for(target, record):
		if record["source_sha256"] != current:
			return record["problems"]
		hash_file = RECORDS / f"{target}.txt"
		lines = hash_file.read_text().splitlines() if hash_file.is_file() else []
		problems = list(record["problems"]) + evaluate(record, lines)
		if not hash_file.is_file() or record["hashes_sha256"] != hash_digest(lines):
			problems.append("missing or inconsistent hash file")
		if record["target"] != target or record.get("project_toml") != project_toml(target):
			problems.append("invalid target or project flags")
		return list(dict.fromkeys(problems))

	reference = records.get("linux-x64")
	if reference and (reference["source_sha256"] != current or problems_for("linux-x64", reference)
			or reference["method"] not in ("native", "container")):
		reference = None
	targets = {}
	for target, (level, method) in POLICY.items():
		record = records.get(target)
		entry = {"level": level, "required_method": method, "status": "missing", "evidence": None}
		if record:
			problems = problems_for(target, record)
			compares = reference and not problems and record["method"] != "compile-only" and record["source_sha256"] == current
			if compares and record["hashes_sha256"] != reference["hashes_sha256"]:
				problems.append("hashes differ from linux-x64")
			if compares and record.get("replay_digest") != reference["replay_digest"]:
				problems.append("replay digest differs from linux-x64")
			if record["source_sha256"] != current:
				entry["status"] = "stale"
			elif problems:
				entry["status"] = "fail"
			elif record["method"] == "compile-only":
				entry["status"] = "insufficient"
			elif not reference:
				entry["status"] = "no-reference"
			elif record["method"] != method:
				entry["status"] = "insufficient"
			else:
				entry["status"] = "pass"
			entry["evidence"] = {k: record[k] for k in ("method", "date", "commit", "dirty_tree", "source_sha256",
				"compiler", "host", "suites", "hashes_sha256", "log")} | {"problems": problems,
				"replay_digest": record.get("replay_digest"), "project_toml": record.get("project_toml"),
				"exits": {s["step"]: s["exit"] for s in record["steps"]},
				"record": str(RECORDS / f"{target}.json")}
		if logs is not None:
			log = logs / f"platform-{target}.log"
			if log.is_file() and any(line.startswith("unavailable: ") for line in log.read_text().splitlines()):
				entry["unavailable_log"] = str(log)
		targets[target] = entry
	unmet = [t for t, e in targets.items() if e["level"] == "required" and e["status"] != "pass"]
	path.parent.mkdir(parents=True, exist_ok=True)
	path.write_text(json.dumps({"schema_version": 2, "source_sha256": current, "not_declared_supported": NOT_DECLARED,
		"required_unmet": unmet, "targets": targets}, indent=1) + "\n")
	for target, entry in targets.items():
		print(f"{target:20} {entry['level']:13} {entry['status']}")
	print(f"matrix: {path}; required targets without qualifying evidence: {len(unmet)}")
	return unmet, targets


def main():
	global RECORDS
	parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	parser.add_argument("targets", nargs="*", help=", ".join(POLICY))
	parser.add_argument("--logs", type=Path, default=ROOT / "build/platform-evidence")
	parser.add_argument("--matrix", type=Path, default=ROOT / "build/platform-evidence/platforms.json")
	parser.add_argument("--records", type=Path, default=RECORDS)
	parser.add_argument("--compile-only", action="store_true", help="build without executing or qualifying a target")
	parser.add_argument("--report", action="store_true", help="only rebuild the matrix from existing records")
	parser.add_argument("--require-all", action="store_true")
	options = parser.parse_args()
	unknown = [t for t in options.targets if t not in POLICY]
	if unknown:
		parser.error(f"unknown target {unknown}")
	if options.compile_only and (options.report or not options.targets or options.records == RECORDS):
		parser.error("--compile-only requires explicit targets and a separate --records directory")
	RECORDS = options.records.resolve()
	failed = False
	if not options.report:
		options.logs.mkdir(parents=True, exist_ok=True)
		# linux-x64 first: it is the reference.
		for target in options.targets or list(POLICY):
			record = record_target(target, options.logs.resolve(), options.compile_only)
			failed |= record is None and bool(options.targets) or record is not None and bool(record["problems"])
	unmet, targets = report(options.matrix, options.logs.resolve())
	failed |= not options.report and any(targets[target]["status"] == "fail" for target in options.targets or POLICY)
	if failed:
		return 1
	return 2 if unmet and (options.report or options.require_all) else 0


if __name__ == "__main__":
	sys.exit(main())
