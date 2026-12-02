#!/usr/bin/env bash
# Builds tools/golden/Program.bf for every target this host can run and diffs each
# output with Linux x86-64. Results: Example/golden/matrix/<target>.txt.
#
#   tools/golden_matrix.sh [linux-x64 linux-nothreads windows-x64 android-arm64 android-x64 web-wasm32 macos-x64]
#
# Needs: BeefBuild; for Windows, wine and a Windows Beef (WIN_BEEF, WINEPREFIX);
# for Android, an NDK, a running device or emulator, and Beef's runtime and libffi
# built for it (ANDROID_RT, laid out as Tallow's build/android); for Web, the
# Emscripten configured in Beef and node (NODE); for macOS (not in the default
# list), a Mac with Beef over ssh (MAC_SSH="-p 2222 user@host", MAC_BEEFBUILD).
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
targets=("$@")
[ ${#targets[@]} -gt 0 ] || targets=(linux-x64 linux-nothreads windows-x64 android-arm64 android-x64 web-wasm32)
beefbuild="${BEEFBUILD:-$(command -v BeefBuild)}"
out="$root/Example/golden/matrix"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
mkdir -p "$out" "$work/Golden/src"
cp "$root/Example/golden/linux-x64.txt" "$work/Example.golden"
cp -r "$root/src" "$root/BeefProj.toml" "$work/"
cp "$root/tools/golden/Program.bf" "$root/Example/src/DeterminismTests.bf" "$root/Example/src/PortabilityTests.bf" \
	"$root/Example/src/HostingTests.bf" "$work/Golden/src/"
cat > "$work/BeefSpace.toml" <<TOML
FileVersion = 1
[Workspace]
StartupProject = "Golden"
[Projects]
Stampede2D = {Path = "."}
Golden = {Path = "Golden"}
TOML
cat > "$work/Golden/BeefProj.toml" <<TOML
FileVersion = 1
[Project]
Name = "Golden"
StartupObject = "Example.Program"
[Dependencies]
corlib = "*"
Stampede2D = "*"
[Configs.Release.Linux64]
CLibType = "Dynamic"
TOML

build() { "$beefbuild" -workspace="$work" -config=Release -platform="$1" -verbosity=quiet "${@:2}"; }

android() { # <abi> <triple>
	local rt="${ANDROID_RT:?set ANDROID_RT}" sdk="${ANDROID_HOME:-$HOME/Android/Sdk}" bin
	bin="$(ls -d "$sdk"/ndk/*/toolchains/llvm/prebuilt/*/bin | sort -V | tail -1)"
	build "$2"
	tr ' ' '\n' < "$work/build/Release_$2/Golden/ObjectArgs.txt" | grep -v '^$' | sed 's/.*/"&"/' > "$work/$1.rsp"
	echo 'extern int BeefMain(int, char**); int main(int c, char** v) { return BeefMain(c, v); }' > "$work/main.c"
	"$bin/${2}29-clang++" -o "$work/golden-$1" -x c "$work/main.c" -x none "@$work/$1.rsp" \
		-Wl,--start-group "$rt/beefrt-$1/Release/bin/libBeefRT.a" "$rt/ffi-$1/.libs/libffi.a" -Wl,--end-group \
		-static-libstdc++ -llog -lm -ldl
	"$sdk/platform-tools/adb" push "$work/golden-$1" "$root/Example/golden/linux-x64.txt" /data/local/tmp/ > /dev/null
	"$sdk/platform-tools/adb" shell "cd /data/local/tmp && ./golden-$1 linux-x64.txt" >&2
	"$sdk/platform-tools/adb" shell "cd /data/local/tmp && ./golden-$1"
}

status=0
for target in "${targets[@]}"; do
	echo "== $target"
	case "$target" in
	linux-x64)
		build Linux64
		"$work/build/Release_Linux64/Golden/Golden" "$root/Example/golden/linux-x64.txt"
		"$work/build/Release_Linux64/Golden/Golden" > "$out/$target.txt" ;;
	linux-nothreads)
		build Linux64 -define=STAMPEDE_NO_THREADS
		"$work/build/Release_Linux64/Golden/Golden" --test-hosting
		"$work/build/Release_Linux64/Golden/Golden" "$root/Example/golden/linux-x64.txt"
		"$work/build/Release_Linux64/Golden/Golden" > "$out/$target.txt"
		rm -rf "$work/build" ;;
	windows-x64)
		export WINEPREFIX="${WINEPREFIX:-$HOME/.local/share/tallow-win/wine}" WINEDEBUG=-all
		wine "${WIN_BEEF:-$HOME/.local/share/tallow-win/beef/bin/BeefBuild.exe}" -workspace="Z:${work//\//\\}" \
			-config=Release -platform=Win64 -verbosity=quiet 2> /dev/null
		golden="$root/Example/golden/linux-x64.txt"
		wine "$work/build/Release_Win64/Golden/Golden.exe" "Z:${golden//\//\\}" 2> /dev/null
		wine "$work/build/Release_Win64/Golden/Golden.exe" 2> /dev/null | tr -d '\r' > "$out/$target.txt" ;;
	android-arm64) android arm64-v8a aarch64-linux-android > "$out/$target.txt" ;;
	android-x64) android x86_64 x86_64-linux-android > "$out/$target.txt" ;;
	web-wasm32)
		build wasm32 -define=STAMPEDE_NO_THREADS
		# The JS loader is named Golden.js or just Golden, by Beef version and settings.
		(cd "$work/build/Release_wasm32/Golden" && js=Golden.js && { [ -f $js ] || js=./Golden; } && "${NODE:-node}" $js) > "$out/$target.txt" ;;
	macos-x64)
		read -ra mac <<< "${MAC_SSH:?set MAC_SSH}"
		tar -C "$work" --exclude=./build -cf - . | ssh "${mac[@]}" 'rm -rf /tmp/stampede-golden && mkdir /tmp/stampede-golden && tar -C /tmp/stampede-golden -xf -'
		ssh "${mac[@]}" "cd /tmp/stampede-golden && ${MAC_BEEFBUILD:?set MAC_BEEFBUILD} -workspace=. -config=Release -platform=macOS -verbosity=quiet >&2 && cp Example.golden linux-x64.txt && build/Release_macOS/Golden/Golden linux-x64.txt >&2 && build/Release_macOS/Golden/Golden" > "$out/$target.txt" ;;
	*) echo "unknown target $target" >&2; exit 1 ;;
	esac
	if head -18 "$out/$target.txt" | diff -q - "$root/Example/golden/linux-x64.txt" > /dev/null \
		&& diff -q "$out/$target.txt" "$out/linux-x64.txt" > /dev/null; then
		echo "$target: MATCH"
	else
		echo "$target: MISMATCH"
		status=1
	fi
done
exit $status
