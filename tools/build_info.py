# PlatformIO pre-script: build identifier (git commit + build time) so a flashed board can be told
# apart from another build with the same VERSION. Writes $BUILD_DIR/gen/build_info.h (not in the
# repo) only when the text changes, so only the files that include it are recompiled.
#   FW_BUILD_ID = "e6ef620 2026-11-30 10:15"   ("-dirty" after the hash: uncommitted firmware changes)
import datetime
import os
import subprocess

Import("env")  # noqa: F821 (PlatformIO/SCons)


def git(*args):
    try:
        return subprocess.check_output(["git", *args], cwd=env.subst("$PROJECT_DIR"),  # noqa: F821
                                       stderr=subprocess.DEVNULL).decode().strip()
    except Exception:
        return ""


commit = git("rev-parse", "--short=7", "HEAD") or "nogit"
# only firmware sources count as "dirty" (tests and docs do not change the binary)
if git("status", "--porcelain", "--untracked-files=no", "--",
       "src", "lib", "include", "web", "platformio.ini", "tools"):
    commit += "-dirty"
build_id = "%s %s" % (commit, datetime.datetime.now().strftime("%Y-%m-%d %H:%M"))

gen = os.path.join(env.subst("$BUILD_DIR"), "gen")  # noqa: F821
os.makedirs(gen, exist_ok=True)
path = os.path.join(gen, "build_info.h")
text = '#pragma once\n#define FW_BUILD_ID "%s"\n' % build_id
old = open(path).read() if os.path.exists(path) else ""
if old != text:
    with open(path, "w") as f:
        f.write(text)
env.Append(CPPPATH=[gen])  # noqa: F821
print("Build id: " + build_id)
