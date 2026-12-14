# PlatformIO post-script: keeps the ELF file of every build in crash_elf/<first 8 digits of its SHA-256>.elf.
# A crash report of the robot ("elf":"cacdc3f7") can only be translated with exactly that file (decode_crash.py).
import glob
import hashlib
import os
import shutil

Import("env")  # noqa: F821  (provided by PlatformIO)

KEEP = 12                                                    # about 16 MB each


def archive(target, source, env):
    elf = env.subst("$BUILD_DIR/${PROGNAME}.elf")
    folder = os.path.join(env.subst("$PROJECT_DIR"), "crash_elf")
    os.makedirs(folder, exist_ok=True)
    with open(elf, "rb") as f:
        sha = hashlib.sha256(f.read()).hexdigest()[:8]
    shutil.copyfile(elf, os.path.join(folder, sha + ".elf"))
    built = sorted(glob.glob(os.path.join(folder, "[0-9a-f]" * 8 + ".elf")), key=os.path.getmtime)
    for old in built[:-KEEP]:
        os.remove(old)
    print("archive_elf.py: crash_elf/" + sha + ".elf")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", archive)     # noqa: F821
