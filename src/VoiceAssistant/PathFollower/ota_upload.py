# PlatformIO post-script for env:lolin32_ota: passes OTA_PASSWORD from the secrets file to the upload,
# so it never has to be written into platformio.ini (which is in git).
import os
import re

Import("env")  # noqa: F821  (provided by PlatformIO)

secrets = os.path.join(env.subst("$PROJECT_DIR"), "..", "common", "robofriend_secrets.h")
defs = {}
if os.path.isfile(secrets):
    with open(secrets, encoding="utf-8") as f:
        for line in f:
            m = re.match(r'\s*#define\s+(\w+)\s+"([^"]*)"', line)
            if m:
                defs[m.group(1)] = m.group(2)

password = defs.get("OTA_PASSWORD")
if password:
    env.Append(UPLOADERFLAGS=["--auth=" + password])
else:
    print("ota_upload.py: no OTA_PASSWORD in " + secrets + ": the robot refuses updates over WiFi")
