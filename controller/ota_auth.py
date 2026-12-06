# PlatformIO extra script: takes the OTA password for espota uploads from
# include/secrets.h (OTA_PASSWORD), so no environment variable is needed.
import os
import re

Import("env")  # noqa: F821 (provided by PlatformIO)

path = os.path.join(env.subst("$PROJECT_DIR"), "include", "secrets.h")  # noqa: F821
if os.path.exists(path):
    m = re.search(r'#define\s+OTA_PASSWORD\s+"([^"]*)"', open(path).read())
    if m:
        env.Append(UPLOAD_FLAGS=["--auth=" + m.group(1)])  # noqa: F821
