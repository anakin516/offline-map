"""Keep local PlatformIO paths out of generated firmware strings."""

import os
from pathlib import Path

Import("env")

core_dir = env.subst("$PROJECT_CORE_DIR")
if not core_dir:
    core_dir = env.subst("${platformio.core_dir}")
if not core_dir:
    core_dir = os.environ.get("PLATFORMIO_CORE_DIR")
if not core_dir:
    core_dir = str(Path.home() / ".platformio")

core_posix = Path(core_dir).resolve().as_posix()
env.Append(CCFLAGS=[f"-ffile-prefix-map={core_posix}=platformio"])
