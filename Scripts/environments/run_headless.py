"""Run make_environment_maps.py in an editor started just for it, then close that editor.

    "C:/Program Files/Epic Games/UE_5.8/Engine/Binaries/Win64/UnrealEditor-Cmd.exe" "<project>/Ramms.uproject" ^
        -ExecutePythonScript="<project>/Scripts/environments/run_headless.py" -unattended -nosplash -stdout

Prints ENVIRONMENTS_OK or ENVIRONMENTS_FAILED (with the traceback) so a caller can grep the log.
"""

import os
import runpy
import traceback

import unreal

# From the project, not this file: Unreal splits -ExecutePythonScript at spaces, so a copy of this file may be run
# from a path without them when the project folder has spaces in its name.
here = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()), "Scripts", "environments")
try:
    runpy.run_path(os.path.join(here, "make_environment_maps.py"), run_name="__main__")
    print("ENVIRONMENTS_OK")
except Exception:
    print("ENVIRONMENTS_FAILED\n" + traceback.format_exc())
finally:
    unreal.SystemLibrary.quit_editor()
