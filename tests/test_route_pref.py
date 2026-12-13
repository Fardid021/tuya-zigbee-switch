import shutil
import subprocess
from pathlib import Path

HOOK = Path(__file__).resolve().parent.parent / "src/telink/patch_sdk/mac_recv_hook.c"


def test_route_pref_selftest(tmp_path):
    exe = tmp_path / "route_pref_selftest"
    subprocess.run(
        [shutil.which("cc") or "gcc", "-Wall", "-Werror", "-DROUTE_PREF_SELFTEST", "-o", str(exe), str(HOOK)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
