"""Run the bringup device layer against an isolated software emulator (no UI)."""
import os
from pathlib import Path
import subprocess
import shutil
import tempfile
import time
import uuid

ROOT = Path(os.environ.get('IONM_DUT_ROOT', Path(__file__).resolve().parents[2]))


def main():
    emulator = ROOT / 'Software Emulator/build/test_app/Release/ionm_emulator.exe'
    verify = ROOT / 'HW-Bringup-USB-SW/build/Release/ionm_verify.exe'
    pipe = 'IONM_CAPTURE_' + uuid.uuid4().hex
    with tempfile.TemporaryDirectory(prefix='ionm_capture_') as work:
        # Deterministic ASIC settings, not the operator's persisted config.
        Path(work, 'asic_config.txt').write_text('03 A0 4E 10\n04 C5 11 03\n')
        # Config is resolved beside the executable. Stage runtime files so the
        # fixture cannot read or modify the operator's settings.
        for src in [verify, *verify.parent.glob('*.dll')]:
            shutil.copy2(src, Path(work, src.name))
        proc = subprocess.Popen([str(emulator), '-pipe', pipe], cwd=work,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            time.sleep(.3)
            return subprocess.run([str(Path(work, verify.name)), '--readout-modes', '--pipe', pipe],
                                  cwd=work, timeout=240).returncode
        finally:
            proc.kill()
            proc.wait(timeout=5)


if __name__ == '__main__':
    raise SystemExit(main())
