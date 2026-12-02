#!/usr/bin/env python3
"""Windows emulator integration and error-recovery suite wrapper.

Runs `ionm_test.exe` (Software Emulator/test_app/src/ionm_test.cpp — the 72-check
bring-up + streaming + BIST + watchdog sequence through the FTD3XX shim against
ionm_emulator.exe) in a private temporary directory. The executable locates
the emulator and shim beside itself. With --errors, run ionm_test_errors.exe.
Re-emit the verdict in
the suite's result contract (`RESULTS: N passed, M failed` / `STATUS: PASS|FAIL`).

Windows only: the FTD3XX shim and the test app are not built elsewhere; the
suite reports SKIP there.

No automatic retry: preserve the first failing result. Cancellation framing
in the shim is now retained across stop/start; a retry must not conceal regression.

    python fpga-test/emulator/run_ionm_test.py            # default: --emulator=sw
    python fpga-test/emulator/run_ionm_test.py --emulator=rtl
    python fpga-test/emulator/run_ionm_test.py --errors
"""
from __future__ import annotations

import os
import re
import subprocess
import sys
import time
import tempfile
import hashlib
import json
import shutil
import uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
TEST_ROOT = HERE.parent
DUT_ROOT = Path(os.environ.get("IONM_DUT_ROOT", TEST_ROOT.parent))
RELEASE = DUT_ROOT / "Software Emulator" / "build" / "test_app" / "Release"
EXE = RELEASE / "ionm_test.exe"

SUMMARY_RE = re.compile(r"^\s*PASS:\s*(\d+)\s+FAIL:\s*(\d+)\s*$", re.M)


def run_once(args: list[str], timeout: float) -> tuple[int, int, int, list[str], str]:
    """(exit, n_pass, n_fail, failing check lines, transcript)."""
    try:
        env = dict(os.environ)
        env["IONM_PIPE_NAME"] = "IONM_INTEGRATION_" + uuid.uuid4().hex
        # Keep generated samples/captures separate from interactive demo files.
        with tempfile.TemporaryDirectory(prefix="ionm_integration_") as work:
            c = subprocess.run([str(EXE), *args], cwd=work, env=env,
                               capture_output=True, text=True,
                               encoding="utf-8", errors="replace", timeout=timeout)
            if EXE.name == 'ionm_test_errors.exe':
                evidence = DUT_ROOT / 'out' / 'emulator-error-recovery'
                evidence.mkdir(parents=True, exist_ok=True)
                for name in ('fault-coverage.json', 'ionm_err_test.log'):
                    source = Path(work) / name
                    if source.exists(): shutil.copy2(source, evidence / name)
                (evidence / 'stdout.log').write_text(c.stdout + c.stderr, encoding='utf-8')
                hashes = {name: hashlib.sha256((RELEASE/name).read_bytes()).hexdigest()
                          for name in ('ionm_test_errors.exe', 'ionm_emulator.exe', 'FTD3XX.dll')}
                hashes['sample'] = hashlib.sha256((Path(work)/'ionm_test_sample.dat').read_bytes()).hexdigest()
                (evidence / 'hashes.json').write_text(json.dumps(hashes, indent=2)+'\n')
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or "") if isinstance(e.stdout, str) else ""
        return 124, 0, 0, [f"ionm_test timed out after {timeout:.0f} s"], out
    out = (c.stdout or "") + (("\n--- stderr ---\n" + c.stderr) if c.stderr else "")
    m = SUMMARY_RE.search(c.stdout or "")
    n_pass, n_fail = (int(m.group(1)), int(m.group(2))) if m else (0, 0)
    fails = [ln.strip() for ln in (c.stdout or "").splitlines() if ln.startswith("[FAIL]")]
    if c.returncode != 0 and not fails:
        fails = [f"ionm_test exited {c.returncode} without a summary"]
    return c.returncode, n_pass, n_fail, fails, out


def main() -> int:
    # Native test output includes symbols unavailable in Windows' redirected
    # console code page. Preserve the verdict even on a non-UTF-8 console.
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    global EXE
    if "--errors" in sys.argv:
        EXE = RELEASE / "ionm_test_errors.exe"
    args = [a for a in sys.argv[1:] if a.startswith("--") and a != "--errors"]
    if sys.platform != "win32":
        print(f"SKIP: ionm_test is Windows-only (this is {sys.platform})")
        print("RESULTS: 0 passed, 0 failed"); print("STATUS: SKIP")
        return 0
    if not EXE.exists():
        print(f"SKIP: {EXE} not built")
        print("RESULTS: 0 passed, 0 failed"); print("STATUS: SKIP")
        return 0
    print(f"ionm_test : {EXE}")
    print(f"emulator  : {RELEASE / 'ionm_emulator.exe'} ({'present' if (RELEASE / 'ionm_emulator.exe').exists() else 'MISSING'})")
    print(f"args      : {args or ['(default --emulator=sw)']}")
    t0 = time.time()
    rc, n_pass, n_fail, fails, out = run_once(args, 600)
    print(out)
    secs = time.time() - t0
    for f in fails:
        print("FAIL:", f)
    note = ""
    print(f"ionm_test: {n_pass} passed, {n_fail} failed in {secs:.0f} s{note}")
    print(f"RESULTS: {n_pass} passed, {n_fail} failed")
    print(f"STATUS: {'PASS' if rc == 0 and n_fail == 0 else 'FAIL'}")
    return 0 if (rc == 0 and n_fail == 0) else 1


if __name__ == "__main__":
    sys.exit(main())
