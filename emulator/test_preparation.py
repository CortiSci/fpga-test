"""Portable preparation data-path checks; no GUI or physical device."""
import os
import re
from pathlib import Path
import subprocess
import sys
ROOT=Path(os.environ.get("IONM_DUT_ROOT",Path(__file__).resolve().parents[2]))
if sys.platform=="win32":
    exe=ROOT/"HW-Bringup-USB-SW/build/Release/ionm_preparation_test.exe"
else:
    exe=ROOT/"out/ionm_preparation_test"
    exe.parent.mkdir(exist_ok=True)
    subprocess.run(["g++","-std=c++17","-O2","-I",str(ROOT/"HW-Bringup-USB-SW/src"),
                    str(Path(__file__).with_suffix(".cpp")),"-o",str(exe)],check=True)
result=subprocess.run([str(exe)],capture_output=True,text=True)
summary=re.search(r"RESULTS: (\d+) passed, 0 failed",result.stdout)
print(re.sub(r"RESULTS:.*|STATUS: PASS", "", result.stdout),end="")
if result.stderr: print(result.stderr,file=sys.stderr)
if result.returncode: sys.exit(result.returncode)
assert summary, "missing C++ test result"
passed=int(summary.group(1))
sys.path.insert(0,str(ROOT/"tools"))
from provision_device_signature import ufm_mem
expected=bytes(range(64))
digest=bytes(range(64,96))
pages=ufm_mem(expected,digest).splitlines()
assert len(pages)==6 and all(len(page)==32 for page in pages)
assert b"".join(bytes.fromhex(page)[::-1] for page in pages)==expected+digest
for size in [0,32,63,65]:
    try: ufm_mem(bytes(size),digest)
    except ValueError: pass
    else: raise AssertionError("invalid signature length accepted")
for size in [0,31,33,64]:
    try: ufm_mem(expected,bytes(size))
    except ValueError: pass
    else: raise AssertionError("invalid digest length accepted")
print(f"RESULTS: {passed+10} passed, 0 failed\nSTATUS: PASS")
