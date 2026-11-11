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
from provision_device_token import token_for,ufm_mem
expected=bytes.fromhex("268a4a85c71bfb6c1418a07526fa382bea02bf64034d98043698b27c6e211061")
assert token_for("cafef00d",bytes(range(32)))==expected
pages=ufm_mem(expected).splitlines()
assert len(pages)==2 and all(len(page)==32 for page in pages)
assert b"".join(bytes.fromhex(page)[::-1] for page in pages)==expected
assert token_for("CAFEF00E",bytes(range(32)))!=expected
for serial,key in [("00000000",bytes(32)),("FFFFFFFF",bytes(32)),("1",bytes(32)),("CAFEF00D",b"short")]:
    try: token_for(serial,key)
    except ValueError: pass
    else: raise AssertionError("invalid provisioning input accepted")
print(f"RESULTS: {passed+8} passed, 0 failed\nSTATUS: PASS")
