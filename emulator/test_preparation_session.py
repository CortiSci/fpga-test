"""Preparation interface through the software emulator and real bringup device layer."""
from pathlib import Path
import subprocess
import tempfile
import uuid
import diff_emulators as dx

def main():
    verify=dx.DUT_ROOT/"HW-Bringup-USB-SW/build/Release/ionm_verify.exe"
    emulator=dx.RELEASE/("ionm_emulator"+dx.EXE)
    pipe=dx.PipeClient("IONM_PREPARATION_"+uuid.uuid4().hex)
    passed=0
    with tempfile.TemporaryDirectory(prefix="ionm-preparation-") as tmp:
        process=subprocess.Popen([str(emulator),"-pipe",pipe.base,"-log",str(Path(tmp)/"emulator.log")],
                                 stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        try:
            assert pipe.wait_for_pipe(10),"emulator failed to start"
            pipe.connect()
            for address,value in [(0x22,1),(0x23,0x0120),(0x24,0xdead),(0x25,0xbeef)]:
                assert pipe.read_reg(address,5,[])==value,(address,value)
                passed+=1
            for address in range(0x40,0x50):
                pipe.write_reg(address,0,5,[])
                assert pipe.read_reg(address,5,[])==0xffff,"token must remain unprovisioned and read-only"
                passed+=1
            pipe.close()
            for args in (["--hardware-self-test"],["--ber","--ber-n","30000000","--ber-retest","0"]):
                result=subprocess.run([str(verify),"--pipe",pipe.base,*args],timeout=120)
                assert result.returncode==0,f"preparation stage failed: {args}"
                passed+=1
        finally:
            pipe.close()
            process.kill();process.wait(timeout=5)
    print(f"RESULTS: {passed} passed, 0 failed\nSTATUS: PASS")
if __name__=="__main__":main()
