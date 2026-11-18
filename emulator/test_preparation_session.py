"""Preparation interface through the software emulator and real bringup device layer."""
from pathlib import Path
import argparse
import subprocess
import tempfile
import uuid
import diff_emulators as dx

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rtl',action='store_true',help='Check preparation registers on the RTL emulator')
    options=parser.parse_args()
    verify=dx.DUT_ROOT/"HW-Bringup-USB-SW/build/Release/ionm_verify.exe"
    emulator=dx.RELEASE/(("ionm_emu_rtl" if options.rtl else "ionm_emulator")+dx.EXE)
    pipe=dx.PipeClient("IONM_PREPARATION_"+uuid.uuid4().hex)
    passed=0
    with tempfile.TemporaryDirectory(prefix="ionm-preparation-") as tmp:
        process=subprocess.Popen([str(emulator),"-pipe",pipe.base,"-log",str(Path(tmp)/"emulator.log")],
                                 stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        try:
            assert pipe.wait_for_pipe(10),"emulator failed to start"
            pipe.connect()
            for block,count in [(201,8),(200,64)]:
                pipe.write_reg(0x61,block,5,[])
                for address,value in [(0x62,1),(0x63,block),(0x64,count)]:
                    assert pipe.read_reg(address,5,[])==value,(address,value)
                    passed+=1
                for word in range(128):
                    value=(0xdead if word%2==0 else 0xbeef) if block==201 else 0xffff
                    if word*2>=count: value=0
                    pipe.write_reg(0x200+word,0,5,[])
                    assert pipe.read_reg(0x200+word,5,[])==value,('read-only window',block,word)
                    passed+=1
            for address in [0x20,0x21,0x22,0x23,0x24,0x25,0x80,0x9f]:
                assert pipe.read_reg(address,5,[])==0,('retired register',address)
                passed+=1
            for block in [0,198,199]:
                pipe.write_reg(0x61,block,5,[])
                expected_count=224 if block==199 else 256
                for address,value in [(0x62,1),(0x63,block),(0x64,expected_count),
                                      (0x65,0xc7e0),(0x66,0),(0x200,0xffff),
                                      (0x27f,0 if block==199 else 0xffff)]:
                    assert pipe.read_reg(address,5,[])==value,(address,value)
                    passed+=1
            pipe.write_reg(0x61,202,5,[])
            for address,value in [(0x62,4),(0x64,0),(0x200,0)]:
                assert pipe.read_reg(address,5,[])==value,(address,value)
                passed+=1
            pipe.write_reg(0x61,0,5,[])
            pipe.write_reg(0,1,5,[])
            for address,value in [(0x62,0),(0x64,0),(0x200,0)]:
                assert pipe.read_reg(address,5,[])==value,(address,value)
                passed+=1
            pipe.close()
            stages=[] if options.rtl else (["--hardware-self-test"],["--ber","--ber-n","30000000","--ber-retest","0"])
            for args in stages:
                result=subprocess.run([str(verify),"--pipe",pipe.base,*args],timeout=120)
                assert result.returncode==0,f"preparation stage failed: {args}"
                passed+=1
        finally:
            pipe.close()
            process.kill();process.wait(timeout=5)
    print(f"RESULTS: {passed} passed, 0 failed\nSTATUS: PASS")
if __name__=="__main__":main()
