"""USB_STS.RUN follows consolidator RUN, even while tails remain configured."""
import argparse,subprocess,tempfile,uuid
from pathlib import Path
import diff_emulators as dx

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--rtl',action='store_true');a=ap.parse_args()
 exe=dx.RELEASE/(('ionm_emu_rtl' if a.rtl else 'ionm_emulator')+dx.EXE)
 c=dx.PipeClient('IONM_RUN_STATUS_'+uuid.uuid4().hex[:8]);checks=0
 with tempfile.TemporaryDirectory(prefix='ionm-run-status-') as tmp:
  with (Path(tmp)/'emulator.log').open('w') as log:
   p=subprocess.Popen([str(exe),'-pipe',c.base],stdout=log,stderr=log)
   try:
    assert c.wait_for_pipe(10);c.connect();h=dx.Host(c,5,lambda *_:None);c.write_reg(0x60,31,5);c.write_reg(2,15,5)
    for leg in range(4):
     h.spi_xact(leg,2,[9,0xa5],False);h.spi_xact(leg,2,[1,0x11],False)
     h.spi_xact(leg,2,[6,1],False);h.spi_xact(leg,2,[2,1],False)
    c.write_reg(0x140,15,5);assert c.read_reg(0x5f,5)&0x8000;checks+=1
    c.write_reg(0x140,0,5)
    assert not c.read_reg(0x5f,5)&0x8000,'USB_STS.RUN stayed high after RUN=0 with tails configured';checks+=1
    for mask in (1,2,4,8,15):
     c.write_reg(2,0,5);c.write_reg(0x140,mask,5)
     assert c.read_reg(0x5f,5)&0x8000,'RUN status must not be gated by enable mask';checks+=1
     c.write_reg(0x140,0,5);assert not c.read_reg(0x5f,5)&0x8000;checks+=1
   finally:
    p.terminate();p.wait(10);c.close()
 print(f'RESULTS: {checks} passed, 0 failed\nSTATUS: PASS')
if __name__=='__main__':main()
