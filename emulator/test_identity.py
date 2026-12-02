"""Fixed startup identity contract against both host-visible emulators."""
import json
import os
from pathlib import Path
import subprocess
import time
import uuid

from diff_emulators import PipeClient, RELEASE


def run(exe):
    base = 'IDENTITY_' + uuid.uuid4().hex
    kwargs = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
    process = subprocess.Popen([str(exe), '-pipe', base], cwd=exe.parent,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, **kwargs)
    pipe = PipeClient(base)
    checks = 0
    try:
        assert pipe.wait_for_pipe(30), 'endpoints not created'
        pipe.connect()
        def read(addr): return pipe.do_cmd(0, addr, 0, 10)
        for reset in (False, True):
            if reset:
                pipe.do_cmd(1, 0, 1, 10)
            deadline = time.monotonic() + 30
            while read(0x62) == 0:
                assert time.monotonic() < deadline, 'startup identity did not complete'
                time.sleep(.01)
            assert read(0x62) == 0x15
            checks += 1
            for addr in range(0x200, 0x280):
                expected = ((0xbeef if addr & 1 else 0xdead) if addr <= 0x203 else
                            0xffff if 0x210 <= addr <= 0x23f else 0)
                assert read(addr) == expected, hex(addr)
                pipe.do_cmd(1, addr, 0, 10)
                assert read(addr) == expected, 'read-only identity modified'
                checks += 2
            for addr in (0x61, 0x63, 0x64):
                pipe.do_cmd(1, addr, 201, 10)
                assert read(addr) == 0
                assert read(0x62) == 0x15
                checks += 2
        return checks
    finally:
        pipe.close()
        process.kill()
        process.wait(timeout=10)


if __name__ == '__main__':
    results = {}
    for name in ('ionm_emulator', 'ionm_emu_rtl'):
        results[name] = run(RELEASE / (name + ('.exe' if os.name == 'nt' else '')))
    print(json.dumps(results))
    print('RESULTS: %d passed, 0 failed' % sum(results.values()))
    print('STATUS: PASS')
