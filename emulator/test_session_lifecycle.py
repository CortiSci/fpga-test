"""Bounded emulator session recovery through the public pipe/socket endpoints.

Exercise abandoned half-connections, partial commands, a blocked DATA writer,
and repeated reconnects. No bringup UI or internal model hooks are used.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import uuid

import diff_emulators as dx


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, default=dx.RELEASE / ('ionm_emulator' + dx.EXE))
    args = parser.parse_args()
    passed = failed = 0
    with tempfile.TemporaryDirectory(prefix='ionm-session-') as tmp:
        for case in ('half-open', 'partial-command', 'unread-data', 'reconnect',
                     'command-latency'):
            base = 'IONM_SESSION_' + uuid.uuid4().hex
            client = dx.PipeClient(base)
            proc = subprocess.Popen([str(args.exe.resolve()), '-pipe', base,
                                     '-log', str(Path(tmp) / (case + '.log'))],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            handles = []
            try:
                assert client.wait_for_pipe(5), 'listener did not appear'
                if case == 'half-open':
                    # A health probe opens only CTRL and leaves. No DATA peer
                    # will ever arrive to finish that abandoned handshake.
                    h = client._open(client.ctrl_path, 'wb')
                    h.close()
                    time.sleep(1.2)
                elif case == 'partial-command':
                    ctrl = client._open(client.ctrl_path, 'wb')
                    data = client._open(client.data_path, 'rb')
                    handles.append(data)
                    if os.name == 'nt':
                        ctrl.write(b'\x08\x00\x55')
                    else:
                        ctrl.sendall(b'\x08\x00\x55')
                    ctrl.close()
                    # Deliberately retain the orphaned DATA handle. Reopening
                    # must not wait for both old client handles to disappear.
                    time.sleep(.15)
                elif case == 'unread-data':
                    client.connect()
                    dx.Host(client, 2, lambda _: None).bringup_and_run(1)
                    client._stop.set()
                    client._thr.join(timeout=2)
                    assert not client._thr.is_alive(), 'reader did not stop'
                    handles.append(client.data)
                    time.sleep(.6)  # fill the OS pipe and queue
                    client.ctrl.close()
                    client.ctrl = client.data = None
                    time.sleep(.15)
                count = 12 if case == 'reconnect' else 1
                for _ in range(count):
                    client = dx.PipeClient(base)
                    client.connect()
                    assert client.read_reg(6, 2, []) == 2, 'wrong firmware response'
                    if case == 'command-latency':
                        # Sequential requests reproduce ASIC configuration's
                        # request/reply pattern. A missing armed pipe read used
                        # to add a timer tick to every command on Windows.
                        started = time.perf_counter()
                        for _ in range(4000):
                            assert client.read_reg(6, 2, []) == 2, 'wrong firmware response'
                        elapsed = time.perf_counter() - started
                        print(f'4000 command round trips: {elapsed:.3f}s', flush=True)
                        assert elapsed < 3, f'command path timer throttled: {elapsed:.3f}s >= 3s'
                    # Paired disconnect; verify no previous response crosses
                    # into the next session.
                    client.close()
                    if client._thr:
                        client._thr.join(timeout=2)
                    time.sleep(.03)
                assert proc.poll() is None, f'emulator exited {proc.returncode}'
                print('PASS:', case, flush=True)
                passed += 1
            except Exception as exc:
                print('FAIL:', case, str(exc), flush=True)
                failed += 1
            finally:
                proc.kill()
                proc.wait(timeout=5)
                client.close()
                if client._thr:
                    client._thr.join(timeout=2)
                for h in handles:
                    h.close()
    print(f'RESULTS: {passed} passed, {failed} failed')
    print('STATUS: ' + ('FAIL' if failed else 'PASS'))
    return int(failed != 0)


if __name__ == '__main__':
    raise SystemExit(main())
