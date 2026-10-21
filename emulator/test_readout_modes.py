"""Check the grid's decoded values after switching ASIC readout modes.

Use the same 0A ASIC writes and 68-word chain fill as bringup. Expected values
are literal protocol outcomes, independent of the emulators' shared ASIC model.
"""
import argparse
from pathlib import Path
import subprocess
import struct
import tempfile
import time
import uuid

import diff_emulators as dx


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rtl', action='store_true')
    parser.add_argument('--exe', type=Path)
    args = parser.parse_args()
    exe = args.exe or dx.RELEASE / (('ionm_emu_rtl' if args.rtl else 'ionm_emulator') + dx.EXE)
    cell = dx.load_elec_map(dx.DUT_ROOT / 'Software Emulator/emulator/src/subqv3_elec_map.h')
    assert cell is not None, 'electrode map missing'
    pipe = dx.PipeClient('IONM_MODES_' + uuid.uuid4().hex)
    passed = failed = 0

    def check(name, ok, detail=''):
        nonlocal passed, failed
        passed += bool(ok)
        failed += not ok
        print(('PASS: ' if ok else 'FAIL: ') + name + ('; ' + detail if detail else ''), flush=True)

    with tempfile.TemporaryDirectory(prefix='ionm-modes-') as tmp:
        samples = [1000 + i for i in range(4096)]
        recording = Path(tmp) / 'grid.dat'
        # The SW recording is grid ordered; the RTL file source is ASIC ordered
        # (the same distinction used by diff_emulators). Supply the same grid
        # image through each backend's documented source ordering.
        source = ([samples[cell[ch][i]] for ch in range(4) for i in range(1024)]
                  if args.rtl else samples)
        recording.write_bytes(struct.pack('<4096H', *source))
        proc = subprocess.Popen([str(exe.resolve()), '-pipe', pipe.base,
                                 '-f', str(recording), '-loop', '-log', str(Path(tmp) / 'emu.log')],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            assert pipe.wait_for_pipe(15), 'emulator did not start'
            pipe.connect()
            host = dx.Host(pipe, 5, lambda _: None)
            host.bringup_and_run(1)

            def asic_write(ch, cs, word):
                host.spi_xact(ch, 5, [0x0a, cs] + word, False)
                for _ in range(100):
                    status = host.spi_xact(ch, 3, [0x0b, 0, 0], True)[2]
                    if status == 2:
                        return
                    if status & 12:
                        raise RuntimeError(f'LEG{ch + 5} ASIC write rejected: {status:#x}')
                    time.sleep(.001)
                raise RuntimeError('ASIC command completion timeout')

            for mode, pixel, expected in [('counter', None, None),
                                          ('ACED', 0x02, [0xACED] * 4096),
                                          ('pixels off', 0x01, [0x8000] * 4096),
                                          ('live', 0x03, samples)]:
                pipe.write_reg(dx.REG_ACQ_ALL_RUN, 0, 5, host.stray)
                for ch in range(4):
                    host.spi_xact(ch, 2, [dx.TAIL_TELEM_EN, 0], False)
                    host.spi_xact(ch, 2, [6, 1 if pixel is None else 0], False)
                if pixel is not None:
                    for ch in range(4):
                        asic_write(ch, 0, [0xa0, 0x4e, 0x10])
                    # Round-robin writes keep every tail serviced without
                    # adding three redundant keepalive queries per pixel.
                    for _ in range(68):
                        for ch in range(4):
                            asic_write(ch, 1, [0xc5, 0x11, pixel])
                host.stray.clear()
                host.drain(.02)
                for ch in range(4):
                    host.spi_xact(ch, 2, [dx.TAIL_CTRL, dx.CTRL_RUN], False)
                    host.spi_xact(ch, 2, [dx.TAIL_TELEM_EN, 1], False)
                pipe.write_reg(dx.REG_ACQ_ALL_RUN, 15, 5, host.stray)
                payloads = list(host.stray)
                deadline = time.monotonic() + 15
                while len(payloads) < 8 and time.monotonic() < deadline:
                    packet = pipe.next_frame(2)
                    if packet is not None:
                        payloads.append(packet)
                # Allow in-flight banks to settle after a mode switch, then
                # inspect three consecutive complete frames from all four legs.
                frames = [dx.Frame.parse(p) for p in payloads[:8]][-3:]
                check(mode + ': complete frames on all four legs', len(payloads) >= 8 and
                      all(f.crc_ok and all(p == 0 for p in f.phases) for f in frames))
                if pixel is None:
                    ok = all(all(((b - a) & 0xffff) == 1 for a, b in zip(words, words[1:]))
                             for f in frames for ch in range(4)
                             for words in [dx.leg_words(f.words, ch, f.phases[ch])])
                    check('counter: sequential words', bool(frames) and ok)
                else:
                    images = [dx.to_elec_image(dx.decode_normal(f.words, f.phases), cell) for f in frames]
                    bad = [(i, v, expected[i]) for image in images for i, v in enumerate(image)
                           if v != expected[i]]
                    detail = (f'first mismatch: grid index {bad[0][0]}, got 0x{bad[0][1]:04X}, '
                              f'expected 0x{bad[0][2]:04X}; {len(bad)} bad samples') if bad else ''
                    check(mode + ': every grid position matches', bool(images) and not bad, detail)
        except Exception as exc:
            check('mode sequence completed', False, str(exc))
        finally:
            proc.kill()
            proc.wait(timeout=5)
            pipe.close()
            if pipe._thr:
                pipe._thr.join(timeout=2)
    print(f'RESULTS: {passed} passed, {failed} failed')
    print('STATUS: ' + ('FAIL' if failed else 'PASS'))
    return int(failed != 0)


if __name__ == '__main__':
    raise SystemExit(main())
