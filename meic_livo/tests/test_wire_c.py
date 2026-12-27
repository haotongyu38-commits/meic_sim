"""Cross-language byte stream including CRC errors, a duplicate and wraparound."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from meic_livo.protocol import Drive, Flag, STATUS, encode

C = r'''
#include <stdio.h>
#include "meic_v2.h"
int main(void) {
    meic_rx_t rx = {0};
    meic_cmd_t cmd;
    uint8_t out[MEIC_STATE_LEN];
    int c;
    while ((c=getchar()) != EOF) {
        if (!meic_push(&rx, (uint8_t)c, &cmd)) continue;
        if (cmd.seq == 0 && (cmd.vx != -120 || cmd.vy != 30)) return 2;
        meic_status(out, 7, 57, cmd.task ? MEIC_RUNNING : MEIC_IDLE, cmd.task,
                    -1, cmd.task ? cmd.flag : 0, cmd.seq, 0);
        fwrite(out, 1, sizeof(out), stdout);
    }
    return 0;
}
'''


class FirmwareTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc"), "C99 compiler required")
    def test_firmware(self):
        inc = Path(__file__).resolve().parents[1] / "firmware"
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "test"
            subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                            "-I", str(inc), "-x", "c", "-", "-o", str(target)], input=C.encode(), check=True)
            frames = [Drive().wire(65535), Drive(-.12, .03, Flag.DRIVE).wire(0)]
            expected = [encode(STATUS, 7, 57, 0, 0, -1, 0, k, 0) for k in (65535, 0)]
            for k, flag in enumerate(list(Flag)[2:], 1):
                task = 0x89abcdef if flag in (2, 3, 8, 9, 10, 11) else 0
                frames.append(Drive(flag=flag).wire(k, task))
                expected.append(encode(STATUS, 7, 57, int(bool(task)), task, -1, flag if task else 0, k, 0))
            bad = bytearray(frames[1])
            bad[12] ^= 1
            stream = frames[1] + b'MEMEIC' + frames[0]*2 + bad + b''.join(frames[1:])
            got = subprocess.check_output([str(target)], input=stream)
            self.assertEqual(got, b''.join(expected))
