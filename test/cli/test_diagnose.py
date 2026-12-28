# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import re
import socket
import struct
import threading

_CAN_FRAME = struct.Struct("=IB3x8s")


class Sender:
    """Sends a frame on each CAN ID every millisecond while in a with
    block, as other nodes and processes on the same bus would."""

    def __init__(self, interface, can_ids):
        self._can_ids = can_ids
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW,
                                     socket.CAN_RAW)
        self._socket.bind((interface,))
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._send, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()
        self._socket.close()

    def _send(self):
        while not self._stop.wait(0.001):
            for can_id in self._can_ids:
                self._socket.send(_CAN_FRAME.pack(can_id, 8, bytes(8)))


def test_unmatched_ids(interface, run_cli):
    # A motor whose master ID (RID 7) was never set replies on 0x00.
    # The rest aren't for diagnose: another process's command to motor
    # 0x01, a frame on the config ID 0x7FF, and an extended and a remote
    # frame with motor 0x01's recv ID 0x11 in their low 11 bits.
    can_ids = [0x00, 0x01, 0x7FF,
               socket.CAN_EFF_FLAG | 0x11, socket.CAN_RTR_FLAG | 0x11]
    with Sender(interface, can_ids):
        result = run_cli("diagnose", "--id", "0x01", "--duration", "200")
    assert result.returncode == 0, result.stdout
    # Section (3) lists each unmatched ID as "   0x00 x123".
    unmatched = re.findall(r"^   (0x[0-9a-f]+) x\d+$", result.stdout,
                           re.MULTILINE)
    assert unmatched == ["0x00"], result.stdout
