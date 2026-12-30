# Copyright 2026 TESOLLO
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the TESOLLO nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
"""Mock gripper: no version reply, however long, may shift the data after it."""

import socket
import subprocess
import sys
import threading
import time

GET_VERSION = bytes.fromhex('00 03 08')
GET_DATA = bytes.fromhex('00 08 01 01 02 03 04 07')
GET_VERSION_CMD = 8

# Firmware 4: 12 motors and 3 fingertips, the 7th motor with another version.
MODULES = [(0x0501, 0x0203, 0x01)] * 12 + [(0x0304, 0x0106, 0x21)] * 3 + [(0, 0, 0)] * 10
MODULES[6] = (0x0502, 0x0203, 0x01)
MODULE_LIST = (b''.join(app.to_bytes(2, 'big') for app, _, _ in MODULES) +
               b''.join(boot.to_bytes(2, 'big') for _, boot, _ in MODULES) +
               bytes(kind for _, _, kind in MODULES))
LISTED = ['  Modules:          1-6: app 5.1, boot 2.3, type 0x1',
          '                    7: app 5.2, boot 2.3, type 0x1',
          '                    8-12: app 5.1, boot 2.3, type 0x1',
          '                    13-15: app 3.4, boot 1.6, type 0x21']
NOT_LISTED = ['  Modules:          not listed by the gripper']

# Length and command of the version reply, its module list, whether the client
# has to accept it, and the lines about modules that it has to print then.
CASES = [
    (7, GET_VERSION_CMD, b'', True, []),
    (9, GET_VERSION_CMD, b'', True, []),
    (136, GET_VERSION_CMD, MODULE_LIST, True, LISTED),
    (136, GET_VERSION_CMD, b'', True, NOT_LISTED),
    (137, GET_VERSION_CMD, MODULE_LIST, True, []),
    (0, GET_VERSION_CMD, b'', False, []),
    (1025, GET_VERSION_CMD, b'', False, []),
    (136, 1, b'', False, []),
]


def receive(client, count):
    data = b''
    while len(data) < count:
        chunk = client.recv(count - len(data))
        if not chunk:
            raise RuntimeError('closed by the client')
        data += chunk
    return data


def serve(server, length, command, modules, accepted):
    with server.accept()[0] as client:
        client.settimeout(5)
        assert receive(client, 3) == GET_VERSION
        frame = length.to_bytes(2, 'big')
        if 7 <= length <= 1024:
            # DG-3F-M, firmware 4.0, no sensor, no finger mask, 2 unused bytes
            info = bytes([command, 0x3F, 0x02, 4, 0]) + bytes(4 if modules else 0) + modules
            frame += info.ljust(length - 2, b'\0')
        client.sendall(frame[:2])
        time.sleep(0.005)
        client.sendall(frame[2:])
        for _ in range(2 if accepted else 0):
            assert receive(client, len(GET_DATA)) == GET_DATA
            motor = (600).to_bytes(2, 'big') + bytes(5)
            data = b'\1' + b''.join(bytes([i + 1]) + motor for i in range(12)) + bytes(20)
            client.sendall((len(data) + 2).to_bytes(2, 'big') + data)


def check(probe, length, command, modules, accepted, lines):
    errors = []

    def run():
        try:
            serve(server, length, command, modules, accepted)
        except Exception as error:
            errors.append(error)

    with socket.socket() as server:
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        server.settimeout(5)
        worker = threading.Thread(target=run)
        worker.start()
        port = str(server.getsockname()[1])
        result = subprocess.run([probe, '127.0.0.1', port, '2'],
                                capture_output=True, text=True, timeout=10)
        worker.join(6)
    assert not worker.is_alive() and not errors, errors
    assert (result.returncode == 0) == accepted, (length, result.stdout, result.stderr)
    if accepted:
        assert 'joint_degrees=60 60' in result.stdout, result.stdout
    shown = [line for line in result.stdout.splitlines() if 'Modules:' in line or ': app ' in line]
    assert shown == lines, (length, shown)


for case in CASES:
    check(sys.argv[1], *case)
print('Version framing passed: 7, 9, 136 and 137 bytes, module list, fragments, '
      'invalid length and command, data after it.')
