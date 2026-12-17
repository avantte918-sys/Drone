#!/usr/bin/env python3
"""Exercise the RFLEX entry gate in a fresh, local SITL process."""
# AP_FLAKE8_CLEAN

import argparse
from pathlib import Path
import socket
import subprocess
import tempfile
import time

from pymavlink import DFReader
from pymavlink.dialects.v20 import all as mav


class Link:
    def __init__(self, sock):
        self.sock = sock
        self.peer = None
        self.mav = mav.MAVLink(self, srcSystem=255, srcComponent=190)
        self.mav.robust_parsing = True
        self.send_heartbeats = True
        self.last_heartbeat = 0
        self.messages = []
        self.pending = []

    def write(self, data):
        self.sock.sendto(data, self.peer)

    def wait(self, predicate, timeout=12):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.send_heartbeats and self.peer and time.monotonic() - self.last_heartbeat > 0.2:
                self.mav.heartbeat_send(6, 8, 0, 0, 4)
                self.last_heartbeat = time.monotonic()
            if not self.pending:
                try:
                    packet, self.peer = self.sock.recvfrom(65535)
                except socket.timeout:
                    continue
                self.pending.extend(self.mav.parse_buffer(packet) or [])
            while self.pending:
                msg = self.pending.pop(0)
                self.messages.append(msg)
                if msg.get_type() == 'STATUSTEXT' and 'RFLEX' in msg.text:
                    print(msg.text, flush=True)
                if predicate(msg):
                    return msg
        recent = [m.text for m in self.messages if m.get_type() == 'STATUSTEXT'][-8:]
        raise AssertionError(f"Timed out. Recent status messages: {recent}")

    def command(self, cmd, *params):
        values = list(params) + [0] * (7 - len(params))
        self.mav.command_long_send(1, 1, cmd, 0, *values)
        return self.wait(lambda m: m.get_type() == 'COMMAND_ACK' and m.command == cmd).result

    def mode(self, value):
        return self.wait(lambda m: m.get_type() == 'HEARTBEAT' and m.custom_mode == value)

    def text(self, value):
        return self.wait(lambda m: m.get_type() == 'STATUSTEXT' and value in m.text)

    def parameter(self, name, value):
        self.mav.param_set_send(1, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)


def exercise(link, branch):
    gate = mav.MAV_CMD_USER_2
    setmode = mav.MAV_CMD_DO_SET_MODE
    ok = mav.MAV_RESULT_ACCEPTED
    link.wait(lambda m: m.get_type() == 'HEARTBEAT')
    assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
    assert link.command(setmode, 1, 31) != ok
    link.mav.request_data_stream_send(1, 1, mav.MAV_DATA_STREAM_ALL, 10, 1)
    link.wait(lambda m: m.get_type() == 'EKF_STATUS_REPORT' and m.flags & mav.EKF_POS_HORIZ_ABS, 45)
    link.mav.set_mode_send(1, 1, 4)
    link.mode(4)
    deadline = time.monotonic() + 60
    while link.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1) != ok:
        assert time.monotonic() < deadline, 'normal arming never succeeded'
        link.mode(4)
    link.mav.command_long_send(1, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0, 435, 0, 0, 0, 0, 0, 0)
    first = link.wait(lambda m: m.get_type() == 'AVAILABLE_MODES')
    # Check the entry exposed by the indexed MAVLink discovery interface.
    for index in range(first.number_modes, 0, -1):
        link.mav.command_long_send(1, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0, 435, index, 0, 0, 0, 0, 0)
        mode = link.wait(lambda m: m.get_type() == 'AVAILABLE_MODES' and m.mode_index == index)
        if mode.custom_mode == 31:
            break
    assert mode.mode_name == 'RFLEX' and mode.properties & mav.MAV_MODE_PROPERTY_NOT_USER_SELECTABLE
    print('PASS registration, disarmed gate and external mode rejection', flush=True)

    assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
    assert link.command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 3) == ok
    assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
    link.wait(lambda m: m.get_type() == 'GLOBAL_POSITION_INT' and m.relative_alt >= 2850, 35)
    # Complete takeoff and start a zero-velocity Guided segment.
    link.mav.set_position_target_local_ned_send(
        0, 1, 1, mav.MAV_FRAME_LOCAL_NED, 3527, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    link.mode(4)
    assert link.command(setmode, 1, 31) != ok
    link.parameter('RFLEX_MIN_AGL', 9)
    link.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == 'RFLEX_MIN_AGL' and m.param_value == 9)
    assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
    link.parameter('RFLEX_MIN_AGL', 0.25)
    link.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == 'RFLEX_MIN_AGL' and m.param_value == 0.25)
    assert link.command(gate, 1) == ok
    assert link.command(gate, 1) == ok
    print('PASS armed-ground, takeoff, direct airborne entry, low margin and window retry', flush=True)

    if branch == 'failsafe':
        link.send_heartbeats = False
        link.mode(9)
        assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
        print('PASS loss of GCS heartbeat during window led to LAND', flush=True)
        return

    if branch == 'margin':
        # Tighten the bound during the open window. The candidate must still be consumed.
        link.parameter('RFLEX_MIN_AGL', 9)
        link.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == 'RFLEX_MIN_AGL' and m.param_value == 9)
        link.parameter('SIM_ACC1_BIAS_X', 100)
        link.text('RFLEX rejected: pre-impact margin')
        link.parameter('SIM_ACC1_BIAS_X', 0)
        link.mode(4)
        assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
        print('PASS detected strong impact, rejected margin, remained Guided and consumed window', flush=True)
        return

    if branch == 'cancel':
        link.text('window closed: timeout')
        assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
        assert link.command(gate, 0) == ok
        assert link.command(gate, 1) == ok
        link.mav.rc_channels_override_send(1, 1, 1700, 0, 0, 0, 0, 0, 0, 0)
        link.text('window closed: pilot input')
        assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
        link.mav.rc_channels_override_send(1, 1, 0, 0, 0, 0, 0, 0, 0, 0)
        link.mode(4)
        assert link.command(gate, 0) == ok
        assert link.command(gate, 1) == ok
        link.mav.set_mode_send(1, 1, 9)
        link.mode(9)
        assert link.command(gate, 0) == ok
        assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
        print('PASS timeout, pilot override, explicit reset and LAND rejection', flush=True)
        return

    acc = 'SIM_ACC1_BIAS_X'
    gyr = 'SIM_GYR1_BIAS_X'
    if branch == 'combined':
        # A moderate force alone, then a rate change outside its pairing window.
        link.parameter(acc, 35)
        link.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == acc)
        link.parameter(acc, 0)
        link.mode(4)
        link.parameter(gyr, 5)
        link.wait(lambda m: m.get_type() == 'PARAM_VALUE' and m.param_id == gyr)
        link.parameter(gyr, 0)
        link.mode(4)
        assert not any(m.get_type() == 'STATUSTEXT' and 'RFLEX impact' in m.text for m in link.messages)
        assert link.command(gate, 0) == ok
        assert link.command(gate, 1) == ok
        link.mode(4)
    link.parameter(acc, 100 if branch == 'strong' else 35)
    if branch == 'combined':
        link.parameter(gyr, 5)
    link.text('RFLEX impact ' + branch)
    link.parameter(acc, 0)
    link.parameter(gyr, 0)
    link.mode(31)
    assert link.command(gate, 1) == mav.MAV_RESULT_DENIED
    link.mav.set_mode_send(1, 1, 9)
    link.mode(9)
    assert sum(m.get_type() == 'STATUSTEXT' and 'RFLEX impact' in m.text for m in link.messages) == 1
    print('PASS', branch, 'impact, custom_mode=31, one-shot latch and exit to LAND', flush=True)


def check_log(directory, branch):
    path, = (Path(directory) / 'logs').glob('*.BIN')
    reader = DFReader.DFReader_binary(str(path))
    decisions = []
    modes = []
    land_reasons = []
    while True:
        msg = reader.recv_match(type=['MODE', 'RFLX'])
        if msg is None:
            break
        if msg.get_type() == 'RFLX':
            decisions.append(msg)
        elif msg.ModeNum == 31:
            modes.append(msg.Rsn)
        elif msg.ModeNum == 9:
            land_reasons.append(msg.Rsn)
    expected = branch in ('strong', 'combined')
    assert modes == ([56] if expected else []), modes
    if branch in ('cancel', 'failsafe'):
        assert not decisions
        if branch == 'failsafe':
            assert 5 in land_reasons, land_reasons
    else:
        event, = decisions
        assert event.Branch == (2 if branch == 'combined' else 1)
        assert event.MOK == event.Entered == int(expected)
        assert 0 < event.MargUS < event.OnsetUS <= event.TimeUS
        print('DataFlash', event, 'RFLEX mode reasons', modes, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--case', choices=('strong', 'combined', 'cancel', 'margin', 'failsafe'), required=True)
    args = parser.parse_args()
    defaults = Path(__file__).resolve().parent / 'default_params' / 'copter.parm'
    with tempfile.TemporaryDirectory(prefix='rflex-') as directory, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))
        sock.settimeout(0.2)
        extra = Path(directory) / 'flat.parm'
        params = 'RFLEX_FLAT_HOME 1\nFRAME_CLASS 1\n'
        if args.case == 'failsafe':
            params += 'FS_GCS_ENABLE 5\nFS_GCS_TIMEOUT 2\n'
        extra.write_text(params)
        command = [str(args.binary.resolve()), '--model', '+', '--speedup', '2', '--defaults', f'{defaults},{extra}',
                   '--serial0', f'udpclient:127.0.0.1:{sock.getsockname()[1]}', '--serial1', 'none', '--serial2', 'none']
        with (Path(directory) / 'sitl.log').open('w+') as log, subprocess.Popen(
                command, cwd=directory, stdout=log, stderr=subprocess.STDOUT) as process:
            try:
                link = Link(sock)
                exercise(link, args.case)
                for _ in range(4):
                    link.wait(lambda m: m.get_type() == 'HEARTBEAT')
            finally:
                process.terminate()
                try:
                    process.wait(5)
                except subprocess.TimeoutExpired:
                    process.kill()
        check_log(directory, args.case)


if __name__ == '__main__':
    main()
