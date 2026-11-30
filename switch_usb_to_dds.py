#!/usr/bin/env python3
"""
Pixhawk 6C Mini가 USB-C(/dev/ttyACM0)로 라즈베리파이에 연결되었을 때,
외부 라이브러리(pymavlink/pyserial) 없이 표준 라이브러리만으로
Pixhawk의 /dev/ttyACM0 포트를 uxrce_dds_client(ROS 2 DDS 브리지) 모드로 자동 전환합니다.
"""

import os
import select
import struct
import sys
import termios
import time


def crc_accumulate(byte_val: int, crc: int) -> int:
    tmp = byte_val ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def mavlink_crc(data: bytes, crc_extra: int) -> int:
    crc = 0xFFFF
    for b in data:
        crc = crc_accumulate(b, crc)
    crc = crc_accumulate(crc_extra, crc)
    return crc


def build_heartbeat(seq: int = 0) -> bytes:
    payload = struct.pack('<IBBBBB', 0, 6, 8, 0, 0, 3)
    header = struct.pack('<BBBBBB', 0xFE, len(payload), seq & 0xFF, 255, 190, 0)
    crc = mavlink_crc(header[1:] + payload, 50)
    return header + payload + struct.pack('<H', crc)


def build_serial_control(cmd: bytes, seq: int = 1) -> bytes:
    chunk = cmd[:70]
    padded = chunk + b'\x00' * (70 - len(chunk))
    payload = struct.pack('<IHBBB70s', 0, 0, 10, 6, len(chunk), padded)
    header = struct.pack('<BBBBBB', 0xFE, len(payload), seq & 0xFF, 255, 190, 126)
    crc = mavlink_crc(header[1:] + payload, 220)
    return header + payload + struct.pack('<H', crc)


def configure_raw_serial(fd: int, baud: int = 921600):
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    speed = getattr(termios, f'B{baud}', termios.B115200)
    attrs[4] = speed
    attrs[5] = speed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def read_available(fd: int, timeout: float = 0.5) -> bytes:
    buf = bytearray()
    end = time.time() + timeout
    while time.time() < end:
        rem = max(0.01, end - time.time())
        r, _, _ = select.select([fd], [], [], rem)
        if not r:
            break
        try:
            chunk = os.read(fd, 4096)
            if not chunk:
                break
            buf.extend(chunk)
        except OSError:
            break
    return bytes(buf)


def has_xrce_frame(data: bytes) -> bool:
    # uxrce_dds_client HDLC 프레임은 0x7E ('~') 뒤에 세션ID(0x00, 0x80, 0x81)가 옵니다.
    return (
        b'\x7e\x00' in data
        or b'\x7e\x81' in data
        or b'\x7e\x80' in data
    ) and b'nsh>' not in data


def switch_usb_to_dds(dev: str = '/dev/ttyACM0', baud: int = 921600) -> bool:
    if not os.path.exists(dev):
        print(f'[usb_dds] {dev} 장치가 없습니다.')
        return False

    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure_raw_serial(fd, baud)

        # 1. 이미 uxrce_dds_client가 /dev/ttyACM0에서 돌고 있는지 확인 (최대 2.0초 대기)
        initial = read_available(fd, timeout=2.0)
        if has_xrce_frame(initial):
            print(f'[usb_dds] ✓ {dev} 에서 이미 uxrce_dds_client 신호(0x7E)가 정상 동작 중입니다.')
            return True

        # 2. 백그라운드 전환 스크립트 생성 및 실행
        cmds = [
            b'echo "usleep 300000" > /fs/microsd/usb_dds.sh\n',
            b'echo "mavlink stop-all" >> /fs/microsd/usb_dds.sh\n',
            b'echo "uxrce_dds_client stop" >> /fs/microsd/usb_dds.sh\n',
            f'echo "uxrce_dds_client start -t serial -d {dev} -b {baud}" >> /fs/microsd/usb_dds.sh\n'.encode(),
            b'sh /fs/microsd/usb_dds.sh &\n',
            b'exit\n',
        ]

        os.write(fd, b'\r\r\r')
        time.sleep(0.5)
        os.write(fd, b'\r\n')
        resp = read_available(fd, timeout=0.5)

        if b'nsh>' in resp:
            print(f'[usb_dds] {dev} NuttX 쉘(nshterm) 접속 성공 -> uxrce_dds_client 전환 중...')
            for c in cmds:
                os.write(fd, c)
                time.sleep(0.12)
                read_available(fd, timeout=0.05)
        else:
            print(f'[usb_dds] {dev} MAVLink SERIAL_CONTROL로 uxrce_dds_client 전환 명령 전송 중...')
            seq = 0
            os.write(fd, build_heartbeat(seq))
            seq += 1
            time.sleep(0.15)
            os.write(fd, build_serial_control(b'\n', seq))
            seq += 1
            time.sleep(0.15)
            for c in cmds:
                os.write(fd, build_serial_control(c, seq))
                seq += 1
                time.sleep(0.12)

        # usb_dds.sh 가 mavlink stop-all 및 uxrce_dds_client start 를 완료할 때까지 충분히 대기 (2.0초)
        time.sleep(2.0)
        configure_raw_serial(fd, baud)
        after = read_available(fd, timeout=2.0)
        if has_xrce_frame(after):
            print(f'[usb_dds] ✓ {dev} 포트 uxrce_dds_client 전환 및 신호(0x7E) 확인 완료!')
            return True

        if len(initial) == 0 and len(resp) == 0 and len(after) == 0:
            print(f'[usb_dds] ⚠ {dev} 포트에서 신호가 없습니다. 픽스호크 USB-C 케이블을 한 번 뺐다 꽂아주세요!')
            return False

        print(f'[usb_dds] 전환 명령 전송 완료 (수신 바이트: {len(after)}B)')
        return True
    finally:
        os.close(fd)


if __name__ == '__main__':
    device = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
    baudrate = int(sys.argv[2]) if len(sys.argv) > 2 else 921600
    switch_usb_to_dds(device, baudrate)
