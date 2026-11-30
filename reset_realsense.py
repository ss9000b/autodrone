#!/usr/bin/env python3
"""
RealSense D435i (8086:0b3a) 768 잠금(control_transfer index: 768, errno: 11) 자동 해제 스크립트.

기존 UVC 제어 파이프(Interface 0, index: 768)가 잠겼을 때 librealsense의 query_devices()는
768 에러로 실패하여 initial_reset까지 도달하지 못합니다.
이 스크립트는 잠긴 UVC 파이프(index: 768)를 완전히 우회하여, D435i의 전용 Vendor-Specific
HWMonitor Bulk 파이프(Interface 4, bInterfaceClass=0xff)로 직접 24바이트 하드웨어 재부팅
명령(HWRST, opcode 0x20)을 전송해 USB 케이블을 뺐다 꽂은 것과 동일하게 카메라 칩을 재부팅합니다.
"""

import ctypes
import fcntl
import glob
import os
import struct
import time

# 64-bit Linux usbdevfs ioctl 상수
USBDEVFS_BULK = 0xC0185502
USBDEVFS_CLAIMINTERFACE = 0x8004550F
USBDEVFS_RELEASEINTERFACE = 0x80045510
USBDEVFS_RESET = 0x5514
USBDEVFS_CLEAR_HALT = 0x80045515
USBDEVFS_IOCTL = 0xC0105512
USBDEVFS_DISCONNECT = 0x5516


class UsbdevfsBulkTransfer(ctypes.Structure):
    _fields_ = [
        ('ep', ctypes.c_uint),
        ('len', ctypes.c_uint),
        ('timeout', ctypes.c_uint),
        ('data', ctypes.c_void_p),
    ]


class UsbdevfsIoctl(ctypes.Structure):
    _fields_ = [
        ('ifno', ctypes.c_int),
        ('ioctl_code', ctypes.c_int),
        ('data', ctypes.c_void_p),
    ]


def find_realsense_sysfs():
    for vpath in glob.glob('/sys/bus/usb/devices/*/idVendor'):
        try:
            with open(vpath) as f:
                if f.read().strip().lower() != '8086':
                    continue
            dev_dir = os.path.dirname(vpath)
            with open(os.path.join(dev_dir, 'busnum')) as f:
                bus = int(f.read().strip())
            with open(os.path.join(dev_dir, 'devnum')) as f:
                dev = int(f.read().strip())
            return dev_dir, bus, dev
        except OSError:
            continue
    return None, None, None


def find_hwmonitor_bulk_ep(dev_dir: str):
    """D435i의 Vendor-Specific (0xff) 인터페이스 번호와 Bulk OUT 엔드포인트 주소를 찾습니다."""
    for if_dir in sorted(glob.glob(f'{dev_dir}:*')):
        cls_file = os.path.join(if_dir, 'bInterfaceClass')
        ifnum_file = os.path.join(if_dir, 'bInterfaceNumber')
        if not (os.path.exists(cls_file) and os.path.exists(ifnum_file)):
            continue
        try:
            with open(cls_file) as f:
                if f.read().strip().lower() != 'ff':
                    continue
            with open(ifnum_file) as f:
                ifnum = int(f.read().strip(), 16)
            for ep_dir in sorted(glob.glob(os.path.join(if_dir, 'ep_*'))):
                addr_file = os.path.join(ep_dir, 'bEndpointAddress')
                attr_file = os.path.join(ep_dir, 'bmAttributes')
                with open(addr_file) as f:
                    addr = int(f.read().strip(), 16)
                with open(attr_file) as f:
                    attr = int(f.read().strip(), 16)
                # Bulk(0x02) & OUT(bit 7 == 0)
                if (attr & 0x03) == 0x02 and (addr & 0x80) == 0x00:
                    return ifnum, addr
        except OSError:
            continue
    return 4, 0x01


def hardware_reset_realsense() -> bool:
    dev_dir, bus, old_dev = find_realsense_sysfs()
    if not dev_dir:
        print('[realsense_reset] 연결된 RealSense 카메라(8086)를 찾을 수 없습니다.')
        return False

    usb_path = f'/dev/bus/usb/{bus:03d}/{old_dev:03d}'
    ifnum, ep_out = find_hwmonitor_bulk_ep(dev_dir)
    print(f'[realsense_reset] D435i 감지 ({usb_path}, IF={ifnum}, EP_OUT=0x{ep_out:02x}) -> HWRST(0x20) 칩 재부팅 전송 중...')

    try:
        fd = os.open(usb_path, os.O_RDWR)
    except OSError as e:
        print(f'[realsense_reset] {usb_path} 열기 실패: {e}')
        return False

    sent_hwrst = False
    try:
        # 1) HWMonitor 인터페이스(IF 4)만 커널 드라이버 분리 및 점유 (UVC 인터페이스 0..3 은 건드리지 않음)
        disc = UsbdevfsIoctl(ifno=ifnum, ioctl_code=USBDEVFS_DISCONNECT, data=0)
        try:
            fcntl.ioctl(fd, USBDEVFS_IOCTL, disc)
        except OSError:
            pass

        c_if = ctypes.c_uint(ifnum)
        fcntl.ioctl(fd, USBDEVFS_CLAIMINTERFACE, c_if)

        c_ep = ctypes.c_uint(ep_out)
        try:
            fcntl.ioctl(fd, USBDEVFS_CLEAR_HALT, c_ep)
        except OSError:
            pass

        # 2) Intel RealSense D4 ASIC 하드웨어 재부팅 패킷 (Opcode 0x20 = HWRST)
        pkt = struct.pack('<HHIIIII', 0x0014, 0xCDAB, 0x20, 0, 0, 0, 0)
        buf = ctypes.create_string_buffer(pkt, len(pkt))
        bulk = UsbdevfsBulkTransfer(
            ep=ep_out,
            len=len(pkt),
            timeout=1000,
            data=ctypes.addressof(buf),
        )
        fcntl.ioctl(fd, USBDEVFS_BULK, bulk)
        sent_hwrst = True
        print('[realsense_reset] ✓ HWRST(0x20) 하드웨어 재부팅 명령 전송 성공!')
        try:
            fcntl.ioctl(fd, USBDEVFS_RELEASEINTERFACE, c_if)
        except OSError:
            pass
    except OSError as e:
        print(f'[realsense_reset] Bulk HWRST 전송 실패({e}) -> USBDEVFS_RESET 폴백 수행')
        try:
            fcntl.ioctl(fd, USBDEVFS_RESET, 0)
        except OSError:
            pass
    finally:
        try:
            os.close(fd)
        except OSError:
            pass

    # 3) 카메라 칩이 재부팅되어 새로운 USB 장치 번호(devnum)로 재인식될 때까지 대기 (최대 8초)
    if sent_hwrst:
        print('[realsense_reset] 카메라 재부팅 및 USB 재연결 대기 중...')
        deadline = time.time() + 8.0
        reconnected = False
        while time.time() < deadline:
            time.sleep(0.5)
            _, new_bus, new_dev = find_realsense_sysfs()
            if new_dev is not None and new_dev != old_dev:
                print(f'[realsense_reset] ✓ 카메라 USB 재연결 확인 (/dev/bus/usb/{new_bus:03d}/{new_dev:03d}) — 뎁스 모듈 부팅 대기(5.0초)...')
                reconnected = True
                break
        if not reconnected:
            print('[realsense_reset] 대기 완료 — 뎁스 모듈 부팅 대기(5.0초)...')
        # FW 5.17.3.10 은 USB 재인식 후 내부 Depth 모듈(Unit 3, index 768) 자체 부팅에 약 4.5초가 소요됨
        time.sleep(5.0)
    else:
        time.sleep(4.0)

    return True


if __name__ == '__main__':
    hardware_reset_realsense()
