#!/usr/bin/env python3
"""Writes ws_sio_echo.ws, a 64 KiB WonderSwan program for the link proof.

It switches the serial port on at 38400 baud, then forever sends a counting
byte whenever the send buffer is empty, and keeps the last byte it received
at 0000:0100 and a count of bytes received at 0000:0102.

    python3 make_echo_rom.py /abs/path/ws_sio_echo.ws
"""
import sys

CODE = bytes([
    0xFA,                    # cli
    0x31, 0xC0,              # xor ax, ax
    0x8E, 0xD8,              # mov ds, ax
    0xB0, 0xC0,              # mov al, 0xC0      ; port on, 38400 baud
    0xE6, 0xB3,              # out 0xB3, al
    # loop:
    0xE4, 0xB3,              # in al, 0xB3
    0xA8, 0x04,              # test al, 4        ; send buffer empty?
    0x74, 0x06,              # jz skip
    0xFE, 0xC3,              # inc bl
    0x88, 0xD8,              # mov al, bl
    0xE6, 0xB1,              # out 0xB1, al
    # skip:
    0xE4, 0xB3,              # in al, 0xB3
    0xA8, 0x01,              # test al, 1        ; byte received?
    0x74, 0xEE,              # jz loop
    0xE4, 0xB1,              # in al, 0xB1
    0xA2, 0x00, 0x01,        # mov [0x0100], al
    0xFF, 0x06, 0x02, 0x01,  # inc word [0x0102]
    0xEB, 0xE3,              # jmp loop
])

rom = bytearray(b"\xFF" * 0x10000)
rom[0:len(CODE)] = CODE
# Header, the last 16 bytes: jmp far F000:0000, then a mono cartridge of
# 1 Mbit with no save.
hdr = bytes([0xEA, 0x00, 0x00, 0x00, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00,
             0x00, 0x00, 0x04, 0x00])
rom[-16:-16 + len(hdr)] = hdr
csum = sum(rom[:-2]) & 0xFFFF
rom[-2] = csum & 0xFF
rom[-1] = csum >> 8
open(sys.argv[1], "wb").write(rom)
