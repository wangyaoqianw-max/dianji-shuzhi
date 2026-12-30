from pathlib import Path

root = Path('scope_tools/query_logs/f06_boundary_bench')
before = (root / 'before.bin').read_bytes()
after = (root / 'readback.bin').read_bytes()
hex_file = Path('03_my_demo/03_firmware/G431_FOC/MDK-ARM/F06_boundary_build/G431_FOC.hex')
base = 0
count = 0
for line in hex_file.read_text().splitlines():
    data = bytes.fromhex(line[1:])
    if sum(data) % 256:
        raise RuntimeError('HEX checksum')
    address = int.from_bytes(data[1:3], 'big')
    if data[3] == 4:
        base = int.from_bytes(data[4:6], 'big') << 16
    elif data[3] == 0:
        start = base + address - 0x08000000
        if start < 0 or after[start:start + data[0]] != data[4:4 + data[0]]:
            raise RuntimeError('HEX readback mismatch')
        count += data[0]
if before[-4096:] != after[-4096:]:
    raise RuntimeError('calibration pages changed')
print('verified HEX bytes', count, 'and unchanged calibration pages')
