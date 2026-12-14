"""Verify the build reserves both PID sectors and emits no code/data into them."""
from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
stem = 'NEUQ_STM32F407VET6_Opensource_Library'
project = ET.parse(root/'MDK-ARM'/f'{stem}.uvprojx')
# IROM 描述器件总 Flash（F407VE = 512 KB），调试器/下载算法按它工作；
# 真正约束代码落点的是 Keil 的 OCR_RVCT4 片上 ROM 区（0x08000000..0x0803FFFF）。
# 两者都必须从 0x08000000 开始，但只有 OCR_RVCT4 不能越过 PID 扇区。
# 最终仍以 HEX 实际地址为准（下方逐条记录检查）。
for tag in ('IROM', 'OCR_RVCT4'):
    regions = project.findall(f'.//{tag}')
    assert regions, f'{tag} missing'
    for region in regions:
        start = int(region.findtext('StartAddress'), 0)
        size = int(region.findtext('Size'), 0)
        assert start == 0x08000000, f'{tag} must start at 0x08000000'
        if tag == 'OCR_RVCT4':
            assert size <= 0x40000, 'PID sectors overlap program region'
base = highest = count = 0
for line in (root/'MDK-ARM'/stem/f'{stem}.hex').read_text().splitlines():
    record = bytes.fromhex(line.removeprefix(':'))
    assert sum(record)%256 == 0 and len(record) == record[0]+5
    length = record[0]
    offset = int.from_bytes(record[1:3], 'big')
    kind = record[3]
    if kind == 4:
        base = int.from_bytes(record[4:6], 'big') << 16
    elif kind == 2:
        base = int.from_bytes(record[4:6], 'big') << 4
    elif kind == 0 and length:
        address = base+offset
        assert 0x08000000 <= address and address+length <= 0x08040000, f'Unexpected HEX data at {address:#x}'
        count += length
        highest = max(highest, address+length-1)
assert count
print(f'PASS firmware {count} bytes, last address {highest:#010x}; PID sectors 0x08040000..0x0807ffff excluded')
