"""Pure ARM CPU test with HAL/CAN/manager stubs, not target-board SimTest.
Requires arm-none-eabi-gcc on PATH, unicorn and pyelftools.
Optional M2006_TEST_PYTHONPATH points at a separate Python dependency directory.
"""
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys

if os.environ.get('M2006_TEST_PYTHONPATH'):
    sys.path.insert(0, os.environ['M2006_TEST_PYTHONPATH'])
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC

root = Path(__file__).resolve().parents[2]
test = root / 'tests/M2006'
out = root / 'build/M2006CPU'
out.mkdir(parents=True, exist_ok=True)
ld = out / 'test.ld'
ld.write_text('''ENTRY(main)
MEMORY { FLASH (rx) : ORIGIN = 0x10000, LENGTH = 1M
         RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 1M }
SECTIONS { .text : { *(.text*) *(.rodata*) } > FLASH
 .data : { *(.data*) } > RAM
 .bss : { *(.bss*) *(COMMON) } > RAM
 .ARM.exidx : { *(.ARM.exidx*) } > FLASH }
''', encoding='ascii')
gcc = shutil.which('arm-none-eabi-gcc')
if not gcc:
    raise SystemExit('arm-none-eabi-gcc missing from PATH')
elf_path = out / 'm2006_test.elf'
sources = ['tests/M2006/m2006_test.c', 'tests/M2006/test_syscalls.c',
           '00ProjectRoot/1_Devices/M2006/m2006.c',
           '00ProjectRoot/4_Application/M2006/m2006_app.c',
           '00ProjectRoot/4_Application/MotorManager/motor_config.c']
includes = ['tests/M2006/stubs', '00ProjectRoot/1_Devices/M2006',
            '00ProjectRoot/4_Application/M2006', '00ProjectRoot/4_Application/MotorManager']
subprocess.run([gcc, '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft', '-nostartfiles',
                '-ffunction-sections', '-fdata-sections',
                *['-I'+str(root/p) for p in includes],
                *[str(root/p) for p in sources], '-T'+str(ld),
                '-Wl,--gc-sections', '--specs=nosys.specs', '-lm', '-o', str(elf_path)], check=True)
cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
for start in [0x10000, 0x20000000, 0x30000000]:
    cpu.mem_map(start, 0x100000)
with elf_path.open('rb') as stream:
    elf = ELFFile(stream)
    for segment in elf.iter_segments():
        if segment['p_type'] == 'PT_LOAD' and segment['p_filesz']:
            cpu.mem_write(segment['p_vaddr'], segment.data())
    symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
cpu.reg_write(UC_ARM_REG_SP, 0x200ffff0)
cpu.reg_write(UC_ARM_REG_LR, 0x30000001)
cpu.emu_start(symbols['main'] | 1, 0x30000000, count=30000000)
if cpu.reg_read(UC_ARM_REG_PC) != 0x30000000:
    raise SystemExit('CPU did not return within instruction budget')
def read(name):
    return struct.unpack('<I', cpu.mem_read(symbols[name], 4))[0]
passed, failed, line = [read(n) for n in ['tests_passed', 'tests_failed', 'first_failure_line']]
print(f'M2006 CPU: {passed} PASS, {failed} FAIL; first_failure_line={line}')
print('HAL/CAN/manager stubs only. No real CAN traffic, board tests or motor motion.')
raise SystemExit(1 if failed else 0)
