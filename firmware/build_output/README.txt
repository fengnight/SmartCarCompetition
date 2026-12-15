firmware/build_output —— 预编译的烧录文件
==========================================

E04_pwm_demo.hex   直接烧录用（WCHISPTool 或 MounRiver 都能打开）
E04_pwm_demo.elf   带符号的固件，调试/查看变量用
E04_pwm_demo.map   内存分布（哪个变量在哪个地址、占多大）
build.log          编译日志（FLASH/RAM 占用）

编译环境：MounRiver Studio 2 自带 RISC-V GCC 8.2.0
编译结果：0 warning / 0 error
          FLASH 99,920 B / 256 KB (38.1%)
          RAM   32,248 B / 63 KB  (50.0%)

注意：
- 这个 hex 对应 VisionTrack 当前源码（含默认参数）。
- 改过 config.h / control.c / params.c 后，需要重新编译才会生效。
