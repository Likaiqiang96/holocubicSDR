# HoloCubicSDR

在 HoloCubic（ESP32-PICO-D4 + ST7789 240×240）上实时显示 2.4 GHz 频谱与瀑布图。

Real-time 2.4 GHz spectrum + waterfall on the HoloCubic ESP32 handheld, running
the receiver straight off the WiFi PHY (no external SDR chip).

![HoloCubic 屏幕实拍](docs/screen.jpg)

- 后端来自 [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr) 的 ESP32 RF 捕获
  （寄存器级 I/Q dump + PHY 调谐），去掉了 UART 突发协议，改成板内
  `capture → FFT → 显示` 闭环。
- 显示 / 命令行 / 测量逻辑是本仓库新增的：`firmware/main/holo_app.c`。
- 2048 点 FFT，16 / 40 / 80 MS/s 三档采样率，约 22 fps。
- 默认 **2440 MHz / 40 MS/s**：采集与显示都是 **2420–2460 MHz**（40 MHz 全带宽），
  正好是 2.4 GHz 最拥挤的一段；要看 2400–2480 全段用 `r 80` + `v 80`，也可以用 `v` 在 40 MHz 内再放大。
- 串口命令行可调中心频率、采样率、增益、色阶，并导出频谱数值。
- 内置蓝牙/突发观察模式：80 MS/s 全 ISM 带宽，约 190 次采集/秒，突发瀑布显示在下 1/3 屏。

## 硬件

| 项目 | 说明 |
|---|---|
| MCU | ESP32-PICO-D4，4 MB SPI flash（GD25Q32），DIO / 40 MHz |
| 屏幕 | ST7789 240×240 SPI：MOSI=23 SCLK=18 DC=2 RST=4 BL=5（低电平点亮），无 CS |
| 串口 | 板载 CP2102（`10c4:ea60`），UART0 115200 |
| 射频 | ESP32 内置 2.4 GHz 收发器，RX-only，采样率最高 80 MS/s |

屏幕必须 **SPI mode 3**、`MADCTL=0x08`（BGR，不带 MX），否则黑屏或整屏镜像——
这是本项目最费时间的一个坑，详见 [docs/NOTES.md](docs/NOTES.md)。

## 目录

```
holocubicSDR/
  env.sh                 # IDF 环境（source 后使用）
  firmware/              # ESP-IDF 5.4.5 工程（esp-sdr 副本 + HoloCubic 改造）
    main/holo_app.c      # 采集 / FFT / 频谱 / 瀑布 / 串口命令行
    main/holo_display.c  # ST7789 SPI 驱动（VSPI，mode 3）
    main/sdr_backend.h   # 本地捕获 + 频率/增益接口
    main/targets/esp32/receiver.c  # esp-sdr RF 后端 + 本地接口实现
  tools/a33cam/          # 串口日志 / 抓屏 / USB reset 小工具（交叉编译到 ARM）
  docs/                  # 设计笔记与截图
```

`toolchain/`（ESP-IDF、Xtensa GCC、ninja、python venv）不入库，按下面步骤自备。

## 编译

需要 **ESP-IDF v5.4.5**、**xtensa-esp-elf GCC 14.2**、ninja 和 IDF 的 python 环境。
推荐目录布局（与 `env.sh` 的默认值一致）：

```
toolchain/
  esp-idf/                     # ESP-IDF 源码
  espressif/                   # IDF_TOOLS_PATH
    tools/xtensa-esp-elf/.../  # Xtensa 工具链
    tools/ninja/...
    python_env/idf5.4_py3.13_env/
```

```bash
source ./env.sh
cd firmware
$IDFPY $IDF_PATH/tools/idf.py set-target esp32   # 首次
$IDFPY $IDF_PATH/tools/idf.py build              # 产物 build/esp_sdr.bin
```

如果你已经装好 IDF，先把 `IDF_PATH` / `IDF_TOOLS_PATH` 导出再 source `env.sh` 即可。
注意 `idf.py` 必须用 IDF 的 venv python 跑，否则会缺 `click`。

## 烧录

只烧 3 个文件（本工程没有 otadata / boot_app0）：

```bash
FW=firmware/build
python -m esptool --chip esp32 -p /dev/ttyUSB0 -b 460800 \
  --before default_reset --after hard_reset \
  write_flash --flash_mode dio --flash_freq 40m --flash_size 4MB \
  0x1000 $FW/bootloader/bootloader.bin \
  0x8000 $FW/partition_table/partition-table.bin \
  0x10000 $FW/esp_sdr.bin
```

也可以走串口桥远程烧录（把一块 Linux 板子当 USB-serial → TCP 网关时，
桥端跑任意 TCP↔串口 透传，esptool 原生支持 `socket://`）：

```bash
# 桥端：serialbridge /dev/ttyUSB0 4002
python -m esptool --chip esp32 -p socket://<bridge-ip>:4002 -b 460800 \
  --before no_reset --after no_reset \
  write_flash --flash_mode dio --flash_freq 40m --flash_size 4MB \
  0x1000 $FW/bootloader/bootloader.bin \
  0x8000 $FW/partition_table/partition-table.bin \
  0x10000 $FW/esp_sdr.bin
```

注意桥在客户端连接时通常会复位进下载模式，所以远程读运行日志不要用桥，
用 `tools/a33cam/slog`（它只清 DTR/RTS，不主动复位）。

> CP2102 有时会被内核绑到 `cdc_acm`（`/dev/ttyACM0`），那种状态下读取永远是 0 字节；
> 重新插拔让它走 `cp210x`（`/dev/ttyUSB0`）即可。判断方法：
> `readlink -f /sys/bus/usb/devices/<dev>:1.0/driver`。

## 屏幕布局

```
y   0..21    状态栏：
              2440M 80M/S 22FPS        G56 / AGC
              PK 2442.3 +57DB  CLP NF 0  HLD
y  22..111   频谱（90 px，默认整个 2400–2480 段）
y 112..239   瀑布（128 px，新数据在顶部，约 22 行/s）
```

- `PK`：峰值频率与高出局部底噪的 dB
- `CLP`：最近有采集因 ADC 削顶被丢弃。靠近强 WiFi 源时增益会被**自动下调**：
  一帧里至少 16 个样本触顶才算削顶，命中就立即降 4 dB（严重时 8 dB），约 1 s 内收敛；
  安静 10 s 后每 4 s 回升 1 dB
- `NF`：本帧 10% 分位参考电平（power code，单位 = 20·log10(power)）。
  宽屏（80 MS/s）下是 95% 分位往下 60 dB 的标尺底
- 宽屏模式里整段跨度接近 80 dB（模拟滤波器两端陡降 + 中间强 WiFi），所以用固定的
  60 dB 量程；中间信道强时会顶到色阶上限，想看细节可以 `r 40` + `f 2437`
- `HLD`：max-hold 开；`G56` / `AGC`：手动增益码 / 硬件 AGC

### 蓝牙 / 突发观察模式（`t`）

![蓝牙突发瀑布](docs/bt.jpg)

```
y   0..21     BT 2440M 80M/S          83FR/S
              HITS 93   12/S
y  22..111    80 MS/s 全 ISM 频谱（2400–2480 MHz）
y 112..199    瀑布（88 px，和普通模式一样滚动）
y 200..239    信道竖线（下 1/6，40 px）：
              79 根竖线 = 2402–2480 的 79 个 1 MHz 信道，
              亮起/高度表示该信道最近有信号（约 2 s 衰减），
              BLE 广播信道 2402/2426/2462 为琥珀色
```

- 进入后自动切到 **80 MS/s、中心 2440 MHz**、增益 60；离开时恢复原来的频率/采样率/增益。
- 屏幕按 **约 22 fps** 刷新（和普通模式一样，主瀑布正常滚动）；采集循环在两次重绘之间
  尽量多跑，实测 **约 82 次采集/秒**。如果放弃平滑显示可以到 190 次/秒，但整屏只有 6.7 fps，
  看起来像"卡住"，所以默认选择前者。
- 每次采集做突发检测：取最强 bin，算它相对 **±2 MHz 窗口内功率中位数** 的比值，
  超过阈值（默认 12 dB，`t <db>` 可调）就把该 1 MHz 信道点亮在突发瀑布上。
- 检测用**线性功率**而不是 dB 码：80 MS/s 下单 bin 噪声只有 1–2 LSB，
  20·log10 会被量化成 6 dB 一档，用 dB 判据会每帧都“检测到峰”。
- 削顶帧直接丢弃；DC/LO 泄漏（2440 MHz 中心）不参与检测。

**能看到什么**：BLE 广播/连接事件（间隔 ≥ 7.5 ms）会以孤立亮点出现，位置就在其信道；
经典蓝牙 1600 跳/秒远超采集率（约 190 次/秒），只能看到“全信道随机占用的散点”，
无法还原跳频序列。另外本机环境 WiFi 占满了 2.4 GHz，阈值偏低时检测到的多数是 WiFi 突发。

## 频率对照

![屏幕频率对照](docs/freq-map.png)

默认 2440 MHz / 40 MS/s 时，屏幕横轴 = 2420–2460 MHz，**1 MHz = 6 px**
（1 px = 167 kHz，FFT 2048 点 → 每个 bin 19.5 kHz）。

| 频率 | 含义 |
|---|---|
| 2400 / 2480 | 80 MS/s 采样带宽的两端，不是信道 |
| 2402 / 2426 / 2462 | BLE 广播信道 37 / 38 / 39（BT 模式里是琥珀色竖线） |
| 2412 – 2472，步进 5 MHz | WiFi ch1 – ch13 的信道中心 |
| 2402 – 2480，步进 1 MHz | 79 个蓝牙信道 |
| 2440 | 本振 / DC 位置，数据已剔除，只用虚线标记 |

纵轴：上方 22 px 状态栏、中间 90 px 频谱、下方 128 px 瀑布（新数据在顶部）。
## 串口命令行（UART0，115200）

```bash
# 任意串口终端，例如：
picocom -b 115200 /dev/ttyUSB0
# 或者用 tools/a33cam/slog（会先清 DTR/RTS，可选复位）：
tools/a33cam/slog /dev/ttyUSB0 12 boot 115200 "f ch11;p;z"
```

| 命令 | 说明 |
|---|---|
| `f <mhz>` | 中心频率（2400–2500 MHz） |
| `f up` / `f dn` | ±5 MHz |
| `f ch1/ch6/ch11/ch13` | 2412 / 2437 / 2462 / 2472 MHz |
| `r 16/40/80` | 采样率（MS/s） |
| `v <10-80>` | 显示视窗宽度（MHz），默认 40（= 全带宽）；不能超过当前采样率 |
| `g hw` / `g <0-81>` | 硬件 AGC / 手动增益码 |
| `d <10-100>` | 显示动态范围 dB（默认 45） |
| `m` | max-hold 开关 |
| `z` | 冻结画面（拍照 / 判读用），再发一次恢复 |
| `t` / `t on` / `t off` | 进入 / 退出蓝牙突发观察模式 |
| `t <3-40>` | 设置突发检测阈值（dB，默认 12） |
| `p` | 打印 24 段频谱（每段峰值，dB above floor） |
| `i` | 参数与统计 |
| `h` | 帮助 |

每 2 s 一行运行日志：

```
[sdr] fps=22 capfail=0 clipped=4 F=2437M R=40M pk=2440.4M snr=14dB nf=6 min=1 max=61 heap=101092
```

## 信号处理：为什么画面能看

原始频谱被接收机自己的模拟响应支配：一条横跨整个 40 MHz、约 30 dB 的“圆丘”，
再加上芯片 PHY 每隔几帧整体改一次增益（实测底噪在 33↔49 dB 之间跳）。
直接用自动对比度会把底噪当信号刷满屏。现在的处理链：

1. **2048 点 Hann 窗 FFT**，`spectrum_fft_poll` + `spectrum_power_code`（esp-sdr）。
2. **3 次采集功率平均**（`AVG_CAPTURES=3`），噪声方差降约 4.8 dB。
3. **每帧减 10% 分位参考电平**：common-mode 增益跳变在同一帧内消掉。
4. **每列 min-tracking 噪声基线**：跟上底噪形状，把模拟滤波器的圆丘从画面里去掉。
5. **DC / LO 泄漏列不参与峰值检测**；ADC 削顶的帧直接丢弃（会污染整个带）。
6. **自动增益回退**：靠近强 2.4 GHz 发射源时削顶会变成连续事件，若只是丢帧画面会卡住。
   一帧里至少 16 个样本触顶才判为削顶；命中立即降 4 dB（每帧削顶样本很多时 8 dB，速率限制
   约 12 次/秒），所以从"开始大流量"到画面稳定约 1 s；安静 10 s 后每 4 s 回升 1 dB。

细节和踩坑记录见 [docs/NOTES.md](docs/NOTES.md)。

## 工具（tools/a33cam）

交叉编译的静态 ARM 小工具，用来远程看屏幕和读串口：

| 工具 | 用途 |
|---|---|
| `cap` | V4L2 mmap MJPEG 抓帧（兼容内核 3.4 的旧 ioctl 结构体） |
| `ctl2` | 设置摄像头控制项（旧内核用 `VIDIOC_S_EXT_CTRLS`） |
| `slog` | 串口日志：先清 DTR/RTS，可选 `boot` 复位、`;` 分隔多条命令 |
| `usbreset` | 单设备 `USBDEVFS_RESET`，救卡住的 CP2102 |

```bash
cd tools/a33cam && make
```

## 致谢 / License

- RF 后端与 FFT / 功率量化：[ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)（GPL-3.0）
- FFT 复数内核：[espressif/esp-dsp](https://github.com/espressif/esp-dsp)（MIT）

本仓库整体按 **GPL-3.0** 发布，见 [LICENSE](LICENSE)。
