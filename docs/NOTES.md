# 设计与踩坑笔记

记录 HoloCubicSDR 里几个“不写下来一定会再踩一次”的点。

## 1. ST7789 面板

- **必须 SPI mode 3**。TFT_eSPI 对 ST7789 强制 `SPI_MODE3`（源码注释：
  “Some ST7789 boards do not work with Mode 0”）。用 mode 0 时背光灯会亮，
  但面板完全不认时钟，表现为整屏黑。
- **`MADCTL` 不能用 MX**。HoloCubic_Base 的 rotation 4 对应 `MADCTL=0x48`
  （MX|BGR），在本面板上会让整屏左右镜像（连文字都是反的）。
  最终用 `0x08`（仅 BGR），频谱内容不要再做列镜像。
- 像素按 **RGB565 大端**（先高字节）发送。
- 背光 `GPIO5` **低电平点亮**；初始化时先关背光，等面板初始化完再打开，
  避免上电花屏。
- 小事务（命令/参数）用 `SPI_TRANS_USE_TXDATA` 直接走 FIFO；像素用 DMA。
  `spi_bus_initialize` 重复调用会 abort，驱动里加了 `s_inited` 保护。

## 2. ESP32 内存约束

esp-sdr 把 `0x3FFE8000–0x3FFF8000`（64 KiB 的 SRAM 两个 bank）整块 reserve
给 RF dump，并用 `sram_guard.ld` 断言静态数据/BSS 不能越界。因此：

- 瀑布缓冲 `240×128` 的 8-bit（30 KB）可以放静态区，但大缓冲要留意余量；
- 每帧 2048 点 FFT 的 workspace 用 esp-sdr 的 `spectrum_workspace()` 共享；
- 本工程实测 free heap ≈ 100 KB。

## 3. 显示模型：为什么"直接画频谱"不能看

第一版用逐帧 min/max 自动对比度，结果整屏是一个大圆丘，看不到任何信号。
原因有三层：

1. **接收机模拟响应**：40 MS/s 下整个带宽被模拟滤波器塑形，中间比两边高约
   30 dB，形状固定 → 自动对比度把它拉满全屏。
2. **PHY 增益跳变**：ESP32 的硬件 AGC 在连续采集下每隔几帧整体改一次增益，
   实测底噪参考在 33↔49 dB 之间跳，瀑布出现整行亮条。
3. **单次 FFT 噪声方差大**：2048 点、单次采集，噪声峰值起伏 ±8~10 dB，
   画面全是雪花。

对应处理（按执行顺序）：

| 处理 | 位置 | 解决的问题 |
|---|---|---|
| 3 次采集功率平均 | `process_one_frame` | 噪声方差降 ~4.8 dB |
| 每帧减 10% 分位参考电平 | `measure` | PHY 增益跳变（common-mode） |
| 每列 min-tracking 基线 | `measure` | 模拟滤波器圆丘 / 缓慢漂移 |
| 削顶帧丢弃 + CLP 提示 | 主循环 | ADC 削顶造成的全带 splatter |
| DC/LO 泄漏列排除 | `measure` | 中心列把峰值抢走 |

min-tracking 的细节：`col[x] <= base[x]` 时立即跟随（抓底噪的下沿）；
否则每 16 帧 +1 dB（很慢，避免把持续信号吸进基线）；偏差 >20 dB 时快速恢复
（1 dB/帧），防止一次异常把画面顶住十几秒。

为什么用 10% 分位而不是中位数：一个 20 MHz 的 WiFi 信道会占满 40 MHz 跨度
的一半，中位数会被信号带跑；10% 分位仍落在安静区域。

## 4. 增益

- 硬件 AGC 在连续频谱视图下不可用（见上）。默认 `DEFAULT_GAIN=56` 手动增益。
- `RX_GAIN` 寄存器 bit23 = 1 时使用手动码（0–81，约 1 dB/码）。
- 增益 56 时约 0.5% 的帧会削顶（强 AP 突发），这些帧直接丢弃，不影响画面；
  屏幕上的红色 `CLP` 表示最近 2 秒出现过削顶。
- 增益过低时 ADC 噪声只有 1–2 LSB，频谱量化成 6 dB 一档的台阶，画面发"空"。

## 5. 串口 / 烧录

- A33 那类桥板子上 CP2102 可能被内核绑到 `cdc_acm` → `/dev/ttyACM0`：
  打开、设置波特率都"成功"，但**永远读到 0 字节**，esptool 也同步不上。
  重新插拔让它走 `cp210x`（`/dev/ttyUSB0`）即可。判断：
  `readlink -f /sys/bus/usb/devices/<dev>:1.0/driver`。
- 打开 tty 会置位 DTR/RTS，接在 EN/IO0 上会把 ESP32 按在复位里；
  只读日志的工具要先清掉这两根线（见 `tools/a33cam/slog.c`）。
- 串口桥（serialbridge）在客户端连接时会 `esp_reset()` 进下载模式，
  所以**不要用桥收运行日志**；桥断开时会 `esp_boot_normal()`。
- esptool 结束显示 `Staying in bootloader` 是正常的。
- 只烧 3 个文件：`0x1000` bootloader、`0x8000` partition-table、`0x10000` app。
  本工程没有 otadata / boot_app0。
- 必须 **DIO + 40 MHz**（QIO 会黑屏）。

## 6. 构建（ESP-IDF 5.4.5）

- `idf.py` 必须用 IDF 的 venv python 跑，否则缺 `click`。
- 本 checkout 的 IDF 子模块是手动填充的，没有 git 元数据，需要
  `IDF_SKIP_CHECK_SUBMODULES=1`（已写进 `env.sh`）。
- 上游 esp-sdr 的 `idf_build_set_property(MINIMAL_BUILD ON)` 在 5.4.5 里是
  无效属性；不传 `COMPONENTS` 时 IDF 会展开全部组件，所以空子模块会炸
  configure。需要的组件（unity / cJSON / esp-mqtt / protobuf-c / spiffs / CMock）
  已经用 tarball 填好。
- `firmware/components/esp-dsp/idf_component.yml` 被改名成 `.bak`：工程显式
  设了 `IDF_COMPONENT_MANAGER=0`，带 manifest 的组件会被 cmake 拒绝。
- `sdkconfig` 不入库，`sdkconfig.defaults.esp32` 里已经固定 4 MB flash。

## 7. 抓屏（A33 + 老内核）

- A33 内核 3.4.39：`struct v4l2_buffer` 是 **68 字节**，现代头文件编出来 80 字节，
  ioctl 号里编码了结构体大小，必须自定义旧布局（`timeval` 用两个 int32）。
- legacy `VIDIOC_S_CTRL` 返回 ENOTTY，改控制项要用 `VIDIOC_S_EXT_CTRLS`（'V',72）。
- 摄像头（尤其 1080p）偶尔会被 USB hub 踢掉；先试 `USBDEVFS_RESET`，再物理重插。
- ⚠️ **不要 unbind USB hub**：网卡可能挂在同一个 hub 下，解绑会永久失联。
- 拍照时若显示在刷新（22 fps），相机会拍到"状态栏是新帧、频谱是旧帧"的撕裂，
  看起来像峰值标记错位；用 `z` 命令冻结画面后再拍。

## 8. 验证方法

- 串口：`slog ... "i;p;z"` 拿参数、24 段频谱、冻结。
- 画面：`cap` 抓 MJPEG → ffmpeg 转 PNG → 放大看状态栏数字。
- 两帧间隔 1 s 对比瀑布，可区分"真实突发"（会随瀑布滚动）和"渲染 bug"（固定不动）。

## 9. 蓝牙 / 突发观察模式

目标：在设备上直接看 2.4 GHz 的突发/跳频活动，不依赖 PC、不用 IMU。

时间尺度决定了能做到什么：

| 对象 | 时间尺度 | 本机能力 |
|---|---|---|
| 经典蓝牙 BR/EDR | 1600 跳/秒，79×1 MHz | 采集率约 190 次/秒，无法还原跳频序列 |
| BLE 广播 | 3 个固定信道，间隔 ≥ 20 ms | 可看到孤立亮点 |
| BLE 连接 | 事件间隔 ≥ 7.5 ms，事件内换信道 | 边界情况，勉强可见 |
| 单次采集 | 2048 点 @80 MS/s = 25.6 µs | 只能截到包的一部分 |

实现要点：

1. **80 MS/s、中心 2440 MHz**：一次覆盖 2400–2480 的完整 ISM 频段。
2. **线性功率检测**：80 MS/s 下单 bin 噪声只有 1–2 LSB，`20·log10` 会被量化成
   6 dB 一档；用 dB 中位数当底噪会导致每一帧都“检测到峰”。改成
   `峰值功率 / ±2 MHz 窗口中位数功率` 的比值。
3. **±2 MHz 窗口**（51 bin）：1 MHz 宽的 GFSK 突发相对窗口很突出；20 MHz 宽的
   WiFi 信道会把窗口填满，比值天然更低——这是区分 BT 和 WiFi 的唯一粗略手段。
4. **削顶帧丢弃**，DC/LO 泄漏 bin（2440 中心 ±4）不参与检测。
5. **显示**：下 1/6 屏（40 px）是 79 根信道竖线，横轴 2402–2480 MHz，
   命中即点亮、按约 2 s 衰减，只表达"有无"；BLE 广播信道用琥珀色。
   上方频谱/瀑布用两次重绘之间的多次采集做功率平均，再套普通模式的噪声基线，
   否则单次采集的 80 MS/s 噪声被量化成 0/1/2 会显得整屏不动。
6. **刷新与采集的取舍**：整屏重绘约 29 ms（240 行 × 240 px，SPI 已按 8 行一批发）。
   重绘 22 fps 时采集约 82 次/秒；若把重绘压到 6.7 fps 可到 190 次/秒，但主瀑布
   只在重绘时推一行，看起来像卡死。默认选 22 fps。
7. 阈值默认 12 dB，`t <db>` 可调。调低更灵敏但 WiFi 更多，调高更干净但会漏弱包。

局限：本机环境 WiFi 占满 2.4 GHz，检测到的“突发”多数其实是 WiFi；
经典蓝牙只能看到统计意义上的全信道占用。真要解跳频序列需要宽带 SDR
（HackRF/USRP + gr-bluetooth）或专用嗅探器（nRF52840 / Ubertooth）。

## 10. 强信号下的卡顿：ADC 削顶与自动增益

现象：把设备靠近 2.4 GHz 发射源，画面明显卡顿。

原因：削顶帧会被直接丢弃（削顶会在整个带宽上产生 splatter，画进去会误导），
而"丢弃"等于这一帧不重绘。靠近发射源时几乎每帧都削顶，于是连续丢帧 → 画面卡住。

处理：先修正判定——单个样本触顶很常见，只有**一帧里至少 16 个样本到 ADC 轨**才
算削顶；命中后**立即**降 4 dB（削顶样本 ≥96 时降 8 dB，速率限制约 12 次/秒），
约 1 s 内收敛；安静 10 s 后每 4 s 回升 1 dB。

实测（A33 就在设备旁边，`ping -f` 打满流量）：增益 56 → 40 在一个 2 s 日志周期内
完成，随后 →32 稳定；流量停止后按 33/34/35… 回升。旧逻辑（每次 2 dB）要好几秒，
表现就是"大流量开始几秒后画面才变化"。
