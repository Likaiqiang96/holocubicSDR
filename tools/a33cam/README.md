# Helper tools for watching the HoloCubic remotely

Cross-compiled static ARM binaries. The target board (Allwinner A33, kernel 3.4)
has no compiler and only busybox, so these are built on a host:

```bash
make                 # uses arm-linux-gnueabihf-gcc -O2 -static
```

| tool | purpose |
|---|---|
| `cap.c` | V4L2 mmap MJPEG frame grabber. The kernel is 3.4, so it uses the old 68-byte `v4l2_buffer` layout and recomputes the ioctl numbers. |
| `ctl2.c` | Set camera controls through `VIDIOC_S_EXT_CTRLS` (the legacy `S_CTRL` ioctl is ENOTTY on this kernel). |
| `slog.c` | Serial logger for the ESP32. Opens the tty, clears DTR/RTS (leaving them asserted would hold the ESP32 in reset), optionally pulses a normal boot, sends `;`-separated commands, then dumps the log. |
| `usbreset.c` | `USBDEVFS_RESET` for one USB device, e.g. to revive the CP2102 after its tty wedged. Never unbind the USB hub: the Ethernet adapter may be behind it. |

Copy to the board and run (replace `<board-ip>` / `<user>`):

```bash
scp cap slog ctl2 usbreset <user>@<board-ip>:/tmp/
ssh <user>@<board-ip> '/tmp/cap /dev/video0 /tmp/f.mjpg 20'
ssh <user>@<board-ip> '/tmp/slog /dev/ttyUSB0 12 boot 115200 "i;p;z"'
```

`slog` arguments: `slog <tty> <seconds> [boot|0] [baud] ["cmd1;cmd2;..."]`.

Reference screenshots live in the repository's `docs/` directory.
