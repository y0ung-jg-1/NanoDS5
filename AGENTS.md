# AGENTS.md

NanoDS5 让 iPod nano 7 通过蓝牙连接 DualSense，再经 Lightning 向电脑提供 USB 手柄、音频和高级触觉。协议、音频和各项功能的行为以 Pico 2 W 上的 [DS5Dongle](https://github.com/awalol/DS5Dongle) 为参照。用户说明见 README。

## 代码结构

- `n31/`：独立内核。`bridge.c` 是主循环；`ds5_usb.c` 是 USB 侧的 DualSense 身份；`ds5_link.c` 管蓝牙链路上的配置、输出队列和音频；`bluetooth_ds5.inc` 等 `.inc` 文件并入 NanoOS 的蓝牙驱动；`playback_usb.c`、`speaker.c` 负责 USB 音频和扬声器编码；`ui.c` 是触屏界面，只管绘制和触摸，后端在 `ui_kernel.c`；`power.c` 管背光和充电上限。
- `n31/*.patch` 在构建时打到 TinyUSB、NanoOS 和 Opus 的临时副本上，不改依赖的检出目录。
- `loader/`：NanoApps 主屏启动器。
- `bluetooth/`、`audio/`：内核与主机测试共用的报告、按键映射、触觉、Opus 编解码代码。
- `tools/`：Mac 端延迟测量和诊断脚本。

## 启动和设置

启动器 `NanoDS5.nanoapp` 先导入上次退出时留在 DRAM 里的设置，再读取 `/Apps/NanoDS5/kernel.bin`，沿用 NanoApps iOS 启动器的 `svc #70` 提权，关闭显示、闪存控制器、DMA、定时器、中断控制器和 USB，把内核复制到 `0x08000000` 后跳转。三种退出方式（Home 键、「系统」页的「返回 iPod」、同时按住两个音量键 2 秒）都先保存设置，再由看门狗复位回 RetailOS。

设置是 152 字节的 `gui_store`（`n31/gui_store.h`），每次保存写进六个 DRAM 窗口。启动器取最新的完整副本，写入 `/Data/NanoDS5-A.bin` 和 `-B.bin` 中较旧的一个，再作为 NPAK 条目 `ds5-gui.bin` 附在内核后面。新旧先比版本、再比序号，v1 存档仍可读取。RetailOS 新建的文件在启动器接管 CPU 后会变成 0 字节，所以启动器先建文件，再写入并读回。

改 `gui_store` 的布局时，内核和启动器要一起改，并保留对旧版本的读取。

## 编译

- 发布包：`sh release.sh DEPS OUT`，依赖与版本见 README。内核用 Arm GNU 13.2.rel1，启动器用 14.3.rel1（由 `LAUNCHER_GCC` 指定）。
- 只编内核：`sh n31/build.sh TINYUSB NANOOS OUT`，配置用环境变量选择，发布配置见 `release.sh`。常用开关：`N31_INPUT_STATS=1` 是诊断版（HCI 事件记录环、分段计时）；另有 `N31_AFH_ASSESSMENT`、`N31_UNBONDED_WAKE`，以及编入手柄地址的 `N31_DS5_PEER_FILE`。
- 界面字体由 `N31_GUI_FONT`、`N31_GUI_FONT_BOLD` 指向 Noto Sans SC。

## 测试

改动后至少跑：

```sh
sh verify.sh deps/tinyusb deps/NanoOS
sh n31/test_ui.sh /tmp/ui deps/fonts/NotoSansSC-Regular.otf deps/fonts/NotoSansSC-Bold.otf
python3 n31/test_arm_gui.py out/kernel.elf
```

- `test_ui.sh` 在每张截图处把屏幕和从头重画的结果逐像素比对。改界面时，要覆盖亮屏、熄屏和手柄断开重连交错发生的情况。
- ARM 测试对内核配置有要求：`test_arm_home` 要用 `N31_AFH_ASSESSMENT=controller`；`test_arm_afh`、`test_arm_hci_trace`、`test_arm_input_stages` 要用 `N31_INPUT_STATS=1`；另一些需要 Pico 源码、UF2 或 libopus，见各脚本的 `--help`。用发布版 ELF 跑出失败时，先核对配置。
- 模拟器通过不等于真机验证。记录结果时，把「测试通过」和「真机确认」分开写。

## 规则

- 仓库是公开的。不提交手柄蓝牙地址、本机路径、磁盘卷名或个人信息。发布内核不编入手柄地址（`release.sh` 不设 `N31_DS5_PEER_FILE`）。
- `dist/` 被 Git 忽略，用来放构建产物和设备备份。
- 文档用简体中文，代码注释用英文。
- 发版：把 README 里的版本号改成新版本，提交「Prepare NanoDS5 vX.Y.Z」，打轻量标签，在干净的工作区运行 `release.sh`，把 zip 和 `.sha256` 传到 GitHub Release。说明分「更新」「安装或升级」两节。
- 装到设备：退出 NanoDS5，等电脑挂载 iPod。覆盖前先把 `Apps/NanoDS5*` 和 `/Data/NanoDS5-*.bin` 备份到 `dist/`，再把发布包的 `Apps` 合并进去，按 `.sha256` 核对后推出。

## 未解决

1. 输入每 2.560 s 出现一次约 14 ms 的空档，iPod 做主或做从都有，原因未明。需要用实体 Pico 2 W 在同一台 Mac、同一只手柄上对照：

   ```sh
   python3 tools/benchmark_macos.py record nano dist/benchmarks/nano-run1 --seconds 30 --echoes 32
   python3 tools/benchmark_macos.py record pico dist/benchmarks/pico-run1 --seconds 30 --echoes 32
   python3 tools/benchmark_macos.py compare dist/benchmarks/nano-run1 dist/benchmarks/pico-run1
   ```

2. 3.5 mm 耳机、DualSense Edge、长时间稳定性和功耗未测。
3. 设置要到下次打开 NanoDS5 时才写入 `/Data`，在这之前关机会丢失最后一轮改动。
4. 触摸查询每 8 ms 阻塞约 0.3–0.5 ms，界面开着时对输入 P99 的影响未在真机上测过。
