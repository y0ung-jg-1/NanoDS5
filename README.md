# NanoDS5

把 iPod nano 第 7 代变成 DualSense 的无线接收器。手柄通过蓝牙连到 iPod，iPod 用 Lightning 线接电脑，在电脑看来就是一只插着线的 DualSense。灯条、自适应扳机、触觉振动、手柄扬声器和麦克风都能用，设置直接在 iPod 的触屏上调。

![iPod 上的设置界面](docs/screens.png)

## 功能

- 以 USB 高速接入，电脑识别为有线 DualSense，也可以切换为 DualSense Edge。
- 输入约每秒 770 次。在 Mac 上实测，报告间隔中位数 1 ms，P99 为 3 ms。
- 支持灯条、自适应扳机、左右触觉振动、手柄扬声器和麦克风。
- 设置界面可调灯条颜色、扳机效果、音频、USB 轮询率、触摸板鼠标、按键映射等，改动立即生效。
- 会记住配过对的手柄，下次短按 PS 即可回连。

## 需要

- iPod nano 第 7 代，系统版本 1.1.2，已安装 [NanoApps](https://github.com/nfzerox/NanoApps)。
- DualSense 手柄。
- Lightning 数据线和一台电脑。

## 安装

1. 从 [Releases](../../releases) 下载 `NanoDS5-v0.1.4.zip` 并解压。
2. 把 iPod 接到电脑，在访达或资源管理器里打开它，把解压出的 `Apps` 文件夹拷到 iPod 根目录，和原有的 `Apps` 合并。合并后应能看到 `Apps/NanoDS5.nanoapp` 和 `Apps/NanoDS5/kernel.bin`。
3. 推出 iPod，主屏上会出现 NanoDS5。

启动器不写闪存。退出时 iPod 重启，回到原来的系统。

## 使用

**第一次连接：** iPod 保持接着电脑，打开 NanoDS5。状态页显示「正在寻找手柄」时，按住手柄的 Create 键和 PS 键，等灯条快速闪烁，片刻后即可连上。

**之后：** 打开 NanoDS5，短按手柄的 PS 键即可回连。

**换一只手柄：** 在「系统」页点「配对新手柄」，再让新手柄进入配对模式。

**退出：** 以下任一方式都可以：
- 按 Home 键。
- 在「系统」页连点两次「返回 iPod」。
- 同时按住两个音量键 2 秒。

| 页面 | 内容 |
|---|---|
| 状态 | 连接状态，摇杆和扳机的实时位置，电量、蓝牙信号（信号条或 dB），电脑实际收到的报告速率 |
| 灯条 | 预设颜色和红、绿、蓝滑条 |
| 扳机 | 七种自适应扳机效果、力度衰减 |
| 音频 | 播放和麦克风的路由、触觉强度、扬声器增益、音量锁、音频分包与缓冲 |
| 输入 | USB 轮询率、触摸板（关闭／共享／鼠标）、指针与滚动、键盘快捷键、按键映射 |
| 系统 | USB 型号、空闲断开、自动熄屏、80% 充电上限、放上底座时的行为、手柄唤醒电脑、配对与断开 |

NanoOS 不能写磁盘，退出后设置先留在内存里。下次打开 NanoDS5 时，启动器把它写入 `/Data/NanoDS5-A.bin` 或 `-B.bin`，这次启动画面会多停约 3 秒。如果改完设置后、再次打开 NanoDS5 之前 iPod 关了机，这些改动会丢失。

## 已知问题

- 输入大约每 2.56 秒出现一次约 14 ms 的空档，原因还在排查。
- 3.5 mm 耳机、DualSense Edge 和长时间使用尚未实测。

## 从源码编译

需要 Arm GNU 工具链、CMake、Python 3 和 Pillow。内核用工具链 13.2.rel1 编译；启动器用 14.3.rel1 编译，路径由 `LAUNCHER_GCC` 指定。

把以下依赖放进同一个目录：

| 子目录 | 来源 | 版本 |
|---|---|---|
| `tinyusb` | [hathach/tinyusb](https://github.com/hathach/tinyusb) | 0.19.0 |
| `NanoOS` | [j-w-i/NanoOS](https://github.com/j-w-i/NanoOS) | `f852e4784e93` |
| `NanoApps` | [nfzerox/NanoApps](https://github.com/nfzerox/NanoApps)（需为 git 检出） | `40e92c8` |
| `opus` | [xiph/opus](https://github.com/xiph/opus)，DS5Dongle 固定的版本 | `2d862ea14b23` |
| `fonts` | [Noto Sans SC](https://github.com/notofonts/noto-cjk) 的 `NotoSansSC-Regular.otf` 和 `NotoSansSC-Bold.otf` | |

```sh
LAUNCHER_GCC=/path/to/arm-gnu-toolchain-14.3.rel1/bin sh release.sh deps out
```

生成 `out/NanoDS5-<版本>.zip`，目录结构和发布包相同。

测试：

```sh
sh verify.sh deps/tinyusb deps/NanoOS        # USB 与桥接逻辑的主机测试
sh n31/test_ui.sh /tmp/ui deps/fonts/NotoSansSC-Regular.otf deps/fonts/NotoSansSC-Bold.otf
python3 n31/test_arm_gui.py out/kernel.elf   # 在 Unicorn 模拟的 ARM 上运行内核
```

`n31/test_ui.sh` 会把每个页面渲染成 PNG。`n31/test_arm_*.py` 在模拟器里回放 USB、蓝牙和界面的各种场景。发布版内核关闭了 AFH 评估，`test_arm_home` 要用 `N31_AFH_ASSESSMENT=controller` 编出的内核；`test_arm_afh`、`test_arm_hci_trace`、`test_arm_input_stages` 要用 `N31_INPUT_STATS=1` 的诊断版；另有一些测试还需要 Pico 源码或 libopus，见各脚本的 `--help`。

## 目录

| 目录 | 内容 |
|---|---|
| `n31/` | 独立内核：USB、蓝牙、音频、设置界面 |
| `loader/` | NanoApps 主屏启动器 |
| `bluetooth/` | DualSense 报告、输出、按键映射等共用代码 |
| `audio/` | 扬声器和麦克风用的 Opus 编解码 |
| `tools/` | Mac 端延迟测量、对标测试与诊断脚本 |

参与开发前先读 [AGENTS.md](AGENTS.md)。

## 致谢

- [NanoOS](https://github.com/j-w-i/NanoOS)：iPod nano 7 的裸机系统层，内核建立在它之上。
- [DS5Dongle](https://github.com/awalol/DS5Dongle)：Pico 2 W 上的 DualSense 适配器。协议、音频和各项功能的行为以它为参照。
- [NanoApps](https://github.com/nfzerox/NanoApps)：主屏和应用 SDK，启动器基于它编写。
- [TinyUSB](https://github.com/hathach/tinyusb)、[Opus](https://opus-codec.org/)、[Noto Sans SC](https://github.com/notofonts/noto-cjk)。

## 许可

本仓库的代码以 [MIT](LICENSE) 许可发布。发布包中的内核还包含以下第三方部分：
- NanoOS 的代码。上游目前没有声明许可证。
- TinyUSB，MIT 许可。
- Opus，BSD 许可。
- 由 Noto Sans SC 生成的字形，SIL OFL 1.1 许可。

本项目与 Sony、Apple 无关。
