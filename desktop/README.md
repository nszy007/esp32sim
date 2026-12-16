# CardputerAdv Windows 桌面模拟器（Rust 原生版）

纯 Rust 桌面工作台：`egui/eframe` 原生窗口 + `esp32sim` 原生 ESP32-S3 内核（同一套
`esp32sim-android` 主机接口，桌面版直接编译成单个 exe）。
界面参照 Android 版 CardputerAdv 模拟器：真实整机外观照片、实时 240×135 屏幕、4×14 可点击键盘、
顶边物理 PWR / RST / G0(BTN0) 按键，以及「烧录台 / 串口 UART0 / 外设总线」三页调试台。

## 运行

- 双击 `CardputerAdvSim.exe`（或 `run.bat`）。**GUI 子系统程序，不弹控制台黑框**；exe 与任务栏图标为
  Android 版模拟器图标（多尺寸 `.ico` 资源 + 版本信息已嵌入 exe）。
- 默认窗口 1280×860，可任意拖拽缩放，界面按窗口比例自适应：
  - **宽屏/横屏**：整机外观占满左侧并按比例放大，调试台停靠右侧（接近 Android 横屏工作台）；
  - **竖屏/窄窗**：整机外观、快捷条在上，调试台占满下方剩余高度；放不下时整机等比缩放；
  - 不再有固定 640 px 宽度上限与两侧黑边。
- 命令行可选参数（也用于自动化截图/自检）：

  ```
  CardputerAdvSim.exe [--bin "D:\\fw\\my_firmware.bin"] [--serial-tcp 5299]
                      [--size 1280x860] [--shot out.png --after 8]
                      [--keys "16:click:2:13:150;24:key:L:130"]
                      [--tab flasher|serial|hardware] [--enlarged] [--no-drawer] [--duration 30]
  ```

  `--keys` 按秒执行输入：`秒:click:行:列[:按住ms]` 点击虚拟键盘；`秒:key:键名[:按住ms]` 模拟电脑键盘
  （键名如 `L`、`Enter`、`ArrowDown`、`Escape`、`1` 等）；`--size` 指定初始窗口逻辑尺寸。

### 启动参数：直接启动指定 `.bin`

`--bin <路径>` 在启动时读取该 `.bin` 并作为**临时固件槽**加载、自动烧录启动（UART0 日志会打印
`--bin ... -> ...` 一行）：

- 不复制、不写入 `%APPDATA%\CardputerAdvSim\firmware\`，也不改 `slots.txt`，关掉程序即消失；
- 固件槽列表末尾显示它，带 `CLI BIN` 标记、不可删除；`PWR / RST / 重新烧录启动` 仍可反复重启它；
- 与界面手动「导入 .bin 并烧录」走同一套解析/重建流程（单应用镜像自动补 Bootloader 与分区表）；
- 路径读取/校验失败时在串口日志与弹窗提示，并回退启动内置 OnlineFM 出厂固件。

例：`CardputerAdvSim.exe --bin "C:\Users\me\Desktop\cardputer-calc-adv.bin"`

### 串口日志监听/调试：`--serial-tcp <端口>`

`--serial-tcp <端口>` 在 `127.0.0.1:<端口>` 开一个仅本机可连（不监听外部网卡）的按行 TCP 桥：

- **监听输出**：串口页显示的每一行日志（UART0 输出、ROM/Boot、`[TX]` 指令、Wi-Fi/NAT/音频等）
  去掉 UI 的 `[TAG]` 前缀后原样广播给所有已连接客户端，按 UTF-8 文本、`\n` 换行（`\r` 已去除）；
  新连接只收后续新产生的行，不重放历史。
- **反向注入**：客户端发送以 `\n` 或 `\r\n` 结尾的一行文本，等同于在界面「串口 UART0」底部输入框点发送
  （追加 `\r\n` 写入客机 UART0，并在日志里回显 `> 指令`）；空行忽略，超过 4 KB 的长行被丢弃直到下一个换行。
- 多客户端并行；慢客户端积压超过 512 KB 时按整行丢弃最旧日志，不阻塞其他客户端与界面。
- 串口页标题右侧会显示 `TCP 127.0.0.1:<端口> · N 客户端`；端口监听失败会在串口日志与弹窗报错，界面照常运行。

Python 监听 + 注入示例：

```python
import socket
s = socket.create_connection(("127.0.0.1", 5299))
s.sendall(b"help\n")                       # 作为 UART0 输入发送
for line in s.makefile(encoding="utf-8", errors="replace"):
    print(line, end="")                    # 实时串口日志
```

命令行监听示例（Windows PowerShell 或 Linux/macOS 下用 `nc 127.0.0.1 5299` 等任意 TCP 客户端均可）：

```powershell
$c = [System.Net.Sockets.TcpClient]::new('127.0.0.1', 5299)
$r = [System.IO.StreamReader]::new($c.GetStream())
while (($line = $r.ReadLine()) -ne $null) { Write-Host $line }
```

示例：`CardputerAdvSim.exe --bin my_firmware.bin --serial-tcp 5299`

单文件 exe（约 11 MB），ROM、OnlineFM 出厂固件、整机照片、键盘照片与图标全部内嵌，无需额外资源目录。

## 界面与操作

### 整机与键盘

| 区域 | 说明 |
| --- | --- |
| 顶栏 | `CARDPUTER-ADV SIM` 版本徽标、当前固件名、运行状态/仿真速度/仿真时钟、`收起调台`、`全屏` |
| 顶边物理键 | `● PWR` 电源开关（断电/上电并重启固件）、`RST` 硬件复位、`G0` 按住 = GPIO0 侧键（BTN0）；右侧 `S3` 收发指示灯与 `放大屏幕 / 整机外观` 切换 |
| 整机外观 | 真实 Cardputer-Adv 正面照片：屏幕窗口内嵌实时 240×135 ST7789V2 画面（支持背光 PWM 与扫描线质感），STAMP S3A 橙色按钮 = BTN0 热点，4×14 黑胶键盘带按压/锁定高亮 |
| 放大屏幕 | 大号 240×135 屏幕 + 实体键盘照片，点击屏幕切回整机外观 |
| 鼠标点击虚拟键盘 | 普通键按住即按下、松开即松开；`Fn` `Aa` `CTRL` `OPT` `ALT` 点一下进入**粘滞锁定**（亮框），再点目标键即发送「修饰键+目标键」组合并自动解除锁定 |
| 电脑键盘 | 按实体位置映射（优先 physical key，Shift 修饰交给客机键盘的 `Aa` 层）：字母/数字/标点/`` ` ``/`-`/`=`/`[`/`]`/`\`/`;`/`'`/`,`/`.`/`/`/`Tab`/`Enter`/`Space`/`Backspace`/`Shift`/`Ctrl`/`Alt` 直接输入，`Shift+=`→`+`、`Shift+;`→`:`、`Shift+/`→`?`、`Shift+\`→`|`、`Shift+数字`→`!@#…` 等符号均生效；`Esc`→Fn+`` ` ``、`F1–F12`→Fn+数字、`Del`→Fn+Bkspc、方向键→Fn+`;` `,` `.` `/` |
| 快捷条 | `◀ ▲ ▼ ▶` 方向键（Fn+方向键自动组合）；右侧 `烧录 / 串口 / 外设` 三个页签按钮（再点当前页可收起调台） |

### 烧录台

- **内置出厂固件**：OnlineFM 电台固件（完整 8 MB 合并 Flash 镜像，上电即可联网播放）；带 `--bin` 启动时改为直接烧录该临时固件（列表标记 `CLI BIN`）。
- **导入 .bin 并烧录**：选择 ESP32-S3 固件 `.bin`：
  - 单应用镜像（ESP-IDF / Arduino / PlatformIO，0xE9 头且 app_desc 标识在内）：自动套用官方 Bootloader
    （按 app 头修正 SPI 模式/频率/Flash 容量并重算 SHA-256）与动态 MD5 校验分区表，合成可启动完整镜像；
  - 已合并的整包 Flash 镜像：原样直接加载；
  - 非 ESP32-S3 芯片镜像：仅解析预览。
- 选项：`0x10000` / `0x0000` 偏移芯片；烧录时显示分阶段进度条并回写串口日志。
- **BIN 解析卡**：项目名、`0xE9 VALID`/`RAW BIN`、芯片/SPI/Flash、入口地址、段数、SDK、SHA256 摘要、能力特征（ST7789V2 TFT / Wi-Fi / ES8311 Audio / BLE / SD 等）。
- **固件槽列表**：出厂固件（内嵌）+ 已导入用户固件（持久化在 `%APPDATA%\CardputerAdvSim\firmware\`，可删除）+ `--bin` 临时固件（不落盘，不可删），`烧录并运行 / 重新烧录启动`，运行中固件绿框 `RUNNING`。

### 串口 UART0

- `UART0 · 115200 8N1 · USB-CDC` 实时日志控制台，按内容分类着色（ROM / BOOT / INFO / NET / AUDIO / TX / WARN / ERR），自动滚动到底部；启用 `--serial-tcp` 时右侧显示 TCP 监听地址与客户端数。
- 快捷指令：`help` `info` `wifi` `ping 1.1.1.1` `http httpbin.org/get` `tone 523` `reboot`（以 `\r\n` 写入客机串口输入）。
- 底部可输入任意指令回车发送，右上角 `清空`。

### 外设总线

- **ST7789V2 显示屏**：背光 PWM 滑块（40–255，调宿主绘制亮度）、LCD 像素扫描线开关。
- **电池检测**：GPIO10 / ADC1_CH9 接 1:1 电池分压；板级模型默认在分压点加 2.10 V（等效 4.2 V 满电），M5Unified 的 `Power.getBatteryLevel()` 显示 **100%**。
- **ES8311 音频**：输出增益滑块（0–100%，作用于宿主播放增益）、音频路由（NS4150B 扬声器 / 3.5mm 耳机孔）、合成波形（SQR/SIN/TRI/SAW）、物理按键音开关（宿主合成 10 ms 键击声）；麦克风源（MEMS 真实麦克风 / 内置信号发生器，桌面版不做实体采集，仅固件寄存器模型）。
- **Wi-Fi 热点与 NAT**：`Cardputer-WiFi` 开放热点，NAT 直接使用宿主机真实网络（TCP/UDP/DNS 走系统 socket 与 getaddrinfo）；开关切换会重启当前固件生效。
- **虚拟 microSD 卡（真正可用）**：SPI 存储卡挂在 CS=GPIO12、MOSI=GPIO14、MISO=GPIO39、SCK=GPIO40；镜像为程序目录下的 `virtual_sdcard.img`（首次插入自动创建并格式化 32 MiB FAT16，体积不足/非 512 字节倍数会报错；删除该文件即可重新生成新卡）。
  - 扇区按需从镜像文件直读、写入直接写回该镜像（不把整卡载入内存）；支持 Arduino `SD.h` / ESP-IDF `sdspi` 等固件的挂载、目录遍历、读写/多块读写、删除、格式化。
  - 外设页实时显示容量、根目录项数与文件名（8.3 短名，悬停镜像行可看完整路径）；切换卡槽开关会重启当前固件以重新挂载/弹出。
  - 需要在电脑上放文件时：用支持 FAT16 镜像挂载的工具打开 `virtual_sdcard.img` 编辑，或让固件自己创建。
- **应用版本与构建信息**。

## 实现说明

- **内核**：`esp32sim` 的 `cardputer-adv` 板级模型（ST7789V2 on GP-SPI、TCA8418+74HC138 矩阵键盘、ES8311/I2S1 48 kHz、ESP32-S3）。桌面版通过 `esp32sim-android` crate 的主机接口直接驱动；x86-64 无原生块 JIT，使用解释器 + 量子调度调优（`set_quantum(4096)` + `round_batch(256)`），实测可维持约 1× 实时。
- **仿真线程**：独立线程按墙钟节拍调用 `esp32sim_a_run`，通过通道接收按键/G0/串口/启停/复位命令，共享帧缓冲、日志与状态给界面线程。
- **显示**：ESP32 输出的 240×135 RGB565 帧转成纹理，按 Android 版标定比例叠进整机照片的玻璃窗口；键盘热区按照片坐标覆盖。
- **音频**：I2S PCM 进入 0.5 s 环形缓冲，经 `cpal` 输出到默认 Windows 音频设备（48 kHz，最近邻重采样到设备采样率，内置 0.5 s 缓冲上限）。
- **虚拟 microSD 卡**：内核 `esp_periph::sdspi::SdSpiCard` 实现 SPI 模式 SD 卡协议（CMD0/8/55/41/58/59/16/6/9/10/13/3/17/18/23/24/25/12/32/33/38、ACMD6/13/23/42/51，R1/R2/R3/R6/R7、数据令牌 `0xFE/0xFC/0xFD`、CRC16 校验、512 字节块）；`CardputerAdv` 按 CS 引脚把 host 2（SD）与 host 3（ST7789 屏）分开路由，`BoardModel::attach_sd_store` 挂载。镜像通过主机接口 `esp32sim_a_attach_sd_file` 以 `FileStore::write_through` 打开，逐块读写同一镜像文件（不整卡入内存）；格式与安卓版一致（32 MiB FAT16 超软盘布局）。
- **照片/图标**：来自 Android 工程 `res/drawable-nodpi/cardputer_adv_photo.webp`、`keybed.webp` 与启动图标（裁剪居中生成 `icon.png` 窗口图标与多尺寸 `app.ico`），后内嵌。
- **无控制台 + exe 资源**：Release 构建启用 `#![windows_subsystem = "windows"]`；`build.rs` 调用 Windows SDK
  的 `rc.exe` 把 `app.rc`（图标 + 版本信息）编译为 `.res` 并通过 `cargo:rustc-link-arg` 交给链接器。

## 目录结构

```
_esp32sim/desktop/
├─ Cargo.toml
├─ build.rs         Windows 资源编译（查找 rc.exe，编译 app.rc 并链接 .res）
├─ app.rc           图标 + 版本信息资源
├─ src/
│  ├─ main.rs       egui/eframe 界面：自适应布局、顶栏、物理键、整机/放大视图、键盘输入、三页调试台
│  ├─ emu.rs        仿真线程 + esp32sim 主机接口封装（帧/音频/串口/日志/命令）
│  ├─ audio.rs      cpal 输出与键击音合成
│  ├─ sdcard.rs     程序目录 virtual_sdcard.img 的 FAT16 格式化/检查/根目录解析
│  ├─ serial_net.rs 串口日志本机 TCP 桥（多客户端广播 + 回注 UART0）
│  └─ firmware.rs   .bin 解析、Flash 镜像重建、固件槽持久化
└─ assets/
   ├─ cardputer_adv_photo.png / cardputer_adv_keybed.png
   ├─ app.ico / icon.png     exe 图标（Android 启动图标裁剪为多尺寸 ico）与窗口图标
   ├─ rom.elf               ESP32-S3 rev0 mask ROM
   └─ factory_flash.bin     出厂 OnlineFM 合并 Flash 镜像
```

## 构建

```powershell
cd _esp32sim\desktop
cargo build --release
# 产物: desktop\target\release\CardputerAdvSim.exe
```

桌面工程是独立包（`desktop/Cargo.toml`，不在主 workspace 内），这样 Linux 下的 esp32sim 主 CI 不需要
GUI/音频开发库。

依赖：Rust 稳定版 MSVC 工具链 + Windows SDK（`rc.exe` 用于嵌入图标/版本信息；可用环境变量 `RC` 显式指定）。
首次构建会拉取 eframe/egui、cpal、rfd、image、sha2、md-5 等 crate。
