# s3_clicker — StickS3 界面固件（菜单 / Start / Calibration）

M5Stack StickS3（ESP32-S3-PICO-1-N8R8）上的第一版交互固件：开机是竖屏菜单，
两个按钮 Start / Calibration；进 Start 后切成横屏，实时显示 HX711 数据。

![三个界面](tools/preview/s3_clicker_screens.png)

（右图是按 `screen.c` 的逻辑在 PC 上 1:1 渲染的预览，放大 3 倍）

---

## 1. 操作逻辑

| 位置 | 操作 | 结果 |
|---|---|---|
| 任意页面 | **KEY1 双击** | 退出，回到开始页（菜单里双击无作用） |
| 开始页 | **KEY2 短按** | 焦点在 Start / Calib 之间移动 |
| 开始页 | **KEY1 短按** | 确定，进入焦点所在的按钮 |
| Start（横屏） | **KEY2 双击** | 循环横屏方向（90° / 270°），存 NVS，掉电记住 |
| Calibration | **KEY1 短按** | 第 1 次：开始记录 / 再按：结束；之后每按一次就开/停一次，共 3 次 |

单击要等 280 ms（双击窗口）过去才生效，所以按下去到画面反应会有一点点延迟，这是双击判定的代价。

## 2. 三个页面

**开始页（竖屏 135x240）**
- 右上角 **电量百分比**（PMIC `0x22` 的 VBAT 每 5 s 读一次，按锂电曲线换算；读不到显示 `--`）
- 两个大按钮，焦点那个是青色实心 + 深色字
- 底部：HX711 状态（`HX711 ok 10 sps` / `HX711 --`）、当前 raw、`CAL ok 672`（标定过）或 `CAL --`

**Start（横屏 240x135，20 fps 刷新）**
- 左上大数字：当前重量（`delta / 标定系数`，单位 g），负数橙色
- 右上三行小字：`raw`（原始码）、`pk`（峰值）、`z`（零点）
- 中间力度条：绿色（正）/ 红色（负），黄线是峰值刻度，满量程取 `max(peak, 1000)`
- 底部：`1000 c/g`（当前标定系数）+ `K2x2 rot`（方向提示）

**Calibration（横屏，三次射箭标定）**

| 状态 | 屏幕 | 按键 |
|---|---|---|
| SHOT n of 3 | 提示"nock, draw, release"、"3 shots in total" | K1：开始记录 |
| REC | 左上实时 delta、`REC 2.4s n 24`、`peak`、提示 nock→draw→release | K1：结束本次 |
| SHOT OK | 本次样本数/时长/峰值 | K1：直接开始下一次 |
| CALIB DONE | `span` / `noise` / 是否已存 flash | 双击 K1 返回 |

- 每次射击的原始曲线会从串口逐点打印：`CAL,shot,index,t_ms,delta`（10 SPS，最多 160 点/次）
- 三次结束后取**中位数**作为 `span`（响片量程）和 `noise`（前 4 个样本的极差），写进 NVS（namespace `cal`）
- 标定成功后 **Start 页的力度条满量程改用 `span × 1.1`**（原来只用实测峰值），底部会标 `cal`

## 3. 编译 / 烧录

和 `s3_all` 一样：PlatformIO 的 xtensa 工具链 + `IDF_MAINTAINER=1`，
环境由 [`../../idf-env.ps1`](../../idf-env.ps1) 设置。

```powershell
cd G:\dsh-workspace\clicker_sensor\firmware\s3_clicker
.\build.ps1 build-flash      # 编译 + 烧到 COM8
.\build.ps1 monitor          # 看串口（Ctrl+] 退出）
.\build.ps1 -Port COM5 flash
```

## 4. 横屏方向

转屏用 MADCTL。**关键：`swap_xy`（MADCTL 的 MV 位）本身就是一次转置 = 一次镜像**，
所以横屏必须再补**恰好一个**轴的镜像才是纯旋转：

| 组合 | 结果 |
|---|---|
| `swap_xy + mirror(0, 1)` | 90°（`land_rot = 0`） |
| `swap_xy + mirror(1, 0)` | 270°（`land_rot = 1`） |
| `swap_xy + mirror(0, 0)` / `mirror(1, 1)` | ❌ 左右镜像（踩过） |

竖屏不用转置，所以 `mirror(0, 0)` 就是正的。

* 默认 `board.h` 里 `LCD_LAND_ROT_DEFAULT 0`
* **不用重新编译**：在 Start 页双击 KEY2 切换，选择会写进 NVS（namespace `lcd`，key `land_rot`）
* 竖屏不受影响（永远是 `mirror(0,0)`，也就是之前验证过能正常显示的那个方向）

## 5. 代码结构

| 文件 | 作用 |
|---|---|
| `main/board.h` | 引脚、屏幕参数、时间常数、`DEMO_AUTO_NAV` 开关 |
| `main/main.c` | 40 Hz 主循环、界面状态机（MENU / START / CALIB）、HX711 去皮、CSV 输出 |
| `main/screen.c/.h` | 三个页面的绘制（页面自己负责设竖屏/横屏） |
| `main/lcd.c/.h` | ST7789P3、全帧缓冲、竖屏/横屏切换、矩形/线/8x8 文字 |
| `main/input.c/.h` | GPIO + 定时器 → 事件位（`EV_K1_SINGLE` 等） |
| `main/key_logic.c/.h` | **纯逻辑**按键状态机：去抖 / 单击 / 双击 / 长按（可在 PC 上测） |
| `main/hx711.c/.h` | HX711 位操作（非阻塞 `try_read` + 阻塞 `read`） |
| `main/power.c/.h` | M5PM1：Grove 5V + L3B + 电压回读 |
| `tools/test_key_logic.c` | 按键状态机的单元测试（主机编译，不依赖 IDF） |
| `tools/preview_ui.py` | 在 PC 上渲染三个界面 |

### 为什么按键逻辑单独拆出来

在板子上没法自动按按钮，所以把判定逻辑做成不依赖 IDF 的纯函数，
在 PC 上跑单元测试：

```powershell
cd tools
gcc -std=c99 -Wall -Wextra -I..\main test_key_logic.c ..\main\key_logic.c -o test_key_logic.exe
.\test_key_logic.exe
```

覆盖：单击 / 双击（且不会先报单击）/ 长按不算单击 / 单次采样毛刺忽略 / 两次单击 / 50 ms 快速点按。
当前 6 项全过。

### 自测开关 `DEMO_AUTO_NAV`

`board.h` 里把 `DEMO_AUTO_NAV` 改成 1，固件会按脚本自动走一遍：
进 Start → 转屏 → 回菜单 → 移动焦点 → 进 Calibration → 回菜单 → 再进 Start。
用来在没人按按钮的情况下验证状态机、横屏、转屏不崩。
一次完整自测的日志见 [`selftest_demo.log`](selftest_demo.log)（正式固件是 0）。

## 6. 串口输出（USB-Serial-JTAG）

```
CSV,t_ms,ok,raw,delta,peak,zero,sps,page,bat_mv,pct
CSV,4228,1,7297,-826,826,8123,10,page=0,bat=3930,pct=79
CAL,shot,index,t_ms,delta      # 标定记录时逐点输出
CAL,1,0,7570,-858
```

`ok` = HX711 是否在线；`page` = 0 菜单 / 1 Start / 2 Calibration。
开机还会打一行 `HX711 tare=7963 (12 samples)`。

## 7. 已知限制 / 下一步

* **去皮只在开机做一次**：Start 页还没有手动去皮入口（下一步可以在 Start 页长按 K1 去皮）。
* 标定值目前只有 `span`/`noise`；**grams 的标定（放已知砝码算 c/g）还没做**，
  Start 页的 `1000 c/g` 仍然是写死的名义值。
* 10 SPS 看不清“释放/撞击/余震”这三段；要抓这几毫秒得上压电片或 ADS1220。
* 单击有 280 ms 判定延迟（双击窗口），换来的是可靠的双击。
* 菜单页双击 KEY1 不做任何事（没有上一级可退）。
* 高亮按钮目前整块变色，没有做圆角/阴影；8x8 字体只能在 8 的倍数上排版。

---

## 8. 显示问题排查记录（两个独立 bug，都已解决）

### 8.1 紫色屏 + 按键没反应 → 绘制完忘了 `lcd_flush()`

`screen_menu()` / `screen_start()` / `screen_calib()` 只往帧缓冲里画，**从来没有调用 `lcd_flush()`**。
于是屏上永远只有 `lcd_init()` 里那一次背景色刷新，而 `C_BG(0x1082)` 经面板反色后是**淡紫色**。
按键其实都在正常工作（串口 CSV 的 `page=` 会变），只是画面从来不更新。

教训：**`esp_lcd` 是“画到缓冲 + 手动送屏”的模型，漏了 flush 不会报错**，
串口一切正常，特别容易误判成硬件/初始化问题。看到“整屏一个淡色、按键没反应”先查 flush。

### 8.2 雪花/噪点 → 帧缓冲在 DMA 发送期间被改写

现象：开机菜单整屏**雪花/噪点**，内容完全认不出（不是偏移、不是反色）。

排查手段：开机 1.5 s 纯色（20/26/40 MHz 各一张）+ 彩条 + 1px 黑白棋盘，
配合串口打印每帧耗时与“draw/wait”拆分（`board.h` 的 `LCD_BOOT_SWEEP` / `LCD_BOOT_TEST`）。

结论与修复：

| 改动 | 为什么 |
|---|---|
| 每帧等 `on_color_trans_done` 再返回 | `esp_lcd` 的 SPI 发送是**异步**的，`draw_bitmap()` 排进 DMA 就返回；旧代码紧接着往同一块帧缓冲里画下一帧 → 边发边改，屏上就是花屏 |
| 整帧**一次** `draw_bitmap`（不做分条） | 见下面的 tick 坑，分条会慢十几倍 |
| `CONFIG_FREERTOS_HZ=1000` | **每次 `draw_bitmap` 调用固定多花 1 个 FreeRTOS tick**：100 Hz 时 = 10 ms/次，30 条 → 295 ms/帧（3.4 fps）；1 kHz 后 = 1 ms/次 |
| `max_transfer_sz` 给到整帧大小 | 驱动按它分配 DMA 描述符，太小会限制单次事务长度 |
| SPI 26 MHz（默认） | 实测 40 MHz 也干净（扫描里纯蓝那张没问题），只是先保守用 26 MHz |

实测带宽（135×240×2 = 64 800 B/帧）：

| SPI | 每帧 | 等效带宽 |
|---|---|---|
| 26 MHz | **20.5 ms** | 3.16 MB/s |
| 40 MHz | **13.6 ms** | 4.9 MB/s |

现在 20 fps 的 Start 页只用掉一半预算；如果想更快，把 `board.h` 的 `LCD_SPI_MHZ` 改成 40 即可。
---

## 9. 曲线回放窗口 + A~F 相位切分

工具：[`tools/arm_curve.py`](tools/arm_curve.py)（Windows，只用 Python 标准库 + Pillow，不需要装 pyserial）

```powershell
cd G:\dsh-workspace\clicker_sensor\firmware\s3_clicker\tools
python arm_curve.py            # 复位设备 → 读 flash 里三次标定曲线 → 开窗
python arm_curve.py --live     # 边打边看（读 CAL 流，窗口 0.4 s 刷新一次）
python arm_curve.py --file cal.log
python arm_curve.py --png out.png   # 不开窗，只出图
```

窗口内容：横轴时间（s），纵轴响片弯曲程度（counts，已按基线归零、方向归一化成正=更弯），
三箭各一张子图，叠了相位底色和 a/b/d/e 参考线。

### 相位定义（按你的描述实现）

| 相位 | 物理过程 | 检测方法 |
|---|---|---|
| **A** 装箭 | 响片被大幅掰开 | 前 40% 里第一个显著局部极大 → `a` |
| **B** 搭在箭杆上 | 相对稳定，轻微震颤 | A 之后一小段里的局部低谷，取中位数为 `b` |
| **C** 拉弓 | 在 `b` 附近缓慢线性变化 | B 到 D 之间 |
| **D** 到箭头最粗处 | 弯曲缓慢变大到最大 | B 之后、断崖之前的最大值 → `d` |
| **E** 向尖端移动 | 弯曲慢慢减小 | D 之后到断崖之前的最小值 → `e` |
| **F** 划过尖端/击中响片座 | 断崖式下降 + 短暂震动 | 单样本跌幅超过 `max(4×中位, 12%×量程)` 的第一处 |

每个相位边界时间 `tA…tF` 会打印在控制台，也会画在图上（A/B/C/D/E/F 字母 + 竖线）。

### 数据从哪来

1. **flash**（推荐）：标定完三箭后固件把原始曲线写进 NVS；工具会复位设备，固件开机 dump 一次
   `CDUMP,shot,idx,t_ms,delta`。也可以**在菜单长按 KEY1** 手动触发 dump。
2. **实时**：记录过程中固件逐点打印 `CAL,shot,idx,t_ms,delta`。
3. **日志文件**：上面两种格式的日志都能离线回放。

### 已知限制

10 SPS 只能分辨 A~E；**F 段的“断崖”只有 0~1 个采样点**，后面的震动更是完全采不到。
想量化 F 必须上压电片或 ADS1220（见 `../../NOTES.md` 第五节）。
---

## 10. 最多 10 次标定记录 + 电脑端可变速度回放

### 存储

分区表为自定义（[`partitions.csv`](partitions.csv)）：

```
nvs 0x9000/24K | phy_init 0xf000/4K | factory 0x10000/3M | cal 0x310000/2M | shotlog 0x510000/512K | trace 0x590000/2M
```

（v0.3.3 起 factory 从 2 MB 增到 3 MB，cal/shotlog/trace 整体后移 1 MB；从旧布局升级需要先备份后还原这三个数据分区。）

- 每条记录 = 一次标定（3 箭）：**HX711 响片曲线 + BMI270 六轴**
  - HX：每箭最多 400 点（10 SPS × 40 s），`int32 delta` + `uint16 dt_ms`
  - IMU：每箭最多 **2000 点（100 Hz × 20 s）**，6×`int16`（已整轴取反）
  - 一条记录约 83 KB
- 环形槽位：**10 个 96 KB 槽**，第 11 次标定覆盖最旧的那条（槽位 = seq % 10）
- 最新的 `span/noise` 仍然写 NVS（菜单和 Start 页要用）

### 串口 dump 格式（二进制帧）

```
BLOB,<seq>,<slot>,<len>\n   +   <len> 字节原始记录  +  \n
...
CDONE,<count>
```

记录内布局（固件 `calibration.h`）：

```
0x0000 头：magic "CAL2"、seq、uptime_ms、span、noise、nshots、imu_rate
0x0040 每箭 32 B：n_hx、n_imu、dur_ms、hx_base
0x1000 HX delta   3×400×int32
0x22C0 HX dt_ms   3×400×uint16
0x2C20 IMU        3×2000×6×int16
```

- 触发：**插着 USB 时开机会自动发一遍**（`usb_serial_jtag_is_connected()` 判断），或**菜单长按 KEY1**
- ⚠ 二进制帧要求关闭 LF→CRLF 翻译，固件已在 `app_main` 里调用 `usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF)`

### 回放工具

[`tools/cal_replay.py`](tools/cal_replay.py)

```powershell
cd G:\dsh-workspace\clicker_sensor\firmware\s3_clicker\tools
python cal_replay.py              # 自动复位设备、读回全部记录、开窗
python cal_replay.py --file d.log # 离线回放
python cal_replay.py --png out.png
```

窗口：
- 左边列出所有记录（`#seq span noise N箭 HX点数 IMU点数`），点一下切换
- 右边三块图共享一条时间轴：**响片 delta** / **姿态角（roll,pitch 度）** / **角速度（dps）**
- 姿态角由加速度算：`roll = atan2(ay,az)`、`pitch = atan2(-ax, √(ay²+az²))`
- 倒装/歪装适配（左侧「姿态」框）：
  - **翻转 X/Y/Z**：给对应轴乘 −1（设备倒着绑时先试这个）
  - **以起始姿态为 0°**：用每箭开头 1 秒的中位数当 0°。勾上后曲线显示"相对弓举平姿态的变化"，
    右侧还会显示"起始 r0/p0"（也就是安装夹角，比如你说的 20°）
  - 验证安装角：先取消"以起始为 0°"，看绝对 roll/pitch 是否≈±20°；不对就勾翻转轴
- **速度 0.25× / 0.5× / 1× / 2× / 4× / 8×**，可暂停、可拖进度条、可回到开头
- 红色竖线是播放头，右边实时显示当前 delta、当前箭、当前相位（A~F）和六轴数值
- 响片图上叠了相位底色、字母与 `a/b/d/e` 参考线（切分算法同第 9 节）
- `--save out.bin` 可以把读到原始字节存下来，之后用 `--file out.bin` 离线回放
---

## 11. 墙面投影：瞄准点轨迹

[`tools/wall_view.py`](tools/wall_view.py)

```powershell
cd G:\dsh-workspace\clicker_sensor\firmware\s3_clicker\tools
python wall_view.py                 # 读设备记录
python wall_view.py --file rec.bin  # 离线
python wall_view.py --synth --png x.png
```

把设备的姿态变化换算成「瞄准点在竖直墙面上的落点」，画成 2D 轨迹（cm）：

```
X = D · tan(Δyaw)      Δ 相对第一帧
Y = D · tan(Δpitch)
```

- `D` 是到墙的距离，按钮切换 **2 / 5 / 10 / 18 m**
- **绕瞄准轴（roll）转动不会让落点移动** —— 物理上转弓的横滚不改变射向
- 因此**和设备怎么绑、装成 20° 还是 0° 都无所谓**，只用到相对转角
- 姿态由 **陀螺积分 + 加速度修正**（互补滤波）得到；没有磁力计，**yaw 会缓慢漂移**

窗口：左边选记录，右边大方格是墙面（原点 = 开始时的瞄准点，同心圈 5/10/20/50/100 cm），
轨迹带播放头，支持 0.25×~8× 变速、拖进度、导出 PNG。
---

## 12. 时间同步：响片与 IMU 共用一条时间轴

记录时两路数据用**同一个单调时钟**（`esp_timer`）打时间戳，所以回放时能真正对齐：

| 数据 | 采样率 | 时间信息 |
|---|---|---|
| 响片（HX711） | 10 SPS | 每箭存 `hx_start_ms`（第一条样本相对「K1 按下」）+ 每点 `dt_ms` |
| IMU（BMI270） | 100 Hz | 每箭存 `imu_start_ms` + 每点 `dt_ms` |
| 三箭之间 | — | 每箭存 `session_ms`（这次 K1 按下相对「本次标定开始」） |

- **t=0 就是按下 K1 开始记录的那一刻**（每箭各自从 0 开始）
- 回放工具用 `session_ms` 把三箭放到**同一条真实时间轴**上（不再人为插间隔）
- 记录期间主循环提到 **100 Hz**，HX711 的读取延迟 ≤10 ms（原来 25 ms）
- 仍然存在的物理限制：
  - HX711 是硬件 10 SPS，第一条样本会晚 **0~100 ms**（取决于芯片内部转换相位），这个偏移已经记在 `hx_start_ms` 里
  - IMU 由 10 ms 轮询读取，实际间隔有 1~2 ms 抖动（已按真实 `dt` 记录，不是假设固定 10 ms）
  - yaw 没有磁力计，长时间会漂