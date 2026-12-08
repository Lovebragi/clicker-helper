# 响片相位识别 — 设计笔记

> 状态：**设计已确认，暂不实现。** 等设备装到弓把上再继续。

## 一、用户描述的射击周期（基于响片应变信号）

| # | 阶段 | 信号特征 | 物理含义 |
|---|---|---|---|
| 1 | 装箭 | 大幅弯曲（最厉害） | 箭尾卡进弦，箭杆把响片顶起 |
| 2 | 就位 | 相对稳定 | 箭卡在箭杆上，准备拉弓 |
| 3 | 拉弓 | 逐渐变弯 | 箭头锥面推进，响片接近最粗处 |
| 4 | 过最粗点 | 缓慢回收 | 越过最粗点，向箭头尖端移动 |
| 5 | 释放 | 快速回收 | 箭头拉过响片，响片脱开 |
| 6 | 撞击 | 尖锐跳变 + 震动 | 响片击中响片座 |
| 7 | 余震 | 短暂持续振动 | 箭已射出，弓把带动响片震动 |

## 二、交互设计

- **按钮 A**：按一下 → 开始录制；再按一下 → 结束录制
- **按钮 B**：预留（可能用于标记/取消/切换模式）

## 三、硬件现状

| 项 | 值 |
|---|---|
| 按钮 A | GPIO9（板载 BOOT） |
| 按钮 B | 待定（**RESET 是 EN 脚，只能重启，不能当输入**） |
| 采样率 | **10 SPS**（HX711 模块 RATE 接地，硬件锁死） |
| 数据格式 | `t_ms,delta` |

## 四、实现状态

- 固件源码：`firmware/clicker_rec/`（**已写，未烧录**）
- 功能：A 键启停录制，输出 `t_ms,delta`，自动去皮
- 相位分割：计划放在 PC 端用 Python 做，阈值可调，便于反复试

## 五、关键限制

**10 SPS 对第 5、6 阶段不够。**

- 释放 + 撞击总共只有几毫秒
- 10 SPS 下只有 1–2 个采样点，测不出"响"的精确时刻
- 解决：弓把上贴**压电片**，独立打时刻戳（µs 级）

## 六、待办（装到弓把之后）

1. 把整套装到弓把上，确认走线不挡箭、不挡视线
2. 烧录 `clicker_rec` 固件
3. 录 3–5 次完整射击，看信号形状是否符合上表
4. 用 Python 做相位分割，调阈值
5. 加压电片，补"响"的时刻
6. 再考虑要不要上 ADS1220（2 kSPS）

---

# 模块底板（方案 A）设计

> 状态：**等尺寸**。用户先买电池，到货后量尺寸再画 Gerber。

## 网表

| 网络 | SuperMini | HX711 | 其他 |
|---|---|---|---|
| 3V3 | `3.3` | `VCC` | 电池 +（经开关） |
| GND | `G` | `GND` | 电池 −、按钮 − |
| DT | GPIO4 | `DT` | — |
| SCK | GPIO5 | `SCK` | — |
| E+ | — | `E+` | 接线端子 1 |
| E− | — | `E−` | 接线端子 2 |
| A+ | — | `A+` | 接线端子 3 |
| A− | — | `A−` | 接线端子 4 |
| BTN | GPIO9 | — | 按钮 + |

预留 TP4056 焊盘：B+ / B− / OUT+ / OUT−。

## 板子构成

- SuperMini 母座（2×8，2.54mm）
- HX711 模块母座（4+6，2.54mm）
- 电桥 4P 螺钉端子（5.08mm）
- 电池 2P（JST 1.25 或 2.0）
- 按钮 2P
- **无贴片元件**，自己焊排母即可

## 等这三个尺寸

1. SuperMini 两排针的**中心距**
2. HX711 模块**外形** + 两排针**中心距**
3. 电池**长×宽×厚**

拍照时把模块并排放在**尺子旁边**俯视拍，可以按比例换算。

## 交付物

1. Gerber + 钻孔文件（直接传嘉立创）
2. 板框/开孔图（给 3D 打印外壳）
3. 装配说明

---

# S3 板（M5StickS3 / K150）全外设固件 s3_all

> 状态：**已编译、已烧录、设备上跑通**（2026-12-08 01:04，COM8）

把屏 + BMI270 + HX711 + 双按键一次性 bring-up：屏上 3 页 UI（SCALE / IMU / SYS），
串口同时吐 5 Hz CSV + 1 Hz INFO。代码在 `firmware/s3_all/`，细节见该目录 `README.md`。

**实测**

| 项 | 值 |
|---|---|
| PMIC | `0x06=0x1f` `0x10=0x04` `0x13=0x1b` `0x11=0x04`（出厂即此状态，读改写无副作用） |
| 电压 | VBAT 3.91 V / VIN 4.13 V / 5VOUT 4.87 V（Grove 5V 确实有电） |
| LCD | ST7789P3 初始化 OK，`gap=(52,40)`、`invert=1`、BL 高有效 |
| IMU | chip=0x24，acc ±8 g / gyr ±1000 dps，100 Hz |
| HX711 | tare≈7600，稳定 10 SPS；空载时 raw 会缓慢漂移 |
| 循环 | 20 fps（全帧 64.8 KB，40 MHz SPI 一帧约 13 ms） |

**踩过的坑（下次直接跳过）**

1. IDF 自己的 `tools/xtensa-esp-elf/...` 目录里其实是一份 PlatformIO 工具链的拷贝。
   构建时直接把 `G:\tools\platformio\packages\toolchain-xtensa-esp-elf\bin` 放 PATH 最前，
   再设 `IDF_MAINTAINER=1`（跳过版本严格校验），已固化到 `idf-env.ps1`。
2. `.ps1` 里有中文就必须存 **UTF-8 with BOM**，否则 PowerShell 5.1 按 ANSI 解码，
   GBK 双字节会吃掉换行，报「意外的标记 `}`」。
3. 串口日志不要用中文：Windows 控制台 GBK 解码 UTF-8 会变成乱码 → 运行时字符串统一 ASCII，
   注释照旧中文。
4. **整轴取反是镜像不是旋转**：三轴全取反后平放 z = −1 g，直接算横滚会得 180°。
   所以 `imu_read()` 输出取反值，`roll/pitch` 用**未取反**的原始加速度算。
5. 屏一行只有 16 个字符（8 px 字），写 UI 前先数长度，否则右边被切。
   布局可以用 `firmware/s3_all/tools/preview_ui.py` 在 PC 上先看。

---

# 界面固件 s3_clicker（菜单 / Start / Calibration）

> 状态：**已编译、已烧录、状态机自测通过**（2026-12-08 01:5x，COM8）

需求：开机两个按钮 Start + Calibration；KEY1 确定、KEY2 移动焦点、**KEY1 双击退出**；
进 Start 后横屏实时显示 HX711；Calibration 先占位。
代码在 `firmware/s3_clicker/`，细节见该目录 `README.md`。

**这一版新增的做法**

| 点 | 做法 |
|---|---|
| 横屏 | MADCTL：`swap_xy` 自带一次转置（镜像），所以横屏要 `swap_xy + mirror(0,1)` 或 `mirror(1,0)`；写成 `mirror(0,0)/(1,1)` 会左右镜像（已踩） |
| 方向持久化 | 横屏页双击 KEY2 切换，写 NVS（`lcd/land_rot`），掉电记住 |
| 双击 | 单击延迟 280 ms 判定；双击取消待定单击 |
| 按键逻辑 | 抽成纯函数 `key_logic.c`，主机 gcc 跑 6 项单元测试（单击/双击/长按/毛刺/连击/50 ms 快点） |
| 自测 | `DEMO_AUTO_NAV=1` 时按脚本自动走一遍界面，日志 `selftest_demo.log` |
| 帧率 | 主循环 40 Hz（按键 25 ms 采样），Start 页 20 fps，菜单 2 Hz |

**实测**

* `HX711 tare=7963 (12 samples)`，稳定 10–11 sps
* 自测脚本走完 `enter start → rotate → back → focus → calib → back → focus → enter start`，
  无 panic / watchdog
* 方向切换两次后在 NVS 里读出上一次的值，说明持久化生效

**2026-12-08 追加：顶部电量 + 三次射箭标定**

* 菜单/Start/Calib 顶部右侧显示电池百分比（PMIC `0x22` VBAT，开机读一次 + 每 5 秒一次 → 锂电曲线，3.91 V ≈ 77%）
* Calibration 变成真流程：SHOT 1/2/3，K1 开始/结束，三次后取中位数存 NVS（`cal/span`、`cal/noise`）
* 每点曲线从串口输出 `CAL,shot,idx,t_ms,delta`，方便在 PC 上做相位分析
* Start 页力度条满量程改用 `span × 1.1`
* 用 `DEMO_AUTO_NAV=1` 做过端到端自测（三次记录→保存），日志 `firmware/s3_clicker/cal_demo.log`

**2026-12-08 追加：曲线回放 + 相位切分**

* 固件把三次标定的原始曲线存进 NVS（每点 `int32 delta` + `uint16 dt_ms`，三次约 7 KB），
  开机自动 dump 一次，或在菜单**长按 KEY1** 手动 dump
* 工具 `firmware/s3_clicker/tools/arm_curve.py`：开窗显示「横轴时间 / 纵轴弯曲度」，
  按用户描述切分 A(装箭)/B(搭箭)/C(拉弓)/D(最粗处)/E(尖端)/F(划过+震动)，输出 a/b/d/e 与 tA~tF
* 数据源三种：flash dump（默认，自动复位设备）、`--live` 实时、`--file` 离线
* 10 SPS 对 F 段不够：断崖只有 0~1 个点，震动采不到

**2026-12-08 追加：10 次标定记录 + 回放**

* 自定义分区表：多了 512 KB 的 `cal` 分区（`0x210000`），划成 10 个 8 KB 槽，每条记录约 7.3 KB，
  第 11 次覆盖最旧一条（`slot = seq % 10`）
* 串口 dump：`CREC,seq,slot,nshots,span,noise,uptime` + `CDATA,seq,shot,idx,t_ms,delta` + `CDONE,count`
* 触发：标定完成后下次开机自动 dump；或菜单长按 KEY1
* 回放工具 `tools/cal_replay.py`：选记录、0.25×~8× 变速、拖进度、叠 A~F 相位

**2026-12-08 追加：标定同时录六轴 IMU**

* BMI270 加回 `s3_clicker`（`imu.c` + Bosch 驱动），单独开一个 100 Hz 采样任务
* 每条记录里除 HX711 曲线外，还有每箭最多 2000 点×6 轴（`int16`，已整轴取反）
* cal 分区扩到 1 MB，10 个 96 KB 槽，单条记录约 83 KB
* 记录改成**二进制帧**：`BLOB,<seq>,<slot>,<len>\n` + 原始字节；插 USB 开机自动发，或菜单长按 KEY1
* **坑**：USB-Serial-JTAG 控制台默认把 `\n` 翻成 `\r\n`，二进制数据从第一个 `0x0A` 起全部错位；
  必须在 `app_main` 里 `usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF)`
* **同步记录**：HX711 与 IMU 共用 esp_timer 时间戳；每箭存 hx_start_ms / imu_start_ms / session_ms + 每点 dt_ms，三箭回放时按真实时刻排布；记录期间主循环 100 Hz（HX 读取延迟 ≤10 ms）
* 回放窗口现在是三块图（响片/**姿态角(度)**/角速度(dps)）共享时间轴 + 播放头 + 变速；姿态支持 X/Y/Z 翻轴和“以起始为 0°”，用来适配倒装（弓举平约 20° 夹角）
* 顺带把 CSV 改成"每个 HX711 样本一行"（10 Hz），方便实时窗口和回放

**2026-12-09 声音"播放就卡死"的根因（重要）**

* 现象：只要播过音频，主循环就停在 `lcd_flush()`/电池读取之前，屏幕冻住、按键无反应；
  **无 panic、无 WDT、不重启**；关掉播放则一切正常。
* 排查过程：换数据脚 G14/G16、改功放极性、MCLK↔SCLK、I2S 描述符 2/6/12、
  播放期间禁刷屏、LCD 换 SPI3、换 `esp_codec_dev_write`、**不初始化 LCD** —— 全部无效。
  加探针后才看清：**不初始化 LCD 也照样卡死**，卡死点随 `dma_desc_num` 变化不大，
  但**只要播放路径里做了 I2C 写就必挂**（`power_spk_level()` / `audio_set_volume()`）。
* 根因：**在音频任务（priority 3）里、播放过程中向 PMIC(0x6e)/ES8311(0x18) 写寄存器**，
  与 IMU 任务（25~100 Hz，同一条 I2C）产生死锁 → 整条 I2C 总线挂死 →
  电池/功放/codec 全部读失败、主循环停摆。
* 修法：**所有 I2C 操作只在 `audio_init()`（主任务上下文）做一次**；
  播放路径只保留 `i2s_channel_write()`。
* 副产物：**I2C 总线被拉死后，ESP32 复位无法恢复，必须拔电重启**（否则开机就是 `pmic: read 0x06 failed`）。
* 另一个坑：`esp_codec_dev_set_out_vol()` 在这颗 codec 上的 0~100 映射几乎不生效（20% 比 85% 还响），
  改成直接写 `0x32`：`reg = (db + 95.5) * 255 / 127.5`，20%→-30 dB、100%→0 dB。

**注意**

* 横屏如果字是倒的，双击 KEY2 换一下方向即可，不用重编译。
* 单击有 280 ms 延迟，这是双击判定的固有代价。
* 去皮目前只在开机做一次，Calibration 做完后再加手动去皮/标定。



---

# 三份 datasheet 已读完，做成 skill：`sticks3-hardware`

> 2026-12-08 · PDF 副本在 `G:\tools\datasheets\`

| 资料 | 页数 | 有用的部分 | 没用/缺的 |
|---|---|---|---|
| ESP32-S3 TRM v1.7 CN | 1436 | 第 30 章 SPI、第 3 章 GDMA、第 27 章 I2C、第 7/8 章时钟与 strapping | CPU/PIE/加密章节和本项目无关 |
| BMI270 datasheet | 162 | §3 七步初始化、寄存器表、量程编码、I2C 时序、§8.2 轴方向 | — |
| ES8311 datasheet | 12 | I2C 地址/时序、时钟上限、串行音频格式 | **完全没有寄存器表**，init 序列要另找 Everest 手册或抄驱动 |

**对当前花屏问题最有价值的三条**（TRM 第 30 章 + 第 3 章）：

1. SPI 主机最高 80 MHz；**CPU 控制传输只有 1~64 B**；**DMA 单次传输 1~32 KB**，超过要“分段配置传输”。
2. 一条 GDMA 描述符最多 **4095 B** → 一帧 64.8 KB 要十几个描述符；描述符池紧张时会返回
   `No available dma descriptors, increase the max_transfer_sz`。
3. GDMA 能访问的内部 RAM 只有 **0x3FC88000 ~ 0x3FCFFFFF**，缓冲区必须真的落在 `MALLOC_CAP_DMA` 区。

→ 所以 s3_clicker 现在把一帧拆成 8 行一条（≤3840 B）、每条都等 DMA 完成回调，正好绕开 1 和 2。

skill 位置：`G:\dsh\skills\sticks3-hardware\`（SKILL.md + 5 个 references），触发条件写在 description 里，
以后问“SPI 最高多少 / BMI270 怎么初始化 / ES8311 地址”会直接命中，不用再翻 PDF。