# stc_toolchanger 换头插件

Klipper 触点方案换热端插件，基于 CX330换热端插件的 `my_toolchanger.py` 修改，与 `spi_stc_io` 扩展板集成，
支持**触点热端**、**拉线热端**和**普通拉线热端（本地）**混用。扩展板驱动的说明见 [README_spi_stc_io.md](README_spi_stc_io.md)。

版本：**V1.4.0**（`GET_TOOL_STATUS` 可查看，`printer['stc_toolchanger'].version` 可读取）

V1.4.0 新增：**本地热端模式**（`local`，加热棒 / 热敏直接接主 MCU、完全不经过扩展板，
`tool_modes` 默认也由 `contact` 改为 `wired`）、**换头计时统计**（`GET_TOOL_CHANGE_STATS`）、
**定制版 Mainsail 前端兼容层**（注册 `multitool` / `multitool_stats` / `multitool_offsets`
只读对象与 `T0..Tn` / `UNTOOL` / `CHANGE_TOOL` 命令别名，OrcaSlicer / Spoolman 耗材同步）。

V1.3.0 把 CX330换热端插件 `my_toolchanger.py` 里原先去掉的四项功能并回了这一个文件：**停靠坞坐标测量**
（来自独立的 `dock_measure.py`）、**停靠坞入口光电到位检测**、**工具在位 / 断料检测**、
**接触式 XYZ 对刀**。它们都是可选项：不配置对应的引脚或开关时不生效，换头流程与 V1.2 相同。

## 三种热端

| | 触点热端（`contact`） | 拉线热端（`wired`） | 普通拉线热端（`local`） |
|---|---|---|---|
| 加热 / 测温接线 | 走停靠通道，上到工具头后经触点接到公共通道 | 始终走扩展板上自己的固定通道 | **直接接主 MCU，完全不经过扩展板** |
| 停靠坞 | 有 | 有 | 有 |
| 换头动作 | 推入、横移、拔出等 6 步 | 相同的 6 步 | 相同的 6 步 |
| 放回前确认坞位为空 | 有 | 没有 | 没有 |
| 换接期间静默公共通道 | 有 | 没有 | 没有 |
| 放回 / 上头后的链路确认 | 有，接触不良时自动重新抓放 | 没有，只做机械动作 | 没有，只做机械动作 |
| 换接期间清零加热目标 | 有 | 不需要 | 不需要 |
| 扩展板功率预算登记 | 映射到公共通道 | 登记占用（供坞内功率豁免） | **不登记，完全不碰扩展板** |
| `t<n>_channel` | 必填 | 必填 | **可不配（留空）** |

拉线热端在停靠坞里和在工具头上时，通道都是链接状态，扩展板无法区分它在哪，
所以拉线热端没有链路检测，开机时也无法自动判断它是否在工具头上。

普通拉线热端（`local`）的加热棒和热敏直接接到主 MCU，完全不经过扩展板：它和拉线热端一样
只做机械抓放、不做链路检测，区别是连扩展板的功率预算登记也跳过，因此 `t<n>_channel` 可以不配。
它的加热器仍按标准 `[extruder]` / `[extruderN]` 配置，只要把 `heater_pin` / `sensor_pin`
填成主 MCU 的原生引脚即可。机械换头路径与其他两种完全一样。

## 文件位置

换头插件和扩展板驱动放在同一个仓库里，相关文件如下：

```
spi_stc_io/
├── klipper/
│   ├── stc_toolchanger.py       # 换头插件本体 (装到 klippy/extras/)
│   ├── spi_stc_io.py            # 扩展板驱动 (换头插件依赖它)
│   ├── install.sh               # 两个模块一起安装
│   └── uninstall.sh             # 两个模块一起卸载
├── config/
│   ├── stc_toolchanger.cfg      # 换头插件配置示例 + T0.. / UNTOOL / M109 等宏
│   └── stc_toolchanger-test.cfg # 换头压力测试宏 (TOOLCHANGE_TEST)
├── tools/
│   └── import_community_modules.py  # CX330换热端插件更新后, 重新导入保留的类
└── test/
    ├── test_modes.py            # 模式、链路流程与集成功能的冒烟测试
    ├── test_wired_mode.py       # 全拉线 / 触点模式、断链保护、链路探测
    └── test_macros.py           # 配置示例里宏的语法检查
```

## 安装

换头插件随扩展板驱动一起安装，安装和更新方法见 [README.md](README.md) 的「安装」一节。
安装脚本会把 `spi_stc_io.py` 和 `stc_toolchanger.py` 都放入 `klippy/extras/`。
不配置 `[stc_toolchanger]` 配置节时，换头插件不会生效。

在 `printer.cfg` 中添加 `[stc_toolchanger]` 配置节和换头宏（示例见
[config/stc_toolchanger.cfg](config/stc_toolchanger.cfg)），重启后执行 `GET_TOOL_STATUS`
确认插件已加载。不使用换头功能时，从 `printer.cfg` 删除 `[stc_toolchanger]` 配置节和换头宏即可。

## 配置

完整示例见 [config/stc_toolchanger.cfg](config/stc_toolchanger.cfg)。

```ini
[stc_toolchanger]
tool_count: 4
stc_io: exp                       # 对应 [spi_stc_io <名>]; 不写 = 不接扩展板
#tool_modes: contact,contact,wired,local   # 每个热端的类型, 不写 = 全部拉线 (wired)
#t2_channel: P3                   # 停靠通道, 缺省 P<工具号+1>; local 热端可不配
feed_fast: 24000                  # 以下运动参数与 CX330换热端插件 相同
feed_slow: 5000
dock_shift_x: -3.5
dock_dodge_y: 14
dock_safe_y: 30
t0_dock_x: 232
t0_dock_y: -20
# ... 每个热端一组 t<n>_dock_x / t<n>_dock_y
#dock_measure_pullback_y: 30        # 测坞: 归零前沿 Y 退出安全距离 (mm, 带方向)
#dock_arrive_pin: ^PA0              # 入口光电引脚; 不写 = 不做入口到位检测
#tool_presence_sensor: tool         # 工具在位 / 断料检测用的 [filament_switch_sensor <名>]
#calibration_pin: ^STOP8            # 接触式对刀器引脚; 不写 = 不启用对刀命令
```

`t<n>_dock_x/y` 是坞坐标的初始值。用测坞功能（见「停靠坞坐标测量」）保存过的热端，
开机时改用变量文件里测得的坞坐标。

`[spi_stc_io exp]` 里必须配置 `common_channel`（触点热端的工具头触点线）。
没有触点热端（全部是拉线 `wired` 或本地 `local`）时，`[spi_stc_io]` 里可以不配 `common_channel`；
若全部热端都是本地 `local`，则加热完全不经过扩展板，`stc_io` 也可以不配（整块只做机械换头）。

### 配置项

| 配置项 | 默认值 | 说明 |
|---|---|---|
| `stc_io` | 空 | 对应的 `[spi_stc_io <名>]`。不写则所有热端只做机械动作 |
| `tool_modes` | 全部 `wired` | 每个热端的类型（`contact` / `wired` / `local`），逗号分隔，个数等于 `tool_count` |
| `t<n>_channel` | `P<n+1>` | 第 n 个热端的停靠通道。各热端不能重复，也不能等于公共通道；`local` 热端可留空不配 |
| `link_retry` | `3` | 入坞 / 上头确认失败后自动重新抓放的次数，`0` = 不限 |
| `link_retry_wait` | `0.5` | 每次重新抓放后的静置时间（秒） |
| `first_confirm_timeout` | `3.0` | 第一次切换动作之后，等待链路接通的时间（秒） |
| `retry_confirm_timeout` | `5.0` | 从第二次切换开始，每次切换动作之后等待链路接通的时间（秒） |
| `verify_delay` | `0.5` | 重新抓放前定位热端位置时的等待（秒） |
| `boot_detect_delay` | `3.0` | 开机后延迟多少秒执行工具检测 |
| `boot_timeout` | `1.0` | 开机工具检测中每个通道的等待（秒） |
| `link_recover_delay` | `3.0` | 打印中当前热端断链持续多少秒后自动恢复，`0` = 关闭 |
| `link_recover_resume` | `True` | 自动入坞切换成功并到温后是否自动恢复打印 |
| `clear_target_on_switch` | `True` | 换接期间是否清零该热端的加热目标，`False` 表示保持目标温度直接切换 |
| `strict_dock_occupancy` | `False` | 严格坞位检查：放回前要求其余触点热端都在各自的停靠坞里应答，否则拒绝放回。没有装齐热端的机器不要开启 |
| `absent_tools` | 空 | 没有装在打印机上的热端编号（逗号分隔，如 `3,4`）。开机检测不再追究它们的下落，也不能抓取 |

运动参数（`feed_fast`、`feed_slow`、`dock_shift_x`、`z_hop` 等）以及可选项
（换头升流 `toolchange_current`、坞内擦嘴 `dock_wipe_*`、回抽接管
`toolchange_managed_retract`、对象排除 `exclude_object_cancel_all`、共用挤出电机
`shared_min_extrude_temp`、入口光电 `dock_arrive_pin`、工具传感器 `tool_presence_*`、
接触式对刀 `calibration_*`）的名称和含义与 CX330换热端插件 `my_toolchanger` 相同。
测坞的参数 `dock_measure_*`、`dock_variable` 与独立的 `dock_measure` 插件相同。

## 停靠坞坐标测量

人工把喷嘴对准某个停靠坞，插件记下当前位置，沿 Y 退出安全距离后依次归零 X、Y，
再用步进电机的净位移反算出刚才那个点的机器坐标。测得的坐标写入变量文件
（键名默认 `dock_positions`），**保存后立即生效**，重启后自动读取。

```
DOCK_MEASURE_UNLOCK                # 只解锁 XY 电机（Z 保持），手动把滑架拖到测量点
MEASURE_DOCK_POSITION T=2          # 测量并保存为 T2 的坞坐标
MEASURE_DOCK_POSITION              # 只测量并报告当前点的机器坐标，不保存
DOCK_MEASURE_REPORT                # 显示本次启动后最近一次测量结果
```

1. 执行 `DOCK_MEASURE_UNLOCK`，手动把滑架拖到喷嘴正对停靠坞的位置（夹紧热端时工具头的位置）。
2. 保持 Z 高度不变，执行 `MEASURE_DOCK_POSITION T=<头号>`。
3. 测量结束时滑架停在 XY 归零处。

注意：

- 测量前不需要归零。解锁后拖动到位时坐标是未知的，沿 Y 的退让不受限位保护，
  `dock_measure_pullback_y` 的方向和距离必须保证不会把滑架推出 Y 行程。
- 保存前会检查坞坐标和出入坞路径（横移、避让、安全入口）是否都在 XY 行程内，超出则不保存。
- 打印、暂停、换头或对刀期间不能测量。只支持 CoreXY / Cartesian 运动学。
- 变量文件里超出 `tool_count` 的记录不参与换头，会原样保留。
- 不要同时加载独立的 `[dock_measure]` 配置节，它和本插件注册的是同一组命令。

`GET_TOOL_STATUS` 会标出每个坞坐标的来源（配置文件或测坞）。

## 停靠坞入口光电到位检测

在停靠坞入口安装光电开关并配置 `dock_arrive_pin` 后，释放旧头时走到入口要等运动走完、
光电触发后才推入底座，用来发现丢步。未到位时不推入，热端仍在工具头上：

- 打印中：暂停任务，检查后可以 `RESUME` 或手动处理。
- 不在打印：报错中止，换头次数不累加。

入口光电的开关状态可用 `ENABLE_DOCK_CHECK` / `DISABLE_DOCK_CHECK` 临时切换，
`GET_DOCK_ARRIVE_STATUS` 查询光电当前是否触发。连续入口模式（`dock_continuous_check`）
和其余参数与 CX330换热端插件 相同。

## 工具在位 / 断料检测

配置 `tool_presence_sensor`（一个已有的 `[filament_switch_sensor <名>]`）后可以打开两个开关：

- `tool_runout_enable`：挂着热端时启用该传感器的断料检测，换头期间临时停用。
- `tool_pickup_check_enable`：抓取后在退坞的运动队列里采样传感器，确认耗材已随新头到位；
  未确认时暂停打印，这次换头不计入次数。

## 接触式 XYZ 对刀

配置 `calibration_pin` 和对刀器中心坐标后启用，命令与 CX330换热端插件 相同：

| 命令 | 说明 |
|---|---|
| `TC_CALIBRATE TOOL=<n\|ALL> [FAST=0/1] [VERIFY=0/1] [APPLY=0/1]` | 接触式 XYZ 对刀：先测 T0 基准，再测指定热端相对 T0 的偏移 |
| `TC_CALIBRATION_SAVE` | 保存最近一组预览结果，不运动 |
| `TC_CALIBRATION_STATUS` | 查看待保存 / 最近的对刀结果 |
| `TC_CALIBRATION_QUERY_PIN` | 查询对刀开关状态 |
| `TC_CALIBRATION_REPEAT TOOL=<n> [ITERATIONS=] [DROP=]` | 重复定位测试，不改偏移 |

对刀前要关掉所有热端的加热并冷却到 `calibration_max_nozzle_temp`（默认 60℃）以下。
对刀过程中通过 `STC_CHANGE_TOOL` 换头，触点热端的链路确认照常执行。
测得的偏移写入 `t<n>_offset_x/y/z`，下次抓取该热端时套用。

## 换头流程

以触点热端为例，拉线热端只执行其中的机械动作：

1. **放回旧热端**
   - 保存并把它的加热目标清零。触点换接瞬间热敏读数会跳变，目标不为 0 时
     Klipper 的加热检查会据此关机。
   - 清除通道映射，走到停靠坞入口。配置了入口光电时先确认光电已到位，再确认停靠通道
     为断链（坞位为空），任一项不满足则不推入（坞位被占时报错中止）。
     探测在走位之前就开始，走位结束后直接读结果。
   - 挂起公共通道和停靠通道，执行放回动作，然后恢复停靠通道并退出停靠坞。
   - 等待停靠通道恢复链接。等不到时先判断热端实际位置，再自动重新抓取、放回，
     最多 `link_retry` 次。
   - 确认成功后恢复加热目标；重试用尽则保持目标为 0 并报错中止。确认成功的同时就恢复
     公共通道并开始探测，供下一步直接读取。
2. **确认工具头为空**，然后等新热端到温。这一步的探测在放回确认时已经开始，通常直接
   读结果即可。
3. **抓取新热端**
   - 确认停靠通道为链接（热端在坞内），否则中止。
   - 进入停靠坞前挂起公共通道；夹紧后把热端的通道映射到公共通道，再恢复公共通道。
   - 等待工具头线恢复链接，失败时按热端实际位置重新放回或重新抓取。
4. 套用该热端的偏移 `t<n>_offset_x/y/z`（可加 `t<n>_fixed_dx/dy`）。

新热端已经到温时，一次正常换头按参数估算大约 3 秒。如果新热端离目标温度超过 2℃，
插件会先等它升到「目标 - 2℃」再抓取，这段时间取决于加热速度。

### 换接期间是否清零加热目标

默认（`clear_target_on_switch: True`）在放回、抓取之前先把该热端的加热目标清零，链路确认成功后再恢复。
原因是触点换接的一瞬间热敏读数会失真，目标不为 0 时 Klipper 的加热检查可能把它判成"加热不达标"而关机。

设为 `False` 时换接期间保持目标温度、继续加热，直接切换。代价是触点接触不良、需要重新抓放时，
读到失真温度或读不到温度（超过 40 秒显示 -200）有关机风险。打印中断链后的自动恢复不受此项影响，
仍会先清零目标。无论怎么设置，链路重试用尽、坞位被占用等失败情况都会把加热目标清零。

## 热端断链时的处理

断链（小板失联）在几十毫秒内就能检出。检出之后按情况处理：

| 情况 | 处理 |
|---|---|
| 换头过程中（放回、抓取、自动重新抓放） | 属于正常现象。插件在换接前清零该热端的加热目标，并告知 `spi_stc_io` 这是换接窗口，温度显示继续沿用最后一次读数 40 秒 |
| 打印中，当前热端断链 | 持续 `link_recover_delay` 秒后：暂停打印 → 清零加热目标 → 自动放回停靠坞再重新抓取一次（含链路确认和重试）。成功后恢复加热目标，到温后恢复打印（`link_recover_resume`）；失败则保持暂停、加热目标保持为 0 并提示 |
| 打印中，停靠的备用热端断链 | 由 `spi_stc_io` 清零该热端的加热目标并告警，不中断打印 |
| 不在打印时（含暂停状态） | 由 `spi_stc_io` 直接清零加热目标并告警，不做入坞切换 |
| 未启用换头插件、或关闭了自动恢复 | 打印中当前热端断链时，温度显示在 `adc_abnormal_delay`（默认 5 秒）后改为 -200，由 Klipper 的加热检查停机 |

同一次断链只做一次自动入坞切换；链路恢复后重新计时。结果记录在
`printer['stc_toolchanger'].link_recover_result`。

## 换头失败后的状态

链路确认重试用尽时，插件把该热端的加热目标清零并报错：

- **打印中**：报错会让 Klipper 直接结束打印（进入错误状态，并执行 `on_error_gcode`，
  默认关闭所有加热），不会暂停。保持暂停的只有两种情况：断链自动恢复失败、入口光电未到位。
- **放回失败**（热端可能已在停靠坞）：工具记录仍是“旧头在工具头上”。确认热端的实际
  位置后执行 `TC_BOOT_DETECT` 重新检测，或用 `SET_CURRENT_TOOL T=<实际工具号>` 修正。
- **抓取失败**（工具记录为空载）：重试用尽前插件会最后定位一次热端。
  - 热端仍在停靠坞：不封锁工具头，执行 `SET_CURRENT_TOOL T=-1` 确认后可以重新换头。
  - 热端已离开停靠坞、工具头线又读不到它：封锁工具头。热端在工具头上时，排除接触问题后
    执行 `SET_CURRENT_TOOL T=<头号>`；不在工具头上时执行 `SET_CURRENT_TOOL T=-1`。

`SET_CURRENT_TOOL` 执行时会直读链路，记录与读数矛盾时给出提示（例如填了 `T=2`，但 T2 的
停靠通道仍在应答），提示不拦截。

`link_recover_delay` 必须明显小于 `spi_stc_io` 的 `adc_abnormal_delay`（默认 5 秒），否则打印中
断链时会在加热目标被清零之前触发加热检查停机。两者太接近时，启动日志里会有配置告警。

## 开机工具检测

开机 `boot_detect_delay` 秒后，插件按扩展板链路判断哪个触点热端在工具头上：

- 恰好一个触点热端不在停靠坞：把它的通道映射到公共通道验证，链接则记为当前工具。
- 多个触点热端不在停靠坞：无法辨别，按空载处理并给出警告。
- 所有触点热端都在停靠坞：如果有拉线 / 本地热端，则采用上次保存的 `current_tool`
  （且它是拉线 / 本地热端时），并提示这个结果未经链路验证。

随时可以执行 `TC_BOOT_DETECT` 重新检测。结果与实际不符时用
`SET_CURRENT_TOOL T=<实际工具号>` 修正。

链路只能发现“会应答的小板”。有触点热端不在自己的坞里、工具头线又读不到它时，无法区分
它是被收起来了，还是正夹在工具头上但小板失联。后一种情况下“工具头为空”的检查同样看不到它，
再抓别的热端就会带着它撞上坞排。所以这时插件会**封锁工具头**：工具记录为空载，但拒绝抓取
任何热端，直到确认实际位置后执行 `SET_CURRENT_TOOL T=<实际工具号>`（空载为 `T=-1`）解除。
`GET_TOOL_STATUS` 和 `printer['stc_toolchanger'].head_blocked` 会显示封锁原因。

没有装在打印机上的热端把编号写进 `absent_tools`，开机检测就不会因为它们封锁工具头。
拉线 / 本地热端不参与这项判断。

## 坞位占用检查的范围

放回前会确认目标坞位为空，依据是该坞位的通道没有小板应答。坞里的小板损坏或完全不应答时，
这个坞位会被当成空的。开启 `strict_dock_occupancy` 后，放回前还会要求其余触点热端都在
各自的停靠坞里应答，有热端下落不明就拒绝放回。只装了部分热端的机器不要开启，
或者把没装的热端写进 `absent_tools`。

## 链路看门狗联动

在 `[spi_stc_io <名>]` 里开启 `link_watchdog_interval` 后，把 `watchdog_tool_macro`
设为 `_STC_TOOLCHANGER_SYNC`。看门狗自动同步通道映射后，插件会把"当前工具"的记录
同步更新。换头插件会把看门狗的停靠通道表限定为触点热端的停靠通道。

## G-code 命令

| 命令 | 说明 |
|---|---|
| `STC_CHANGE_TOOL T=<n\|-1>` | 切换到指定工具，`-1` 为卸载 |
| `SET_CURRENT_TOOL T=<n\|-1>` | 只修改当前工具记录，不做动作 |
| `GET_TOOL_STATUS` | 当前工具、各热端类型 / 通道 / 链路、坞坐标及其来源、升流状态 |
| `TC_BOOT_DETECT` | 重新执行开机工具检测 |
| `DOCK_Y_CLEAR T=<n> [X= Y= END_X=] [FEED=]` | 坞区过渡走位（划线宏使用） |
| `GET_TOOL_CHANGE_COUNT` / `RESET_TOOL_CHANGE_COUNT` | 查询 / 清零累计换头次数 |
| `GET_TOOL_CHANGE_STATS` | 输出换头计时统计（本次打印 / 历史累计：次数、总耗时、释放 / 抓取 / 等温分阶段） |
| `SET_TOOL_SPOOL_ID TOOL=<n> SPOOL_ID=<id>` / `SYNC_ORCA_LANE_DATA` | 前端耗材同步：设置工具的 Spoolman 料盘 ID / 手动刷新 OrcaSlicer lane_data |
| `SET_TOOLCHANGE_CURRENT CURRENT=<A>` | 修改换头电流，`0` = 关闭 |
| `GET_SHARED_HOTEND_GUARD` | 查看共用挤出电机当前的挤出许可 |
| `DOCK_WIPE_PREFLIGHT` / `DOCK_WIPE_ARM` / `DOCK_WIPE_RECOVER` / `DOCK_WIPE_OFF` / `DOCK_WIPE_CHECK` | 坞内擦嘴（同 CX330换热端插件） |
| `TOOLCHANGE_START_HANDOFF` | 记录划线末端的回抽（同 CX330换热端插件） |
| `MEASURE_DOCK_POSITION [T=<n>]` / `DOCK_MEASURE_REPORT` / `DOCK_MEASURE_UNLOCK` | 停靠坞坐标测量 |
| `GET_DOCK_ARRIVE_STATUS` / `ENABLE_DOCK_CHECK` / `DISABLE_DOCK_CHECK` / `DOCK_CONTINUOUS` | 入口光电到位检测（需配置 `dock_arrive_pin`） |
| `SET_TOOL_SENSOR` / `GET_TOOL_SENSOR_STATUS` / `VERIFY_TOOL_SENSOR` | 工具在位 / 断料检测 |
| `TC_CALIBRATE` / `TC_CALIBRATION_SAVE` / `TC_CALIBRATION_STATUS` / `TC_CALIBRATION_QUERY_PIN` / `TC_CALIBRATION_REPEAT` | 接触式 XYZ 对刀（需配置 `calibration_pin`） |

`get_status` 提供 `current_tool`、`is_changing`、`tool_modes`、`channels`、`link_lost`
（断链的触点热端列表）、`heater_window`、`boot_result` 等，集成功能的状态在
`dock_measurement`、`dock_arrive`、`dock_entry_flow`、`tool_presence`、`nozzle_calibration` 里。

## 与 CX330换热端插件 my_toolchanger 的差别

- **新增**：扩展板集成（见上文）、触点 / 拉线 / 本地（纯主 MCU 加热）混合模式、
  开机工具检测、换接期间清零加热目标、工具偏移可加 `t<n>_fixed_dx/dy`、
  换头计时统计（`GET_TOOL_CHANGE_STATS`）、定制版 Mainsail 前端兼容层
  （注册 `multitool` / `multitool_stats` / `multitool_offsets` 只读对象与命令别名、
  OrcaSlicer / Spoolman 耗材同步）。
- 停靠坞坐标测量来自独立的 `dock_measure` 插件（Y 退让后先归零 X 再归零 Y），
  坐标保存在变量 `dock_positions`；CX330换热端插件内置的测量是先归零 Y 再归零 X，保存在
  `tool_dock_positions`。换头插件不读取 `tool_dock_positions`。
- 入口光电、工具在位 / 断料检测、接触式对刀、换头升流、坞内擦嘴、对象排除、
  共用挤出电机保护的配置项和命令与 CX330换热端插件 相同。

CX330换热端插件 `my_toolchanger.py` 更新后，可以执行
`python spi_stc_io/tools/import_community_modules.py` 把换头插件里保留的 CX330换热端插件类重新导入。
注意这个脚本会整段替换标记行 `# RETAINED_COMMUNITY_CLASSES` 之后的内容：本插件在
`SharedHotendGuard` 里加了一个 `extrusion_allowed()` 方法（换头流程用它预判抓取后能否回抽），
重跑脚本会把它覆盖掉，需要重新加回。

## 换头压力测试

[config/stc_toolchanger-test.cfg](config/stc_toolchanger-test.cfg) 提供轮询换头的压力测试，按 T0→T1→…→T0 的顺序
循环切换，用来检验换头动作和链路确认是否稳定：

```
TOOLCHANGE_TEST                       # 默认 1000 次切换
TOOLCHANGE_TEST CYCLES=10000          # 自定义次数
TOOLCHANGE_TEST TOOLS=0,2             # 只在指定的热端之间轮换
TOOLCHANGE_TEST DWELL=0.5 REPORT=25   # 每次切换后的等待时间、进度汇报间隔
TOOLCHANGE_TEST_ABORT                 # 中途终止，当前这一轮结束后停止
```

开始前需要先归位，并确保工具头上有一个热端；建议冷测（各热端目标温度清零），否则每次换头都会等到温。
测试宏只负责发切换指令和记录次数，校验和自动重新抓放由插件完成，失败时会报错中止。

## 测试

```bash
python -B spi_stc_io/test/test_modes.py    # 模式、链路流程与集成功能
python -B spi_stc_io/test/test_wired_mode.py  # 全拉线 / 触点模式、断链保护、链路探测
python -B spi_stc_io/test/test_macros.py   # 配置示例里宏的语法 (需要 jinja2)
```

测试用空壳对象代替 Klipper 和扩展板，检查配置解析、触点热端放回 / 抓取时的
调用顺序和重试次数、拉线热端不产生链路调用、开机工具检测、打印中断链后的自动恢复，
以及测坞坐标的读取 / 保存 / 生效、入口光电未到位时的暂停与报错。
入口光电的连续模式、工具传感器的采样、接触式对刀的运动和真实扩展板链路需要在机器上验证。

## 许可证

GNU GPLv3。基于 CX330换热端插件 `my_toolchanger.py` 修改。
