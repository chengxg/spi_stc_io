# SPI STC32G IO Expander - 基于 STC32G8K64 的非实时性 IO 扩展
#
# 拓扑:
#   Klipper MCU ──SPI──▶ 板载 STC32G8K64 (纯数据转发) ──单线串口──▶ 分立 STC8H 小板
#   STC32G 用 4 个硬件串口 + 引脚复用实现 10 路串口通道, 每通道挂 1 个 STC8H 小板,
#   每个小板负责 16 路 IO (前 12 带数据槽位, 后 4 纯 IO; 物理引脚数由小板决定).
#   STC32G 只暂存收发数据, 不实现功能; IO/上拉/PWM/ADC 的实际执行都在 STC8H 小板上.
#
# 引脚命名 (11 组 × 16, P0=本机本地, P1..P10 经 UART 转发):
#   P0.0..P0.15 -> CH0(本地)   P1.0..P1.15 -> CH1   ...   P10.0..P10.15 -> CH10
#   引脚号 0-11 带 F0/F1 数据槽位 (PWM/ADC/WS2812), 12-15 仅普通 IO.
#   引脚名 P<通道>.<引脚号>: 通道号 = SPI CH 字节 = P 号 (P0=本机本地, 不经UART).
#   物理映射: P0=stc32g自身 P1=串口1通道4 P2=串口1通道2 P3=串口3通道1 P4=串口4通道1
#             P5=串口2通道1 P6=串口1通道3 P7=串口2通道2 P8=串口4通道2 P9=串口3通道2 P10=串口1通道1
#
# 通道路由 (多热端工具切换, 小板随热端移动): 逻辑通道=配置引脚用的 P 号 (工具的停靠
#   通道), 物理线=UART 线. common_channel (可选, 缺省无公共通道)=工具头公共触点线,
#   P2..P10=停靠坞各槽位专线. STC_IO_SET_ACTIVE 把活动工具的逻辑通道路由到公共线:
#   主机写固件路由寄存器 (REG_DIAG_CH_ROUTE=0x29, 固件 V1.8.0), 此后所有 SPI 帧的 CH
#   字节就是逻辑通道号 (主机不再改写 CH), 由固件决定该逻辑通道从哪根线收发并把数据
#   放进该逻辑通道自己的寄存器块. 每个寄存器块只属于一块小板, 固件在挂起/失联/换线
#   期间保留 INPUT/ADC 影子末次值 (STATUS 仍如实报失联), 换接期间不再读到清零产生的
#   全 0 / raw=0. 见 set_active_channel.
#   全拉线模式 (每个热端独立走线到自己的通道, 不配置 common_channel): 无公共通道,
#   不做路由; STC_IO_SET_ACTIVE 仅登记活动工具 (供热端功率分配豁免), 看门狗只跑
#   热敏开路联锁.
#
# 通道挂起 (REG_DIAG_CH_SUSPEND=0x27): 换接窗口工具头触点与停靠坞触点
#   短暂同时接触 -> 两线 TX 推挽互打 (电气冲突) + 小板应答串到非请求线 (幽灵应答).
#   STC_IO_SUSPEND 挂起固件对某根物理线的轮询 (不发不收, 换接前静默公共线; 位号=物理
#   线号, 作用于当时使用该线的逻辑通道); 恢复时固件 ADC_CFG 短帧探活 + 失联恢复路径
#   全量重同步. SET_ACTIVE 自动挂起活动工具的空停靠槽.
#
# 热端功率分配:多个热端
#   各自的 delta-sigma 调制器互不知情, 升温段会同时为高 (N x 单头功率), 电源撑不住.
#   heater_power_budget (W) 限制本扩展器上**所有热端** (含工具头上的) 同时为高的总功率:
#   活动工具头上的热端不限制 (全功率), 它正在加热时占用的功率实时从总预算里扣除,
#   不加热时这份功率让给停靠坞里的热端; 剩余部分作为坞内预算分配. 每个热端的
#   加热片功率用 heater_powers 按引脚声明
#   (P1.0=60, P2.0=60 ...). 分配规则: 每 tick 想开的热端向预算申请, 有余量即开;
#   余量不足则挤掉当前在开且 "近期在开比例" 最高 (且明显高于自己) 的坞内热端
#   (同 print_time 一关一开, 无重叠). 被挤下的热端在开比例随时间下降, 很快又能
#   申请成功 -> 超预算时各头分到 **自身满功率的相同比例** (功率大的瓦数相应多);
#   需求未超预算时与不分配完全一致. 任意时刻坞内总功率 <= 预算.
#   注意: 被限流的坞内热端升温变慢, 目标温度远高于当前温度时可能触发 verify_heater
#   的 "not heating" 停机, 需按实际情况调大其 check_time / max_error.
#
# 适用场景: 风扇 / LED / 舵机 / 断料检测 / 按钮 / 门开关 / 慢变量 ADC / 加热器
#   (digital_out bang-bang 与 pwm 数字模式 PID 均可, 见后文"加热器"部分)
# 绝对禁止: endstop (无 MCU 级实时通道)
# 加热器: digital_out (bang-bang) / pwm 数字模式 (写 DATA 位) 均可; 数字模式
#   delta-sigma 时间比例调功提供 PID 比例执行权. 主机 max_duration 看门狗超时关断 +
#   固件 spi_watchdog_check (2s 无 SPI) 清 DATA 兜底主机崩溃.
#   限制: ① 仅非反相脚崩溃安全 (反相 ! 脚 DATA=0=导通, 固件清 0 反而加热, 须硬件栅极
#   下拉); ② hardware_pwm=True 的固件 PWM 模式无看门狗且固件不清 PWM_DUTY, 不可用于
#   加热器; ③ 加热棒改由本扩展板控制后, 建议重新 PID_CALIBRATE.
#
# SPI 协议 (Mode 3, MSB first, STC32G 为从机), 2 字节寄存器地址 [CH, REG_TYPE]:
#   写 (4 字节): [CH, REG_TYPE & 0x7F, DATA_H, DATA_L]
#   读 (6 字节): [CH, REG_TYPE | 0x80, 0x00, 0x00, 0x00, 0x00]
#       返回:     [dummy, dummy, STATUS, DATA_H, DATA_L, x]
#       解码:     STATUS = response[2]; value = (response[3]<<8)|response[4]
#   双读 (7 字节): [CH, REG1 | 0x80, REG2, 0x00, 0x00, 0x00, 0x00]
#       byte2 非 0 即第二寄存器地址 (16-bit 读里该字节恒为 0)
#       返回: [dummy, 0x00, STATUS, V1H, V1L, V2H, V2L]
#       解码: v1 = (response[3]<<8)|response[4]; v2 = (response[5]<<8)|response[6]
#       REG2 仅影子表寄存器 (< 0x1F) 有效; ADC 轮询捎带 INPUT 用 (见 _pack_dual_frames)
#   STATUS: bit0 = 本通道 STC8H 小板失联, bit1 = STC32G 刚重启 (全局, 每帧捎带), bit7 = STC32G SPI 写队列溢出
#
# REG_TYPE (每通道独立, 16-bit, 大端, 紧密排列):
#   普通 IO (DIR/DATA/PULLUP/INPUT) 为 16 位整端口寄存器,
#   整端口读写; F0[n]/F1[n] 为每引脚寄存器, 单引脚读写 (仅前 12 脚有槽位, 语义按引脚模式).
#   0x01 DIR       1=输入, 0=输出 (bits 0-15)
#   0x02 DATA      数字输出电平 (bits 0-15)
#   0x03 PULLUP    上拉使能 (bits 0-15)
#   0x04 INPUT     输入读取 (只读, bits 0-15)
#   0x05 PWM_EN    bits 0-11, bit=1 表示该引脚为 PWM 模式 (WS2812 借用 PWM 槽位写颜色,
#                  槽位可配置, 实际驱动哪个物理引脚由小板固件决定)
#   0x06 ADC_EN    bits 0-11 (后 4 脚无数据槽位, 不支持 ADC)
#   0x07+n F0[n]   n=0..11: PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读)
#   0x13+n F1[n]   n=0..11: PWM_DUTY(PWM模式,可写) / 调试(ADC模式,只读)
#
# version: V1.10.5 2026-12-17 新增命令 STC_IO_LED_MODE (需主控固件 V1.9.0+ / 喷头小板 V2.8.0+
#          或风扇小板 V1.2.0+):
#          配置某通道小板工作指示灯 (P1.4) 正常态的模式: BLINK (默认, 0.5s 翻转) / ON 常亮 /
#          SLOW 慢闪 (1s 翻转) / OFF 常灭; 断联快闪 (0.1s) 不受影响. 写固件诊断寄存器
#          REG_DIAG_LED_MODE (0x2A), 固件经 FT_LED_CFG 帧下发小板, 链路失联恢复 / 小板换接
#          后由固件自动重发 (小板断电复位会回默认模式). 注意: 主控固件重启后模式回默认,
#          需重新下发 (本版不做主机侧记忆重推). 旧小板对 FT_LED_CFG 不认识: 应答正常但模式不变.
# version: V1.10.4 2026-12-16 调制器未获功率名额时不再累积欠账 (_modulator_tick):
#          此前被限流的每个 tick 都让累加器 +1, 预算松开后只要累加器 >= 1 就连续
#          满功率开通直到欠账抵完, 实际输出远超 PID 此刻要求的功率 -- 多个坞内热端
#          同时升温后冲到 170°C 以上再回落 (设 150°C), 工具头热端加热期间坞内热端
#          被间歇限流时温度波动偏大. 现在未获名额时累加器钳到 1 (下个 tick 照常
#          再申请), 少掉的功率由 PID 按实际温度补回.
# version: V1.10.3 2026-12-16 修复合并延迟写的通道号 (_flush_deferred_writes): V1.10.0
#          重构后 SPI 帧的 CH 字节应恒为逻辑通道号, 此处漏改仍按物理线号发出.
#          工具头上的工具 (通道路由到公共线) 的 DATA 写若落在 1ms 合并窗内 (多个
#          热端的调制 tick 相邻触发时常见), 帧被发到公共线自身的寄存器块, 该工具
#          的加热开关命令丢失: 丢失关沿时加热棒多开到下次周期重推, 实际输出偏离
#          PID 要求. 现与其他发送路径一致使用逻辑通道号.
# version: V1.10.2 2026-12-16 连接时整表同步固件路由 (修复 klippy 重启后工具头热端
#          约 30s 自动断链 / 开机检测误报"全在停靠坞"): 固件路由表不随 klippy 重启
#          清除. 此前 handle_connect 只重发主机当前的路由表, 新会话的表为空, 上一会话
#          留在固件里的路由 (重启时工具在工具头上) 永远不会被清掉. 现在 P1..P10 中
#          未路由的通道在连接时一律下发恒等路由.
# version: V1.10.1 2026-12-16 配置项 dock_power_budget 改名为 heater_power_budget, 含义改为
#          所有热端 (含工具头上的) 的总功率上限 (旧名只约束坞内热端, 已有歧义; 配置里
#          仍写旧名会报错提示改名): 工具头上的热端仍不受限 (全功率), 它正在加热时占用的功率实时从总预算
#          里扣除, 不加热时让给坞内热端 (此前总预算只约束坞内热端, 工具头热端的功率
#          不计入). 工具头热端开启的同一时刻, 坞内在开的总功率若超出缩小后的坞内
#          预算, 立即让出超出的部分; 它关闭后坞内热端在下个调制 tick 自行补上.
#          坞内预算容不下某个坞内热端自己的功率时该热端本 tick 不开并告警一次
#          (此前这种情况会直接开启, 超出预算). get_status.power_budget 新增
#          reserved_w (工具头热端此刻占用) / dock_budget_w (坞内预算) / total_w
#          (全部在开负载); budget_w 仍为配置的总预算. 配置项名称不变.
# version: V1.10.0 2026-12-16 通道路由移入主控固件 (需固件 V1.8.0+, 不兼容旧固件):
#          "逻辑通道走哪根线"不再由主机改写 SPI CH 字节实现, 改为主机写固件路由寄存器
#          REG_DIAG_CH_ROUTE (0x29, 每通道, 值=物理线号), 固件把该逻辑通道的收发切到
#          指定线, 数据始终放在该逻辑通道自己的寄存器块 (热端在工具头上 = 从公共线
#          收数据放进 P<停靠通道> 的寄存器; 在停靠坞 = 走自己的线). 由此每个寄存器块
#          只属于一块小板, 固件在挂起 / 失联 / 换线期间保留 INPUT 与 ADC 影子末次值,
#          STATUS 照常报失联 -- 换接期间数字输入不再先读成全 0 再读回真实值 (每次
#          换头各引脚两次虚假翻转), ADC 也不再出现"链路已恢复但影子被清 0"的空窗.
#          主机侧: ① set_active_channel / initial_active_channel 改为下发路由, STC32G
#          重启后随全量重推补发; ② 所有 SPI 帧的 CH 字节恒为逻辑通道号 (_phys_ch 仅
#          用于挂起掩码等按物理线号的查询); ③ 直读 (read_register_with_status) 某根线
#          自己的通道号时, 若该线已被别的逻辑通道路由接管, 自动改读接管者 (链路看门狗
#          探测公共线沿用它); ④ 一根线同一时刻只由一个逻辑通道收发, 由固件保证.
#          换头插件接口不变. 注意: 数字输入在链路断开期间不再收到"全 0" (原行为: 非
#          反相脚报释放 / ! 脚报按下), 而是保持断开前的状态直到链路恢复.
# version: V1.9.3 2026-12-15 带引脚的 G-code 命令统一用 "通道.引脚" 合并写法:
#          STC_IO_READ / STC_IO_ADC / STC_IO_ADC_EN / STC_IO_LED / STC_IO_SPI_TEST
#          指定引脚时写 PIN=P4.10 (与配置文件 pin 名同形), 不必再拆成 CHANNEL=P4
#          PIN=10; 旧写法仍兼容 (CHANNEL 与 PIN 同给时须一致), 只按通道用的命令
#          (STC_IO_STATS / SUSPEND / WAIT_LINK / SET_ACTIVE 等) 不变. 回显同步改为
#          P<通道>.<引脚>.
# version: V1.9.4 2026-12-15 非加热器 ADC (断料传感器 / 模拟按键 / 其他读 ADC 的模块)
#          换头期间的读数保护, 此前只有加热器温度 ADC 有护栏: ① 换接窗口内
#          (set_expected_outage) 该通道的非加热器 ADC 不采纳任何采样, 沿用窗口前的
#          末次值 -- 触点弹跳的错值 / 影子未刷新的 0 都进不来; ② 跳变护栏
#          (ADC_JUMP_MAX_RAW, 连续 ADC_JUMP_CONFIRM 次一致才采纳) 扩展到所有 ADC,
#          覆盖未装换头插件 (手动宏换头) 与窗口结束后的首个读数. 回滚 / 毒值隔离
#          仍仅加热器 ADC. 代价: 真实的大幅电平变化最多晚一个轮询周期生效.
# version: V1.9.3 2026-12-15 带引脚的 G-code 命令统一用 "通道.引脚" 合并写法:
#          -- 停靠位空出而公共线上尚无小板时, 公共线保持轮询等热端放到位, 不再立即
#          判"去向不明"并罚等 60s; 新增只读命令 STC_IO_WATCHDOG 显示看门狗状态.
# version: V1.9.1 2026-12-07 非阻塞链路探测: 新增 start_link_probe / probe_link, 供
#          换头插件在走位之前就开始探测某个通道, 到需要结果时再读 (已等够探活
#          稳定时间则立即返回), 替代"停下机器固定静置再读"的等待方式.
# version: V1.9.0 2026-12-07 断链反应提速: ADC 异常宽限不再一律 40s.
#          ① 新配置 adc_abnormal_delay (默认 5s): 换头之外的意外断链, 温度显示沿用
#          末次读数的时间; ② 换接窗口改由换头插件声明 (set_expected_outage), 窗口内
#          该通道仍用 40s (ADC_SWITCH_HOLD) 盖住重新抓放的重试链; ③ 意外断链且目标>0:
#          不在打印时直接清零加热目标 (含当前工具, 不做入坞切换), 打印中的非当前
#          工具热端同样只清目标, 打印中的当前工具热端交给换头插件处理 (暂停 -> 清
#          目标 -> 自动入坞切换一次), 未装换头插件时宽限到期由 verify_heater 停机;
#          该保护不依赖链路看门狗 (原 V1.7.0 看门狗内 30s 清目标的规则并入).
# version: V1.8.2 2026-12-07 供换头插件 (stc_toolchanger) 调用的接口: ①
#          set_active_channel 新增 mapped 参数 (触点/拉线混合模式下拉线热端上头时
#          只登记活动工具, 不映射到公共通道); ② 新增 set_watchdog_dock_channels /
#          get_common_channel / get_watchdog_interval; ③ 修复配置
#          watchdog_dock_channels 时参数个数错误导致加载失败.
# version: V1.8.1 2026-12-07 common_channel 改为可选 (缺省无公共通道): 适配全拉线
#          模式 (每个热端独立走线, 无工具头触点公共通道). 未配置时不做通道映射 /
#          空槽挂起 / 看门狗映射同步 (仅保留热敏开路联锁, 回调宏不再必填);
#          STC_IO_SET_ACTIVE 退化为仅登记活动工具 (坞内热端功率分配豁免).
# version: V1.8.0 2026-12-06 坞内热端功率分配 (dock_power_budget (V1.10.1 起改名
#          heater_power_budget) / heater_powers,
#          默认关闭): 加热器数字模式的调制器各自独立, 升温段多个坞内热端同时为高
#          (N x 60W) 电源撑不住. 新增 _DockPowerBudget (V1.10.1 起改名
#          _HeaterPowerBudget): 活动通道 (工具头上) 热端
#          不限, 其余热端同时为高的总功率 <= 预算; 超预算时按 "近期在开比例" 轮转
#          (在开比例高的先让, 各头最终分到自身满功率的相同比例). 接入点共三处:
#          _modulator_tick 的开决策 / set_pwm 满功率 "立即开" / set_active_channel
#          换头后 enforce 纠正; 小板/主控固件与协议零改动.
# version: V1.7.1 2026-11-26 公共线冻值根治 (后写覆盖类): 实机 klippy(70).log
#          (2026-11-25 晚) extruder4 恒显 148.9°C 数小时 (真实块温 ~44°C), 全部
#          护栏绕过. 根因三层: ① STC_IO_WAIT_LINK 探活从未使用通道时走
#          send_register_now 写 DIR 缓存, 把通道 (公共 P10) 钉进 _used_channels
#          /reg_dict; ② 此后每次换头 _push_all_registers 先发活动工具真实配置
#          (经映射落公共线) 再后发公共通道默认零值块 (ADC_EN=0 等, 后写覆盖),
#          主控 ADC_EN 影子清零, 复位小板默认 0x012E 的 adc_en 也被 ADC_CFG(0)
#          抹掉 -> FT_POLL 两侧同为空载 8 字节长度恰好匹配, 链路"健康"零失联零
#          丢包, F0 影子冻结上一占用者末值 ("恒定且合理"是跳变护栏/宽限/
#          verify_heater/看门狗全不覆盖的唯一形态); ③ 主控挂起时只清 INPUT 不清
#          ADC 槽, 陈值跨占用者存活. 修复: ① WAIT_LINK poke 改直发 (poke_dir_
#          enable_polling, 不进 _used_channels/reg_dict, 看门狗 R0d 同源去重);
#          ② _push_all_registers 映射态跳过公共通道自身块 (公共线配置只由活动
#          通道落地; 恒等态不跳保用户直配引脚); ③ 主控固件挂起时作废非 PWM 脚
#          的 F0 数据槽 (配套 V1.7.1 固件, 陈值清零走主机 'zero' 异常路径报警
#          可见). 恢复手段实测: STC_IO_SUSPEND P10 ENABLE=1 (挂起强制 link_lost
#          -> 2s 后 host LINK_LOST_REPUSH 写真实 ADC_EN 修正影子) 再 ENABLE=0.
# version: V1.7.0 2026-11-24 跳变采纳回滚+毒值隔离 & 看门狗断链提前清目标: 实机
#          klippy(68).log 万次换刀 1914 循环后放回 T4, P5 触点半接通窗口里小板
#          **持续**输出错值 (175931.8: 148.8C -> 90.9C, 两帧一致骗过 V1.6.7 护栏
#          被采纳), 随后断链间歇复发, 毒值反复进门成为 40s 宽限"沿用末次真实
#          温度"的锚点 (显示钉死 ~92C), 宏已恢复 target 150 -> verify_heater 21s
#          "not heating at expected rate" 杀机. 两层互补: ① ADC 层 (跳变采纳
#          回滚): 跳变确认采纳后短窗内出现首个异常 = 触点未稳, 回滚显示值与
#          末次采纳 raw 到跳变前水平, 并把错值电平隔离 (隔离窗内落回该电平的
#          采样不采纳, 滚动续期, 也不清异常锚点 -- 间歇复发不重置 40s 宽限);
#          ② 看门狗层 (断链清目标): 断链/读失败持续达 ADC_ABNORMAL_DELAY -
#          WD_LINK_CLEAR_LEAD 且目标>0 -> 清目标+告警, 抢在宽限到期喂 -200 之前
#          (否则 verify_heater ~1s 杀机). 断链期间加热棒由小板 heater_safety_off
#          / master spi_watchdog 强制关断, 两层都只动显示/控制层, 无热失控风险.
# version: V1.6.9 2026-11-18 载波位翻转: V1.6.8 的同值补发被证明无效 -- 实机
#          (klippy(66).log, 万次测试 #84499 后空闲段) T4 第三次热失控 152->300°C,
#          全程链路活着, 看门狗 "forcing OFF" 在 477166.2 触发且 V1.6.8 周期重臂 +
#          state_repush 同值重推全程在跑, 温度照样爬到 300 -> 同值帧到不了小板
#          (主控转发侧推断同样做 changed 抑制, 主控影子已 0 小板 bit=1 时一切
#          "重发 OFF" 都是无变化空操作). 失控起点定因 = duty 塌缩瞬间 (477160.2
#          pwm=0.361 -> 477161 pwm=0.001): duty->0 的收尾 OFF 帧丢失后调制器停写,
#          再无任何真实变化可穿透抑制; 对照组: 全通道活跃调功期短暂卡 ON 尖峰
#          (五通道 237/114/202/194/228 次) 全靠下一个调制沿 1-2s 自愈, 95% 出生在
#          失联/恢复 2s 窗口 (坞触点跳变丢帧是背景常态). 修复: 同值重发路径
#          (_push_all_registers 周期重推 / pwm+digital 看门狗补发 / V1.6.5 恒 ON
#          重发) 统一先翻转通道载波位 = DIR=1 (输入) 的最高 DATA 位 -- 输入脚 DATA
#          锁存值不驱动引脚, 翻转对硬件无副作用, 但每帧与主控影子不同, 迫使
#          全链路按真实变化转发整个 DATA (加热位随之送达), 任意丢帧在下一重发
#          周期内自愈. 根修仍在主控固件侧 (REG_DATA 转发去同值抑制 / 端到端回读),
#          本项为不改固件的主机侧止血.
# version: V1.6.8 2026-11-16 数字模式看门狗无条件补发 + 周期重臂: 实机
#          (klippy(63).log 万次测试 #84046) T4 加热器热失控 150->300°C 关机定因 --
#          delta-sigma 的 ON 帧送达 P5 小板而随后的 OFF 帧在不稳定坞链路上丢失,
#          影子已 0, 之后一切关断路径被 _apply_digital 的 changed 抑制吞成静默
#          空操作 (含本看门狗原实现的 "forcing OFF"), 且原实现 fire 一次即停
#          (return NEVER), 唯一补发机会也丢帧即永久恒 ON. 修复: 影子未变也显式
#          补发一帧 OFF; 空闲期每 max_duration 周期重臂重发 OFF 心跳; 停机后
#          不再重臂 (不喂活 master spi_watchdog 的 2s 清零兜底). 建议配合
#          V1.6.6 state_repush_interval=2.0 双保险 (本次实机未启用, 洞是开的).
# version: V1.6.7 2026-11-15 ADC 跳变护栏 (加热器 ADC): 换头脱开瞬间触点弹跳的
#          中间值落在量程内会被当真实温度采纳 (实机 2026-11-15 23:09: 250.7 -> 149.1
#          单秒跳变, |Δraw|~700), 随后断链/开路的异常宽限又"沿用末次真实温度"= 忠实
#          沿用这个毒值, target 未清时 verify_heater 1-2s 内 "not heating at expected
#          rate" 拉整机关机 -- V1.6.4 宽限防的是量程外异常直喂, 防不了"量程内垃圾
#          样本先进门成为锚点", 两条互补. 物理上热端每采样周期 (>=0.1s) 温变 <= 数个
#          raw 计数, process_sample 对加热器 ADC (range_check_count>0) 采样较末次采纳
#          值跳变超 ADC_JUMP_MAX_RAW 时先沿用末次真实温度, 连续 ADC_JUMP_CONFIRM 次
#          一致的新值才采纳 (真实水平变化 0.2s 内跟上; 持续乱跳则一直沿用末次稳定值).
#          首个采样 (无末次采纳值) 不护栏 (含落座触点从开路/断链回真实值的合法大跳变,
#          后者最多延迟 0.2s 显示). 非加热 ADC (range_check_count=0) 电平本就可能瞬变
#          不设护栏. 宏侧配套: 换接窗口先清目标 (见 toolchange.cfg _release_tool_motion).
# version: V1.6.6 2026-11-15 周期状态重推 (state_repush_interval, 默认 0 关):
#          写无回执的通用自愈 -- 任意一次丢失写 (普通数字输出翻转 / 加热器末次
#          OFF 卡开 / 硬件 PWM duty / 任何 DATA 位) 在小板侧永久缺失且链路检测
#          一切正常. 开启后每 interval 秒幂等重推全部已用通道寄存器 (复用
#          _push_all_registers 新增 skip_mask, 跳过断链/挂起通道防每轮 ACK 超时
#          占用主控调度), 丢失写 2s~interval 内自愈. klippy:shutdown 停重推
#          (防持续写 DATA 喂活 master spi_watchdog 阻其安全清零). 热端恒 ON 段的
#          V1.6.5 调制器重发独立保留 (零配置默认生效, 不依赖本项).
# version: V1.6.5 2026-11-15 数字模式恒 ON 沿丢失自愈: SPI 写 (spi_send) 无回执,
#          满功率升温段"立即开"只写一次 DATA, 其后调制 tick 输出不变零流量 -- 该帧
#          丢失则加热棒静默不热 (链路检测一切正常, 末端只靠 verify_heater 报
#          not heating, 30->250 升温要等十几秒才发现). _modulator_tick 恒 ON 输出
#          持续不变超 STUCK_OUTPUT_REFRESH (2s) 幂等重发一次整端口 DATA (顺带自愈
#          同端口其他引脚的丢失位); 实际下发锚点统一记在 _apply_digital (满功率
#          立即开/调制沿/看门狗强制关断同源). 部分调功段每 tick 有新沿天然覆盖;
#          反向 (末次 OFF 丢失卡在开) 仍由 max_duration 看门狗超时强制关断 +
#          max_temp 停机兜底, 语义不变.
# version: V1.6.4 2026-11-10 ① ADC 异常宽限 ADC_ABNORMAL_DELAY 10s->40s: 万次换刀
#          实测 T4 坞位接触不良重试链全程 ~30s (首轮 confirm 8s + 3 轮"重抓放动作
#          ~4.5s + 静置 0.5s + 再确认 2.5s"), 10s 宽限一过喂 -200 撞上 verify_heater
#          (hysteresis 5C, check_gain_time 5s) 在重试第 1/3 次中途关机, 重试永远走
#          不完. 断链期间加热棒由从机 heater_safety_off/overtemp_off + master
#          spi_watchdog + host 3s PWM 看门狗四层兜底强制关断, 延长宽限只是显示层
#          沿用末次真实温度, 无热失控风险. ② STC_IO_WAIT_LINK 新增 FIRST_TIMEOUT:
#          首轮等待用 FIRST_TIMEOUT (吸收小板落座供电欠压复位自愈窗口 8s), 重试
#          动作后的续轮用 TIMEOUT (机械重坐对供电自愈无益, 短超时快速进入下一轮
#          重抓放), 重试链总时长收敛到宽限以内.
# version: V1.6.3 2026-11-01 ADC 异常宽限 ADC_ABNORMAL_DELAY 2s->10s: 换头接触不良
#          重试链 (confirm 超时 -> _dock_reswitch 定位 -> 抓回重放) 期间热端传感器
#          合法不可达单段 ~3-5s, 2s 宽限一过喂 -200, verify_heater (max_error 120,
#          每秒累计 target-temp) 1s 内触发 "not heating at expected rate" 关机, 重试
#          永远来不及自愈. 断链期间加热棒由从机 heater_safety_off 强制关断, 沿用
#          末次温度只是显示层, 延长宽限无热失控风险; 真故障停机延后到 10s.
# version: V1.6.2 2026-11-01 STC_IO_WAIT_LINK 防假"链接"误确认: ① EXPECT=LINKED 由
#          单次直读改为连续 LINKED_CONFIRM_READS(=2) 次一致才确认 -- 刚 resume/重推后
#          的读可能落在空线 miss_count 攒够 8 次标失联之前的假"链接"窗口里; ② 直读
#          检查 STATUS_REBOOTED (此前只有心跳/轮询定时器查) -- 主控重启后固件
#          channels_init 把全通道抹成 link_lost=0/enabled=0 = 假"链接", 换头宏的
#          重试判定 (_dock_reswitch_judge) 据此误判"热端仍在工具头上"重放回, 撞上
#          停靠坞防撞保护两连报; 检测到即走标准重启处理 (清标志+重推+镜像保守全断),
#          确认作废继续等真实链路。
# version: V1.6.1 2026-09-17 STC_IO_WAIT_LINK 新增 RETRY 重试循环 (仅 EXPECT=LINKED):
#          超时后执行 RETRY=<gcode> (run_script_from_command, 如换头宏的"重新抓放"
#          纯动作宏) 再继续等待, 直到链路恢复 / MAX_RETRY 用尽 (0=无限) / RETRY gcode
#          自身抛错中止. 背景: gcode_macro 禁宏自递归 (in_script 保护), 换头宏的
#          "校验失败→重抓→再校验"回环在宏层无法实现; 压测循环整场持有 gcode 互斥锁,
#          delayed_gcode 异步重试会推迟到整场结束才执行, 亦不可用 -> 重试循环落
#          主机侧同步执行, 每次 RETRY gcode 都从全新宏调用栈进入. 挂起检查移入每轮
#          (RETRY gcode 可能改过映射/挂起状态).
# version: V1.6.0 2026-09-16 链路看门狗 (link_watchdog_interval, 默认关): 空闲期
#          自动同步通道映射 (公共线在位 + 唯一空停靠位 -> set_active_channel +
#          回调宏 watchdog_tool_macro 维护 current_tool; 活动映射公共线失联 -> 清
#          映射告警; 歧义仅告警), 自愈换头宏中途失败残留的映射/挂起状态; 热敏开路
#          联锁: 加热器传感器 ADC 开路方向满量程持续 (链路正常 raw==满量程 /
#          断链超宽限) 且目标>0 -> heater.set_temp(0) 强制清零 (每轮重触发, 告警
#          限频), 堵"链路活着但热敏开路 PID 满功率"安全洞 (min_temp 被换接期合法
#          -109 显示卡死不能收紧, 从机 heater_overtemp_off 只防高温方向). 探测纯
#          SPI 读不产生 gcode 活动; 映射评估门控在空闲 (idle_timeout Idle/Ready +
#          gcode 互斥锁空闲 + 非打印), 联锁扫描不受门控 (打印中也要保护).
# version: V1.5.0 2026-09-10 加热器数字模式时间比例调功 (PID 比例执行权):
#          SPIStcIO_pwm 数字模式 set_pwm 连续值 (0<d<1) 经 delta-sigma 调制为
#          0/1 序列 (tick=max(MOD_TICK_MIN, pwm_cycle_time), 平均功率==占空比,
#          脉冲自动分散无固定周期纹波), 修原 >=0.5 阈值量化使 PID 退化为开关 ->
#          极限环大幅振荡 (~±5°C). 配套执行死区收窄: handle_connect 给用本扩展器
#          ADC 的加热器补 Heater.pwm_delay = 实际轮询周期 (原为 sensor 层常量
#          REPORT_TIME=0.3s, 对主机轮询型 ADC 是纯死区; 只改本文件, 不动
#          heaters.py/adc_temperature.py). 停机停调制并强制关断 (持续写 DATA 会
#          喂活 master spi_watchdog 阻其安全清零). 注意: 旧 PID 参数系继电器整定
#          失真值, 升级后须重新 PID_CALIBRATE.
# version: V1.4.4 2026-09-15 STC_IO_STATS 新增 CLEAR=1: 先报当前值再运行期清零链路统计
#          (发包总量/双向丢包), 写固件新诊断寄存器 REG_DIAG_STATS_CLEAR (0x28, 每通道,
#          须固件 V1.4.1+; 旧固件写忽略无害降级); 固件复用 FT_STATS_CLEAR 清小板
#          tx_err_count 防 POLL 旧值回填. 长压测分段测丢包率用 -- 16 位丢包计数器饱和
#          封顶 (65535) 后百分比失真, 须清零重计
# version: V1.4.3 2026-09-10 新增 STC_IO_LED 命令: 直接控制通道 WS2812 颜色, 无需
#          [spi_stc_io_led] 配置节 (临时点灯/宏/调试). 走 set_ws2812_rgb 同路径;
#          首次使用自动注册通道 + 显式下发模式位与黑帧 (修首次设黑色不点灯竞态:
#          变化检测看到缓存同为黑不发帧, 小板从未进 WS2812 模式)
# version: V1.4.2 2026-09-10 STC_IO_STATS 丢包数据随 STC32G 固件重启清零 (固件侧实现,
#          主机零改动零额外事务): ch_tx_loss 是小板 tx_err_count 快照, 小板不随主控重启,
#          旧累计值会经首轮 FT_POLL 回填污染新会话丢包率 -> 新增 FT_STATS_CLEAR (0x06)
#          帧, 主控重启后对每通道最高优先级首发 + ACK 重发保障, 小板清 tx_err_count
#          (主控固件 V1.4.0 + 小板固件同烧; 旧小板未知 type 亦回 4B 应答不死锁, 仅沿用旧值)
# version: V1.4.1 2026-09-09 ADC 异常数据延迟 2s 生效: 断链 (LINK_LOST) / raw==0 /
#          SPI 读失败持续超 ADC_ABNORMAL_DELAY 才喂异常值 (-200/0.0) 或计 range fault,
#          期间沿用末次真实温度 -- 链路抖动不误显异常温度不误停机; 真故障停机延后 ~2s
#          (从机 heater_overtemp_off / master spi_watchdog 兜底). 三异常共用锚点,
#          正常采样清锚点. 启动竞态 (从未有有效采样) 无末次可沿用, 仍立即喂 -200.
# version: V1.4.0 2026-09-09 16 IO/通道: DIR/DATA/PULLUP/INPUT 位图扩至 bits 12-15
#          (引脚 12-15 纯输入输出, 无 F0/F1 槽位; PWM/ADC 仍限前 12 脚, 配 pwm/adc
#          直接配置报错防槽位混叠), 须固件 V1.3.0+ (旧固件掩码 0x0FFF 静默丢弃高位,
#          帧格式不变无错位风险, 无同烧要求); WS2812 槽位可配置 ([spi_stc_io_led] pin:,
#          默认 9 兼容旧配置; 借用 PWM 槽位写颜色, 实际物理位置由小板固件决定)
# version: V1.3.0 2026-09-09 双 16-bit 读事务 (byte2=REG2, 配合固件 V1.2.0, 两侧同烧):
#          ADC 轮询批量双读捎带 REG_INPUT (同通道多 ADC 的 F0 两两配对一帧, 有输入
#          回调的通道每轮恰带一帧 INPUT), _input_poll_event 跳过 ADC 周期 <= 50ms 的
#          通道省一次批量 transfer; 读事务 -50% (快 ADC 通道), 按钮延迟不劣化
# version: V1.2.3 2026-09-08 STC_IO_READ 增加 QUIET (抑制回显, 供宏内静默强制直读
#          刷新链路镜像) 与 SETTLE (读前 reactor.pause 短静置, 让固件恢复探活完成;
#          从 gcode 命令上下文让出 reactor, 背景轮询/已排队运动不受影响), 供热端宏
#          把换头路径上的断链检测改为非阻塞 (镜像直读 + 延迟校验)
# version: V1.2.2 2026-09-08 STC_IO_WAIT_LINK 增加 EXPECT=LOST (停靠坞占用检查/防撞机)
#          与 ERROR=0 (超时不抛错, 供开机探测分支) 参数, 等待期强制直读刷新镜像
#          (不依赖背景轮询, 未用通道先写 DIR 使能固件轮询); handle_connect 无条件
#          下发挂起掩码, 清掉上次会话残留在固件里的挂起位 (如 UNTOOL 后挂起的
#          公共通道), 否则开机断链检测会对固件已静默的线误判断链
# version: V1.2.1 2026-09-07 通道链路状态镜像 (get_status/link_lost + STC_IO_WAIT_LINK),
#          换热端宏据断链与否判定换接是否成功
# version: V1.2.0 2026-09-07 通道挂起 (reg 0x27, STC_IO_SUSPEND) + 空槽自动挂起,
#          配合固件 V1.1.0 幽灵应答过滤, 处理换接窗口双触点同时接触/接触不良
# version: V1.1.0 2026-09-07 增加通道映射切换 (多热端工具切换, STC_IO_SET_ACTIVE)
# version: V1.0.0 2026-08-16 实现spi转10路串口总线扩展非实时IO
#
# Copyright (C) 2026  b站-仁泉之子
# 本文件可在 GNU GPLv3 许可证条款下分发。
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
import math
import pins
from . import bus
from . import buttons
from . import filament_switch_sensor
from . import led

# 插件版本, STC_IO_VERSION 命令与 get_status 可查询, 用于确认更新是否生效
SPI_STC_IO_VERSION = "1.10.5"

# ============================================================================
# 通道与寄存器定义
# ============================================================================
NUM_CHANNELS = 11          # P0..P10 (CH0=P0 为 STC32G 本机本地节点, P2.0-P2.7)
LOCAL_CH = 0               # P0: STC32G 本机 P2.0-P2.7, 用于 SPI 通信自检
# IO 引脚总数 (引脚号上限): 前 12 带数据槽位, 后 4 (12-15) 纯 IO (仅 DIR/DATA/PULLUP/
# INPUT 位图, 无 F0/F1 槽位 -> 无 PWM/ADC/WS2812).
IO_PER_CHANNEL = 16
# 有 F0/F1 数据槽位的引脚数: PWM period/duty / ADC_VAL / WS2812 颜色都经槽位, 仅前 12 脚.
PINS_PER_CHANNEL = 12

# REG_TYPE
REG_DIR         = 0x01
REG_DATA        = 0x02
REG_PULLUP      = 0x03
REG_INPUT       = 0x04  # 只读
REG_PWM_EN      = 0x05  # bits 0-11 (12 脚统一; WS2812 借用 PWM 槽位触发, 槽位可配置不再固定 pin9)
REG_ADC_EN      = 0x06  # bits 0-11 (12 脚统一; 后 4 脚无数据槽位不支持)
# 每引脚 2×uint16 统一存储 (与固件 spi_stc32_io_master.c 一致, 紧密排列):
#   F0 (字段0): PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读)
#   F1 (字段1): PWM_DUTY(PWM模式,可写) / 调试(ADC模式,只读,固件写)
# F0/F1 语义按引脚模式 (PWM_EN/ADC_EN bit), 不再按引脚号段 (取消 ADC0-7/PWM8-15 分区).
REG_PIN_F0_BASE = 0x07  # + n (n=0..11)
REG_PIN_F1_BASE = 0x13  # + n (n=0..11)

# 诊断 reg_type (固件全局性能, 不占 regs 表, 通道无关; >= REG_TABLE_SIZE=0x1F).
# STC_IO_PERF 经 32-bit 读 MAXLOOP_LO(0x20)+LOOPCNT_LO(0x22) 各取 32-bit 计数 (LO+HI 原子).
# 读 0x20 触发固件清零 maxLoopTime (max-reset); loopCount 累计不清零 (算频率取差值). 与固件定义一致.
# 0x21/0x23 未分配 (原 MAXLOOP_HI/LOOPCNT_HI 高半位, 已并入对应 LO 的 32-bit 读; 固件 16-bit 读返 0).
REG_DIAG_MAXLOOP_LO = 0x20
REG_DIAG_LOOPCNT_LO = 0x22
# STC32G 重启握手 (固件 setup置 boot_sync_flag=0xA5A5, 通道无关全局诊断): 主机不专读此寄存器,
# 而是看每帧 STATUS 的 STATUS_REBOOTED 位 (零额外读); 检测后写 0 清零并重推全量配置.
REG_DIAG_BOOT_FLAG = 0x24

# 链路可靠性诊断 (每通道, 经 CH 字节寻址; >= REG_TABLE_SIZE=0x1F, 不占 regs 表, 不用 pin 槽位).
# STC_IO_STATS 经两次 32-bit 读: TX_TOTAL_LO(0x25)=发包总量+断链, LOSS(0x26)=发送/接受错误计数.
# ch_tx_total: bit31=断链镜像 (与 STATUS_LINK_LOST 同源), bits0-30=主控累计发包数.
# ch_tx_loss:  发送错误 (主机->小板丢包 = 小板 tx_err_count, FT_POLL 末尾2B 回传).
# ch_rx_loss:  接受错误 (小板->主机丢包 = 应答超时 + 应答 CRC错). 仅 P1..P10 有意义.
REG_DIAG_TX_TOTAL_LO = 0x25  # 32-bit 读: v0=发包总量低16, v1=高16 (bit15=断链); 16-bit 读返 0
REG_DIAG_LOSS        = 0x26  # 32-bit 读: v0=发送错误(tx_loss), v1=接受错误(rx_loss); 16-bit 读返 0
#                  注意: tx_loss 是小板 tx_err_count 快照, 小板不随主控重启 (旧值跨重启残留),
#                  固件重启后经 FT_STATS_CLEAR 帧清小板计数
# 通道挂起掩码 (通道无关全局, 16-bit 读写): bit ch=1 -> 固件停止轮询物理通道 ch 的 UART
# 线 (不发不收). 多热端换接用: ① 换接窗口静默公共通道 (双触点同时接触 -> 双 TX 电气
# 冲突 + 幽灵应答); ② 静默空槽位 (活动工具的停靠槽无小板, 免 2ms/轮超时 + rx_loss 噪声).
# 固件侧挂起标失联/恢复探活全量重同步; bit0=P0 本地节点被固件屏蔽.
REG_DIAG_CH_SUSPEND  = 0x27
# 运行期清链路统计 (每通道, 经 CH 字节寻址; 16-bit 写): 写任意值清该通道
# ch_tx_total (bit31 断链镜像按当前 link_lost 重置)/ch_tx_loss/ch_rx_loss; 固件同时置
# DIRTY_STATS_CLEAR 复用重启清逻辑发 FT_STATS_CLEAR 清小板 tx_err_count -- tx_loss 是
# FT_POLL 回传的小板绝对值, 只清主控侧会被下轮 POLL 旧值回填. 16-bit 读返 0.
REG_DIAG_STATS_CLEAR = 0x28
# 逻辑通道路由 (每通道, 经 CH 字节寻址, 固件 V1.8.0; 16-bit 读写): 写 DATA=物理线号
# (1..10) 令该逻辑通道改用那根 UART 线收发, 寄存器块仍按逻辑通道 (CH 字节) 存放 --
# 热端在工具头上时其逻辑通道 (停靠通道号) 路由到公共线, 在停靠坞时路由回自己的线.
# 读返回该逻辑通道当前使用的物理线号 (已生效值). 一根线同一时刻只由一个逻辑通道收发:
# 被路由接管的线, 其自身通道号不再被固件轮询.
# 直接 spi_send (同 _send_suspend_mask 模式), 不经 send_register 以免进 reg_dict.
REG_DIAG_CH_ROUTE    = 0x29
# 小板工作指示灯模式 (每通道, 经 CH 字节寻址, 固件 V1.9.0; 16-bit 读写): 写 DATA=模式号,
# 固件经 FT_LED_CFG 帧下发小板 (P1.4 工作指示灯正常态); 读返回固件存的模式号.
# 直接 spi_send (同 _send_suspend_mask 模式), 不经 send_register 以免进 reg_dict.
REG_DIAG_LED_MODE    = 0x2A
# 模式号 (与喷头小板固件 led_pattern 表下标一致)
LED_MODE_BLINK, LED_MODE_ON, LED_MODE_SLOW, LED_MODE_OFF = 0, 1, 2, 3
LED_MODES = {
    'BLINK': LED_MODE_BLINK,  # 0.5s 亮 / 0.5s 灭 (默认)
    'ON': LED_MODE_ON,        # 常亮
    'SLOW': LED_MODE_SLOW,    # 1s 亮 / 1s 灭
    'OFF': LED_MODE_OFF,      # 常灭
}

CMD_READ_BIT = 0x80
# 32-bit (4 字节) 事务标志 (REG 字节 bit6). 仅对 REG_PIN_F0_BASE+n 有效:
# D0->F0[n] (period / R·G), D1->F1[n] (duty / B). PWM period+duty 与 RGB 一次写.
CMD_SIZE32_BIT = 0x40

# STATUS 字节 (固件回填 resp[2])
STATUS_LINK_LOST = 0x01  # bit0: 本通道 STC8H 小板失联 (单总线无响应)
STATUS_REBOOTED   = 0x02  # bit1: STC32G 刚重启 (boot_sync_flag!=0, 全局位, 每帧 STATUS 捎带, 零额外读)
STATUS_SPI_ERROR  = 0x80 # bit7: 固件仅在 CH>=NUM_CHANNELS 时置位; 主机只发 0..NUM_CHANNELS-1, 合法读到 => SPI 事务错位

# SPI 读错位自动重读次数 (SS 毛刺/相位错位导致字节流移位时, 重读取干净结果)
SPI_READ_RETRIES = 8

# Klipper 命令报文上限 MESSAGE_MAX=64B (klippy/msgproto.py): 头2+尾3+msgid1+oid1+len1=8B
# 开销, 故单条 spi_send/spi_transfer 的 data ≤ 56B. 留 VLQ 多字节 (msgid/oid>127) 余量:
# 上限: 16-bit 写帧 4B/帧 -> ≤ 13 帧 (52B); 16-bit 读帧 6B/帧 -> ≤ 8 帧 (48B).
# 实际取 写 6 帧/批 (24B) / 读 4 帧/批 (24B), 远低于 56B 上限, 主动减小下包长度: 缩短单次 CS 脉冲
# 与单事务字节数提升实时性; 代价是事务数增多 (写 ceil(N/6) / 读 ceil(N/4) 次事务).
# 拼超长 (如全量 11 通道×5 寄存器=220B) 会被 check_packet 判 msglen>64 拒收, 连接期致
# 失步 -> klipper 起不来; 运行期致读超时退化. 故批量必须按帧数切片成多条命令.
SPI_WRITE_BATCH_REGS = 6   # 批量 16-bit 写每批帧数 (4B/帧, 6帧=24B data)
SPI_READ_BATCH_REGS = 4    # 批量 16-bit 读每批帧数 (6B/帧, 4帧=24B data)
# 批量双 16-bit 读每批帧数 (7B/帧, 4帧=28B data): 与上同取舍, 控制单次 CS 脉冲长度提升实时性.
# 双读帧 [ch, reg1|READ, reg2, 0,0,0] byte2=第二寄存器地址 (16-bit 读里该字节恒为 0,
# 非 0 即双读), 固件按帧长 7B 应答 (同 CMD_SIZE32_BIT).
SPI_DUAL_READ_BATCH_REGS = 4

# 运行期写延迟合并窗口 (秒): set_digital/set_pwm 的数字与 duty 路径只更新缓存并登记,
# WRITE_COALESCE_DELAY 内无新增请求则批量 flush (按 SPI_WRITE_BATCH_REGS 切片).
# N 次写 -> ≤ ceil(N/6) 次事务. 恢复/重推/32-bit/整端口路径仍即时. 见 _defer_write.
WRITE_COALESCE_DELAY = 0.001

# STC32G 重启重推冷却 (秒): 一次重推后短期内不重复触发, 给 MCU 清零 boot_sync_flag 生效,
# 避免心跳/输入轮询/ADC轮询 相邻触发重复重推; 推送期间再次重启由冷却到期后下次轮询自愈捕获.
REBOOT_REPUSH_COOLDOWN = 0.5

# 小板失联 host 主动重推兜底 (秒): link_lost 持续超过 LINK_LOST_REPUSH_TIMEOUT, host 主动
# _push_all_registers 触发 master 标 DIRTY_DATA -> 发 IO_SYNC 短帧 (固定 6 字节应答, 不依赖
# 小板 adc_en 长度) 恢复 link. 兜底 master 断连后仍发 FT_POLL 长帧死锁 (FT_POLL 应答长度按
# master 的 adc_en 影子算 8+2k, 小板复位后 adc_en=0 只回 8 字节, DMA 收不满 -> 永久 timeout
# -> link_lost 清不掉, "断连重连温度不恢复, 需设目标才行"; 设目标=写 REG_DATA=发 IO_SYNC 短帧恰好能恢复).
LINK_LOST_REPUSH_TIMEOUT = 2.0
LINK_LOST_REPUSH_COOLDOWN = 2.0

# STC_IO_WAIT_LINK 参数 :
#   EXPECT=LOST (确认断链, 停靠坞占用检查/开机检测空坞) 先静置 WAIT_LINK_SETTLE 秒
#   跳过通道恢复探活窗口 -- SET_ACTIVE 空槽恢复 / SUSPEND ENABLE=0 之后, 在位小板
#   恢复期间可能短暂报失联, 立即确认会把占用的坞位误判为空 (放回会撞机);
#   再连续 LINK_CONFIRM_READS 次强制直读断链才确认 (单次读可能撞上探活/瞬态)。
#   EXPECT=LINKED 连续 LINKED_CONFIRM_READS 次才确认 :
#   刚 resume/重推后的读可能落在 miss_count 攒够 8 次 (空线标失联) 之前的
#   假"链接"窗口里, 单次读立即确认会误判 (换头插件据此外推撞机)。
#   从未使用的通道固件从未轮询 (link_lost 初始 0 = 假"在位"), 先补写 DIR 缓存
#   使能固件轮询, 静置 WAIT_LINK_POKE_SETTLE 秒等首个轮询周期 (空线 2ms 超时
#   即标失联) 后 STATUS 才真实。
WAIT_LINK_SETTLE = 0.5
WAIT_LINK_POKE_SETTLE = 0.2
LINK_CONFIRM_READS = 2
LINKED_CONFIRM_READS = 2

# 链路看门狗:空闲期映射自愈 + 热敏开路联锁.
# 评估门控见 _wd_is_quiet (idle_timeout Idle/Ready + gcode 互斥锁空闲 + 非打印 --
# 换头插件全程持 gcode 互斥锁, 天然屏蔽换接瞬态); 探测用 read_register_with_status /
# _read_batch_16 纯 SPI 读 (经 spi_xfer 串行化, 不产生 gcode 活动, 不扰动
# idle_timeout); 联锁扫描 (_wd_scan_heaters) 每轮无条件执行, 不受门控 (打印中
# 热敏开路正是失控场景; 换接窗口内换头插件已把目标温度清 0, 不误触).
WD_BOOT_GRACE = 30.0    # 开机宽限: 避开换头插件的开机工具检测
WD_SETTLE = 5.0         # 映射/挂起变更后的静置窗 (镜像刷新 + 探活重同步)
WD_OPEN_SUSTAIN = 3.0   # ADC 开路方向满量程持续判定时长 (print_time 域)
WD_ALERT_REPEAT = 60.0  # 同类告警限频 (秒, per key; 联锁动作不限频只限告警)
WD_PROBE_COOLDOWN = 60.0  # "热端去向不明"态公共线重探冷却 (防探测/告警循环)

# 心跳/保活周期 (秒): 仅当本周期内无任何 SPI 事务 (读/写) 时才 fire 一次 P0 INPUT 保活读,
# 刷新 master 的 last_spi_us (防 spi_watchdog 误清 out_data) 并查 STATUS_REBOOTED.
# 有事不发: 任何 SPI 事务都经 _touch_heartbeat 把心跳定时器自动延后 HEARTBEAT_PERIOD
# (input_poll 50ms / adc_poll 100ms / 各类写均会持续推后, 活动期心跳永不 fire).
# HEARTBEAT_PERIOD(1s) < SPI_WATCHDOG_US(2s), 空闲满 1s 才补一次保活读, 留 1s 余量.
HEARTBEAT_PERIOD = 1.0

# 默认量程 (可被配置覆盖)
DEFAULT_ADC_MAX = 4095.0      # STC8H 12-bit ADC
DEFAULT_PWM_PERIOD_UNIT = 1e-4  # 100us (与 STC8H 小板 Timer1 / STC32G 本机软件 PWM 的 100us tick 一致) -> 16-bit 覆盖约 0.15Hz~10kHz
# ADC 轮询周期下限 (秒): SPI 扩展器每次采样是经互斥锁串行化的 SPI 事务, 过快会挤占
# 心跳/输入轮询的 reactor 时间. 消费者 report_time 低于此值时被钳到此处; adc_poll_period
# 的 minval 与之保持一致, 不可漂移.
ADC_POLL_MIN = 0.05

# ADC range-check 启动预热 (秒): 从机 adc_val 上电为 0, 主机首帧 ADC 轮询 (handle_connect
# 里 register_timer NOW) 可能跑在从机收到 ADC_EN 并完成首次采样之前 -> 读到 0. 预热期内
# 不累计 range fault (仍正常上报采样值给加热器), 过期后恢复计数, 兼顾启动竞态与"传感器真
# 坏"的安全检测 (仅延后 1s 预热期+4 次采样 才关停; 加热器启动 1s 内不会被命令加热, 可接受).
# 时基为 print_time (与 _adc_poll_event 传入的 sample_time 一致).
ADC_RANGE_WARMUP = 1.0

# ADC 异常数据延迟生效 (秒): 断链 (STATUS_LINK_LOST) / raw==0 / SPI 读失败持续超该
# 时长才喂异常值 (-200 断线方向 / 0.0 短路高温方向) 或计故障, 期间沿用末次真实温度
# -- 链路抖动不误显 -200/1800° 不误触发 range fault 停机. 三种异常共用一个持续
# 异常锚点 (可交错出现), 正常采样 (raw>0) 清锚点重计. 真故障的停机相应延后,
# 期间加热棒由从机 heater_overtemp_off / heater_safety_off (断链) / master
# spi_watchdog (2s 无 SPI 清 DATA) 兜底关断 (断链时从机侧安全关断, 沿用末次温度
# 只是显示层). 时基 print_time 同上.
# 按情况区分 (换头插件在换接窗口先把加热目标清 0,
# verify_heater 不再检查目标为 0 的加热器, 40s 对换接窗口已非必需):
#   - 意外断链 (换头之外): 本值 (可由 adc_abnormal_delay 配置), 默认 5s;
#   - 换接窗口 (换头插件经 set_expected_outage 声明"该通道暂时读不到属正常"):
#     ADC_SWITCH_HOLD (40s), 盖住重新抓放的重试链.
ADC_ABNORMAL_DELAY = 5.0
ADC_SWITCH_HOLD = 40.0
# 意外断链时提前清加热目标的提前量 (秒): 非活动工具的热端 (停靠备用/保温) 断链
# 持续达 (宽限 - 本值) 且目标>0 -> 清目标 + 告警, 抢在宽限到期喂 -200 之前
# (否则 verify_heater ~1s 内关机, 备用热端接触不良会中断正在进行的打印).
LINK_TARGET_CLEAR_LEAD = 2.0

# ADC 采样跳变护栏: 单个采样周期内 raw 跳变上限 (计数值). 对所有 ADC 生效
# (非加热器 ADC 自 V1.9.4 起同样过护栏; 换接窗口内则整段沿用末次值, 见
# SPIStcIO_adc._hold_in_window).
# 物理参考: Generic 3950 + 4700 上拉在最陡段 (100-200°C) ~8 counts/°C, 40W 全功率
# 升温率 ~2-4°C/s -> 每 0.1s 轮询真实跳变 <=~4 counts, 60 是 ~10 倍裕量. 触点弹跳/
# 崩溃帧的中间值是数百计数级 (2026-11-15 实机 250.7°C raw~97 -> 149.1°C raw~800).
# 跳变超此值先不采纳 (沿用末次真实温度), 连续 ADC_JUMP_CONFIRM 次一致才采纳 --
# 既挡住单帧毒样本成为宽限锚点, 又让落座后回真实值 / 长断链期间的真实温变最多
# 延迟 ~0.2s 显示. 越界 (开路 4095) 走 range/fault 原路径不经过本护栏判 (跳向满量程
# 同样先沿用末次, 两帧一致后照常喂外推 -109°C + 满量程锚点).
ADC_JUMP_MAX_RAW = 60
ADC_JUMP_CONFIRM = 2

# 跳变采纳回滚 + 毒值电平隔离 (仅加热器 ADC): 护栏"连续 ADC_JUMP_CONFIRM
# 次一致即采纳"防不住触点半接通窗口里**持续**输出的错值 (2026-11-24 实机
# klippy(68).log 175931.8: 放回 T4 后 P5 触点半接通, 148.8C -> 90.9C 两帧一致
# 过护栏被采纳, 随后断链间歇复发, 毒值反复进门成为 40s 宽限"沿用末次真实温度"
# 的锚点, verify_heater 21s 杀机). 两段防护 (见 _rollback_jump_adopt):
#   ① 回滚: 跳变确认采纳后 ADC_JUMP_ROLLBACK 秒内出现首个异常 (断链/raw==0/读
#      失败) = 触点未稳, 回滚显示值与末次采纳 raw 到跳变前水平, 并把该错值电平
#      隔离 (回滚窗口实际取 max(常量, 3x 本通道轮询周期), 盖住慢轮询通道的确认
#      间隔);
#   ② 隔离: 隔离窗 ADC_JUMP_QUARANTINE 秒内落回被隔离电平 ±ADC_JUMP_MAX_RAW 的
#      采样不采纳 (沿用回滚值, 也不清异常锚点 -- 间歇复发不重置 40s 宽限, 看门狗
#      才赶得及在 -200 喂入前清目标), 窗口由错值帧与异常事件两侧滚动续期 (间歇
#      复发期间不过期, 防止窗一过错值电平被护栏重新确认采纳); 链路真稳定
#      (连续本时长无异常且无错值帧) 隔离才解除, 其他电平照常走护栏 (触点真恢复/
#      真实降温不受影响, 最多延迟 0.2s). 真实温变恰好穿过隔离电平的显示误差
#      <= 隔离窗时长, 仅显示层无风险.
ADC_JUMP_ROLLBACK = 2.0
ADC_JUMP_QUARANTINE = 10.0

# 数字模式时间比例调功 : delta-sigma 调制 tick 下限
# (秒). SPI 写经 MCU 命令队列 + STC32G 转发 + 单线 UART, 边沿抖动 ~10-50ms, 更短
# 的 tick 脉宽失真大; tick << 热时间常数 (热头秒级), 纹波热学不可见. 占空比分辨率
# = 1/tick (0.1s -> 10%).
MOD_TICK_MIN = 0.1

# 恒 ON 沿丢失自愈重发周期 (秒, print_time 域): SPI 写 (spi_send) 无回执, 满功率
# 升温段"立即开"只写一次 DATA, 其后调制 tick 输出不变零流量 -- 该帧丢失则加热棒
# 静默不热, 链路检测一切正常, 末端只能靠 verify_heater 报 not heating. 故恒 ON 输出
# 持续不变超本周期即幂等重发一次整端口 DATA (同值; 顺带自愈同端口其他引脚的丢失位).
# 部分调功段 (0<duty<1) 每 tick 有新沿、恒 OFF 段有后续沿, 均天然覆盖无需重发.
# 反向 (末次 OFF 丢失, 卡在开) 不归这里管: max_duration 看门狗超时强制关断 + max_temp
# 停机兜底 (见 _watchdog_event).
STUCK_OUTPUT_REFRESH = 2.0
# 调制 tick 写调度的 print_time 提前量 (秒): 预留 MCU 命令队列 + UART 转发时间;
# 上升/下降沿同路径同延迟, 脉宽不因传播延迟失真 (只有相位平移).
MOD_SCHED_AHEAD = 0.05
# 坞内热端功率分配的公平性: 每个受管热端维护 "近期在开比例" 的指数滑动平均
# (时间常数 BUDGET_FAIR_TAU 秒, 按各自调制 tick 更新). 超预算时想开的热端只能挤掉
# 近期在开比例比它高出 BUDGET_FAIR_MARGIN 以上的坞内热端 -> 各头的在开比例最终
# 趋于相同 (= 按各自满功率的相同比例分摊, 功率大的热端分到的瓦数相应多).
BUDGET_FAIR_TAU = 2.0
BUDGET_FAIR_MARGIN = 0.05

# 引脚能力 (取消分区, 按标准小板固件 src/stc8h/spi_stc_io_slave.c): 8 真 IO 脚 (0,2-8) 全部同时支持 PWM 与 ADC.
# PIN_1=P3.4(LED), PIN_9=WS2812 槽(默认, 可配置), PIN_10/11 空闲 不做标准 IO.
# 喷头板 (src/stc8h/spi_stc_io_slave_head-V2.c) 引脚不同: PIN_1=P3.4 热敏 NTC(ADC),
#   PIN_9=WS2812 槽, PIN_10=P5.4 板载 NTC(ADC), PIN_11=P1.5 ADC; 均未计入下方集合.
# 引脚 12-15 纯 IO (无数据槽位). 本地 P0 节点豁免 (P2.0-7, 本地软件 PWM, 无 ADC).
# 以下两个集合仅为硬件参考 (小板"真 IO"脚), setup_pin 不再据此校验 -- 主机可任意
# 配置任意远端引脚为 IO/PWM/ADC, 小板能否实际执行由用户/硬件负责.
ADC_CAPABLE_PINS = frozenset([0, 2, 3, 4, 5, 6, 7, 8])
PWM_CAPABLE_PINS = frozenset([0, 2, 3, 4, 5, 6, 7, 8])

# 只读寄存器集合 (send_register 跳过, 不下发)
_READONLY_REGS = frozenset([REG_INPUT])
def _is_readonly(ch, reg_type, adc_en):
    if reg_type in _READONLY_REGS:
        return True
    # 每引脚 F0/F1: 该 pin 为 ADC 模式 (adc_en 位置位) 时只读 (F0=ADC_VAL, F1=调试, 均固件写).
    # PWM 模式或未用 -> 可写. 本地节点无 ADC (adc_en=0), 故本地 F0/F1 可写 (软件 PWM).
    if REG_PIN_F0_BASE <= reg_type < REG_PIN_F0_BASE + PINS_PER_CHANNEL:
        pin = reg_type - REG_PIN_F0_BASE
    elif REG_PIN_F1_BASE <= reg_type < REG_PIN_F1_BASE + PINS_PER_CHANNEL:
        pin = reg_type - REG_PIN_F1_BASE
    else:
        return False
    return ch != LOCAL_CH and bool(adc_en & (1 << pin))


def _parse_pin_name(pin_name):
    """解析 'P3.7' / 'P10.15' / 'P0.1' -> (channel, pin_num). 通道号 = P 号 = SPI CH 字节 (P0..P10).

    格式 P<通道>.<引脚号>: 通道号 0..10 直接作为固件 SPI 的 CH 字节 (P0=本机本地,
    不经UART; P1..P10 经4个硬件UART转发到 STC8H 小板). 引脚号 0..15
    (0-11 带数据槽位支持 PWM/ADC, 12-15 纯 IO)."""
    if (not pin_name or pin_name[0] != 'P' or '.' not in pin_name[1:]):
        raise pins.error(
            "Invalid pin name '%s' - expected P<0..10>.<0..15> (e.g. P3.7)"
            % pin_name)
    ch_str, _, pin_str = pin_name[1:].partition('.')
    try:
        ch = int(ch_str)
    except ValueError:
        raise pins.error("Invalid pin name '%s' - bad channel number" % pin_name)
    if ch < 0 or ch >= NUM_CHANNELS:
        raise pins.error(
            "Invalid pin channel '%s' - expected P0..P10" % pin_name)
    try:
        pin_num = int(pin_str)
    except ValueError:
        raise pins.error("Invalid pin name '%s' - bad pin number" % pin_name)
    if pin_num < 0 or pin_num >= IO_PER_CHANNEL:
        raise pins.error("Pin %s out of range (0-%d)"
                         % (pin_name, IO_PER_CHANNEL - 1))
    return ch, pin_num


def _parse_channel_opt(config, option):
    """解析配置节里的通道选项 ('P3' / '3') -> ch; 缺省返回 None."""
    raw = config.get(option, None)
    if raw is None or not raw.strip():
        return None
    v = raw.strip()
    if v[:1].upper() == 'P':
        v = v[1:]
    try:
        ch = int(v, 0)
    except ValueError:
        raise config.error("Invalid %s '%s' (expect P0..P10 or 0..10)"
                           % (option, raw))
    if ch < 0 or ch >= NUM_CHANNELS:
        raise config.error("%s '%s' out of range (P0..P10)" % (option, raw))
    return ch


def _parse_channel_list(config, option, raw):
    """解析逗号分隔的通道列表 ('P2,P3,P5' / '2,3,5') -> 排序去重列表 [ch, ...]."""
    channels = []
    for item in raw.split(','):
        v = item.strip()
        if not v:
            continue
        if v[:1].upper() == 'P':
            v = v[1:]
        try:
            ch = int(v, 0)
        except ValueError:
            raise config.error("Invalid %s item '%s' (expect P0..P10)"
                               % (option, item))
        if ch < 0 or ch >= NUM_CHANNELS:
            raise config.error("%s item '%s' out of range (P0..P10)"
                               % (option, item))
        if ch not in channels:
            channels.append(ch)
    return sorted(channels)


class _ReactorMutex:
    """Reactor 线程 greenlet 互斥锁: 非实时串行化并发 SPI 读.

    同一 expander 上的所有 spi_transfer (心跳/输入轮询/ADC 轮询 + 手动 STC_IO_*) 共用
    MCU 单个 oid 的 handlers[('spi_transfer_response', oid)] 回调槽。若两个读并发
    (一个在 spi_transfer 的 completion.wait让出 reactor 时, 另一定时器/命令的
    spi_transfer 也启动), 后者 __init__ 会覆盖前者的回调槽, 前者的响应落到后者手里
    (错读), 且先结束者删除该槽, 后结束者 cleanup 时 del 抛 KeyError -> gcode except ->
    invoke_shutdown 关停打印。本锁串行化 spi_transfer 杜绝并发。

    acquire在被占用时通过 completion.wait让出 reactor, 其他定时器/IO 照常调度;
    被唤醒后重新检查 _busy (可能输给了另一被唤醒者, 则重新排队等待)。非重入: 持锁者不得
    再次 acquire (死锁) - 仅 spi_xfer 单一入口持锁, 其下只调底层 _spi.spi_transfer
    不会再回 acquire, 故无嵌套。"""
    def __init__(self, reactor):
        self._reactor = reactor
        self._busy = False
        self._waiters = []  # FIFO: ReactorCompletion

    def acquire(self):
        while self._busy:
            comp = self._reactor.completion()
            self._waiters.append(comp)
            comp.wait()
            # 被唤醒: 重新检查 _busy, 可能已输给另一被唤醒者, 则重新排队等待
        self._busy = True

    def release(self):
        self._busy = False
        if self._waiters:
            # 唤醒队首; 它醒后重新检查, 抢到则置 _busy, 否则重新排队
            self._waiters.pop(0).complete(True)


# ============================================================================
# 主类
# ============================================================================
class SPIStcIO(object):
    def __init__(self, config):
        self._printer = config.get_printer()
        self._name = config.get_name().split()[1]
        # STC32G @ 40MHz SPI 从机; 固件在 SPI 中断里解析 2 字节地址并回填 SPDAT.
        # 默认 1MHz, 用户确认稳定后可通过 spi_speed 逐步提高.
        spi_mode = config.getint('spi_mode', 3, minval=0, maxval=3)
        self._spi = bus.MCU_SPI_from_config(
            config, spi_mode, default_speed=1000000)
        # 6 字节读协议给 STC32G 预留 2 个 dummy 字节准备响应.
        # 固件 SPI 从机为 Mode 3 (CPHA=1): 从机在前沿换 MISO、主机在后沿采样,
        # 时序干净无 1-bit 漂移.
        self._mcu = self._spi.get_mcu()
        # 串行化所有 spi_transfer: 心跳/输入轮询/ADC 轮询 + 手动 STC_IO_* 共用同一 oid
        # 的响应回调槽, 并发会互删槽位抛 KeyError 致 invoke_shutdown (见 _ReactorMutex)
        self._spi_mutex = _ReactorMutex(self._printer.get_reactor())
        self._ppins = self._printer.lookup_object("pins")
        self._ppins.register_chip("spi_stc_io_" + self._name, self)
        self._last_clock = 0
        # 运行期写延迟合并: set_digital/set_pwm 热路径只更新 reg_dict + 登记 key 到
        # _pending_writes, WRITE_COALESCE_DELAY 内无新增则 _flush_deferred_writes 批量下发.
        # 多次写同 key 合并 (取最新值); 不同 key 拼帧省事务. 见 _defer_write.
        self._pending_writes = {}   # key (ch,reg_type) -> print_time (最新), 待 flush
        self._defer_timer = None    # reactor 定时器 (NEVER, 按需 update 到 1ms 后)
        self._defer_armed = False

        # 数字输入轮询 (主机侧, 按通道缓存最近一次输入)
        self._poll_period = config.getfloat('poll_period', 0.05,
                                            minval=0.005, maxval=1.0)
        self._input_callbacks = {ch: [] for ch in range(NUM_CHANNELS)}
        self._input_cache = {ch: 0x0000 for ch in range(NUM_CHANNELS)}
        self._poll_timer = None
        self._heartbeat_timer = None  # handle_connect 注册; None 时 _touch_heartbeat 直接返回
        self._link_lost_logged = 0  # bit ch = 通道 ch 失联, 限频日志
        # 通道链路状态镜像 (bit ch=1 -> 通道 ch 当前断链): 每次成功读到该通道的
        # STATUS_LINK_LOST 位即刷新 (_note_link_status). 初始保守全断 (P1..P10),
        # 首次轮询读到 STATUS 后转为真实值. 换头插件经 get_status/link_lost 或
        # STC_IO_WAIT_LINK 读取, 用断链与否判定换接是否成功 (小板没接到位=断链).
        # 注意: 活动工具的位反映的是其当前所在线 (映射后=公共通道); 挂起的通道
        # 固件如实报断链 (设计如此, STATUS 不静默冻结旧值).
        self._link_state_mask = 0x07FE
        self._last_misalign_log = 0.0  # SPI 读错位告警限频 (reactor monotonic)
        self._last_reboot_push = -999.0  # STC32G 重启重推冷却时间戳 (reactor monotonic)
        self._link_lost_time = {}  # ch -> reactor monotonic 失联开始 (host 主动重推兜底计时)
        self._link_lost_repush_next = 0.0  # 下次允许 link_lost 重推时间 (冷却, 防多通道频繁触发)

        # ADC 轮询 (主机侧, 分组轮询): adc_poll_period 是默认(慢)周期; 请求更小
        # report_time 的通道 (如 [gcode_button] analog 的 10ms) 按自己的更快周期
        # 独立轮询 (钳到 >=ADC_POLL_MIN), 不再拖累其他通道. 见 _tighten_adc_poll_period.
        self._adc_poll_period = config.getfloat('adc_poll_period', 0.1,
                                                minval=ADC_POLL_MIN, maxval=2.0)
        # ADC 异常宽限 (秒): 意外断链 / raw==0 / SPI 读失败持续多久才喂异常值
        # (期间沿用末次真实温度). 换接窗口内另用 ADC_SWITCH_HOLD, 见
        # set_expected_outage. 断链本身几十毫秒内就能检出 (固件 LINK_LOST_THRES +
        # 主机轮询), 本值只决定"检出后温度显示沿用多久".
        self._adc_abnormal_delay = config.getfloat(
            'adc_abnormal_delay', ADC_ABNORMAL_DELAY, minval=1., maxval=300.)
        # 换接窗口 : 换头插件声明"该逻辑通道暂时读不到属正常"的通道集合.
        self._switch_outage = set()
        # 非阻塞链路探测 : 通道 -> (start_link_probe 时刻, 需稳定的时长)
        self._probe_since = {}
        self._adc_channels = []  # [SPIStcIO_adc, ...]
        self._adc_timer = None

        # ADC 量程 (须与 STC8H 小板固件约定一致)
        self._adc_max = config.getfloat('adc_max', DEFAULT_ADC_MAX,
                                        minval=1., maxval=65535.)
        self._pwm_period_unit = config.getfloat(
            'pwm_period_unit', DEFAULT_PWM_PERIOD_UNIT, minval=1e-9,
            maxval=1e-3)

        # 通道路由 (多热端工具切换, 小板随热端移动):
        #   逻辑通道 = 配置引脚用的 P 号 (工具的停靠通道), 物理线 = UART 线.
        #   公共通道 common_channel (可选) 接工具头触点, 活动热端挂公共线;
        #   停靠通道 (P2..P10) 接停靠坞槽位, 等待热端挂各自专线.
        #   _ch_route 是固件路由表的主机镜像: 逻辑通道 -> 当前使用的物理线 (不在表中
        #   = 走自己的线). 路由本身由固件执行 (REG_DIAG_CH_ROUTE), 所有 SPI 帧的
        #   CH 字节恒为逻辑通道号; _ch_route 只用于按物理线号的查询 (挂起掩码等,
        #   见 _phys_ch) 与公共通道块的下发跳过. 见 set_active_channel.
        #   缺省 (不配置) = 全拉线模式: 每个热端独立走线到自己的通道, 没有公共
        #   通道 (_common_ch=None), 不做路由 / 空槽挂起 / 看门狗路由同步;
        #   STC_IO_SET_ACTIVE 只登记活动工具 (供坞内热端功率分配豁免).
        self._common_ch = _parse_channel_opt(config, 'common_channel')
        if self._common_ch == LOCAL_CH:
            raise config.error(
                "common_channel 不能是 P0 (本地节点, 非 UART 线, 无从映射)")
        self._ch_route = {}       # 逻辑通道 -> 物理线 (空 = 全部走自己的线)
        self._active_ch = None    # 当前活动工具的逻辑通道 (None = 无活动工具)
        # klippy 重启后工具头上是哪个热端只有用户知道: initial_active_channel
        # 在配置期恢复路由 (handle_connect 全量下发后把路由表补发给固件)
        self._active_ch = _parse_channel_opt(config, 'initial_active_channel')
        if self._active_ch == LOCAL_CH:
            raise config.error(
                "initial_active_channel 不能是 P0 (本地节点无 UART 专线)")
        if self._active_ch is not None:
            if self._common_ch is None:
                raise config.error(
                    "spi_stc_io '%s': initial_active_channel 用于恢复到公共通道的"
                    "映射, 须同时配置 common_channel (全拉线模式无公共通道, 请删除"
                    " initial_active_channel)" % self._name)
            if self._active_ch != self._common_ch:
                self._ch_route = {self._active_ch: self._common_ch}

        # 通道挂起掩码 (REG_DIAG_CH_SUSPEND): bit ch=1 -> 固件不轮询物理通道 ch.
        # 三类位来源: ① set_active_channel 自动管理活动工具的空停靠槽 (挂起) /
        # 旧工具回坞线 (恢复); ② 用户 STC_IO_SUSPEND 手动位 (如换接窗口静默公共
        # 通道); ③ 其余手动位不被自动管理覆盖 (只动自己管理的位).
        # _suspend_dirty: 连接前 (handle_connect 前 spi_send 不可用) 改过掩码,
        # handle_connect 全量下发后补发. STC32G 重启后固件掩码清零, _check_reboot
        # 重推时一并补发.
        self._suspend_mask = 0    # 期望掩码 (与固件侧同步的 host 影子)
        self._suspend_dirty = False

        # 链路看门狗:空闲期自动同步通道映射 (自愈换头插件中途
        # 失败残留状态) + 热敏开路联锁 (链路正常但 ADC 开路方向满量程且目标>0 ->
        # 强制清零). 探测纯 SPI 读; 评估门控见 _wd_is_quiet. 详见 _wd_evaluate 判定表.
        # 位置在下方 initial_active_channel 自动挂起之前: _set_suspend_bit 的
        # 静置打点依赖 _wd_interval 已就位.
        self._wd_interval = config.getfloat('link_watchdog_interval', 0.,
                                            minval=0., maxval=300.)
        if 0. < self._wd_interval < 1.0:
            raise config.error(
                "spi_stc_io '%s': link_watchdog_interval 须 >= 1.0 (0 = 关闭)"
                % self._name)
        self._wd_tool_macro = config.get('watchdog_tool_macro', '').strip()
        # 放置等待: 停靠位空出、公共线上却还没有小板时, 公共线保持轮询这么多秒等
        # 热端放到位, 期间读到小板立即同步; 超时仍没有才按"去向不明"处理 (规则 E).
        # 手动把热端从停靠坞搬到工具头需要几秒到十几秒, 没有这段等待时搬得慢一点
        # 就会先被判成去向不明, 再罚等 WD_PROBE_COOLDOWN 才重探. 0 = 不等待.
        self._wd_place_wait = config.getfloat('watchdog_place_wait', 15.,
                                              minval=0., maxval=300.)
        # 回调宏只在看门狗自动同步通道映射时调用; 全拉线模式 (无公共通道) 不做
        # 映射同步, 看门狗只跑热敏开路联锁, 回调宏无需配置.
        if (self._wd_interval and self._common_ch is not None
                and not self._wd_tool_macro):
            raise config.error(
                "spi_stc_io '%s': link_watchdog_interval > 0 时须配 "
                "watchdog_tool_macro (自动同步经回调宏维护 current_tool, "
                "否则工具状态与映射脱钩)" % self._name)
        # 周期状态重推: SPI 写无回执 (spi_send 单向下发), 任何
        # 一次丢失 (数字输出翻转 / 加热器末次 OFF / 硬件 PWM duty / 普通开关引脚)
        # 在小板侧永久缺失, 链路一切正常. 开启后每 interval 秒幂等重推全部已用通道
        # 寄存器 (_push_all_registers 复用, 跳过断链/挂起通道防对失联线每轮重试占用
        # 主控调度), 任意丢失写 2s~interval 内自愈. 热端数字模式恒 ON 段另有
        # 调制器内重发兜底, 不依赖本项.
        self._repush_interval = config.getfloat('state_repush_interval', 0.,
                                                 minval=0., maxval=3600.)
        if 0. < self._repush_interval < 2.0:
            raise config.error(
                "spi_stc_io '%s': state_repush_interval 须 >= 2.0 (0 = 关闭)"
                % self._name)
        self._repush_timer = None  # handle_connect 注册; klippy:shutdown 停
        # 热端功率分配:heater_power_budget (W) > 0 时启用, 它是所有热端 (含工具头上的)
        # 同时为高的总功率上限; 工具头上的热端不受限, 它正在加热时占用的功率从总
        # 预算扣除, 剩余分给坞内热端. 各热端加热片功率由 heater_powers 声明.
        # klippy:ready 校验本扩展器的每个加热器引脚都已声明功率 (见 _check_power_heaters).
        self._power_budget = None
        if config.get('dock_power_budget', None) is not None:
            # 旧名只约束坞内热端, 与现在的总预算含义不同; 不做静默兼容, 明确提示改名
            raise config.error(
                "spi_stc_io '%s': 配置项 dock_power_budget 已改名为 heater_power_budget "
                "(所有热端含工具头上的总功率上限), 请修改配置" % self._name)
        power_budget = config.getfloat('heater_power_budget', 0., minval=0.)
        if power_budget > 0.:
            self._power_budget = _HeaterPowerBudget(self, power_budget, config)
            config.get_printer().register_event_handler(
                "klippy:ready", self._check_power_heaters)
        # 开路方向满量程判定阈值 (value = raw/adc_max): 合法 NTC 读数不会持续在
        # -100°C 区 (Generic 3950 + 4700 上拉下 0.998 ≈ -90°C 以下), 达到即视为
        # 热敏开路/接触不良 (显示照旧外推低温, 联锁判定用).
        self._wd_open_threshold = config.getfloat(
            'watchdog_open_threshold', 0.998, minval=0.5, maxval=1.0)
        # 可选显式停靠通道表 (逗号分隔 Pn): 缺省 = 已使用通道减去公共/本地通道.
        # 停靠坞外还挂了其他外设 (占用非工具通道) 时显式指定, 防误判"空停靠位".
        self._wd_dock_channels = None
        docks_raw = config.get('watchdog_dock_channels', '').strip()
        if docks_raw:
            self._wd_dock_channels = _parse_channel_list(
                config, 'watchdog_dock_channels', docks_raw)
            if (self._common_ch in self._wd_dock_channels
                    or LOCAL_CH in self._wd_dock_channels):
                raise config.error(
                    "spi_stc_io '%s': watchdog_dock_channels 不能包含 P0/公共通道 P%d"
                    % (self._name, self._common_ch))
        # 运行态 (handle_connect 建表/注册定时器)
        self._wd_timer = None
        self._wd_heaters = []      # [(heater, adc), ...] connect 后建立 (联锁用)
        self._wd_settle_until = 0.0   # 映射/挂起变更静置截止 (reactor monotonic)
        self._wd_verdict = None    # 上一轮判定 (rule, ch), 连续 2 轮相同才动作
        self._wd_verdict_count = 0
        self._wd_last_alert = {}   # 告警 key -> 上次告警时刻 (限频)
        self._wd_probe_after = 0.0  # "去向不明"态下次允许恢复公共线探测的时刻
        self._wd_wait_since = None  # 放置等待起点 (公共线上尚无小板的首个判定时刻)
        self._wd_last_result = 'boot'  # get_status 暴露: boot/ok/settle/...
        self._wd_last_sync = None  # {'action': 'set'|'clear', 'channel': 'P4'}
        self._wd_interlocked = []  # 当前联锁触发中的加热器名
        self._wd_poked = False     # R0d 公共线 poke 已发 (每会话一次)
        self._wd_open_circuits = []  # get_status 暴露: 开路/断链异常中的加热器 ADC

        # 初始活动工具 (initial_active_channel) 的停靠槽是空的 (小板在工具头公共线上):
        # 配置期即置挂起位, handle_connect 全量下发后补发 (_suspend_dirty)
        if (self._active_ch is not None and self._common_ch is not None
                and self._active_ch != self._common_ch):
            self._set_suspend_bit(self._active_ch, True, send=False)

        # 寄存器缓存: 键 (ch, reg_type) -> 16-bit int. 只存可写寄存器.
        self.reg_dict = {}
        # 已使用通道集合: 配置了引脚 (setup_pin) / WS2812 (enable_ws2812) / 运行期
        # send_register* 写过的通道. 固件侧"写寄存器即 enabled"并开始轮询小板, 故
        # _push_all_registers 只推已使用通道 -- 否则没插小板的空通道也被使能轮询,
        # 每轮 2ms 超时记断链+rx_loss (STC_IO_STATS 里表现为 100% 丢包的噪声计数).
        self._used_channels = set()
        # 载波位翻转: 已告警过"无输入位可用"的通道 (限频, 每通道一次)
        self._carrier_warned = set()
        # 每通道 SPI 请求帧计数 (STC_IO_API_STATS 口径): [读帧数, 写帧数].
        # 读 = spi_transfer 读帧 (含错位重试, 每次尝试都是真实发出的请求);
        # 写 = spi_send 写帧 (批量拼帧按帧逐个计数). 心跳/轮询/手动命令全覆盖;
        # 唯一例外: REG_TEST/PERF 里裸 spi_xfer 诊断读不计 (极少用, 不影响趋势).
        self._api_stats = {ch: [0, 0] for ch in range(NUM_CHANNELS)}
        for ch in range(NUM_CHANNELS):
            self.reg_dict[(ch, REG_DIR)] = 0xFFFF    # 全输入 (16 位: 前 12 脚 + 后 4 纯 IO 脚)
            self.reg_dict[(ch, REG_DATA)] = 0x0000
            self.reg_dict[(ch, REG_PULLUP)] = 0x0000
            # WS2812 黑帧不再无条件预置 (仅 [spi_stc_io_led] 声明的通道经 enable_ws2812
            # 预置, 否则空通道也被使能轮询, 见 _used_channels 注释).
            self.reg_dict[(ch, REG_PWM_EN)] = 0x0000
            self.reg_dict[(ch, REG_ADC_EN)] = 0x0000
            # 其余 PWM_PERIOD / PWM_DUTY[n] 按需在 pwm 引脚配置时填入

        config.get_printer().register_event_handler(
            "klippy:connect", self.handle_connect)
        # 关停时同步 flush 待发写, 保留"最后命令值已下发"语义 (与改造前即时发等价);
        # 之后 reactor 停调度, 加热器关断仍由固件 spi_watchdog (2s) 兜底.
        config.get_printer().register_event_handler(
            "klippy:shutdown", self._flush_deferred_now)

    def _push_all_registers(self, skip_mask=0):
        """下发 reg_dict 中全部缓存寄存器 (强制写, 不经值变化去重).
        供 handle_connect 初次连接与 STC32G 重启后的状态重推复用.
        skip_mask: bit ch=1 的通道跳过 (周期重推跳过断链/挂起通道, 防对
        失联线每轮重试占用主控调度; 连接/恢复重推不传, 全推).
        只推已使用通道 (_used_channels: 配置了引脚 / WS2812 / 运行期写过的通道) --
        固件"写寄存器即 enabled"并轮询小板, 推空通道会让没插小板的通道持续超时记断链.
        批量合并: 拼所有标量 16-bit 写帧 [ch,reg&0x7F,DH,DL] 后按 SPI_WRITE_BATCH_REGS
        切片下发 (零固件改动, 从机 phase 状态机按帧循环), 替代逐个 send_register 的 N 次事务.
        必须切片: Klipper 单命令 data ≤ 56B (MESSAGE_MAX=64), 通道多时超限会被
        check_packet 拒收致连接失步 (klipper 起不来). reg_dict 除标量寄存器外还含
        F0[n]/F1[n] 数据槽: WS2812 黑帧预置 (enable_ws2812) 与已配置 PWM 引脚的
        period/duty 缓存 (_write_period / setup_start_value / set_pwm 经 set_register
        写入) 均在本表, 随全量重推按 16-bit 单帧下发; 运行期新值仍优先走
        send_register_32 的 F0[n]+F1[n] 配对写."""
        self._cancel_deferred()   # 即将全量下发, pending 作废 (其值已在 reg_dict 里)
        reactor = self._mcu.get_printer().get_reactor()
        printtime = self._mcu.estimated_print_time(reactor.monotonic())
        buf = []
        for key in self.reg_dict:
            ch, reg_type = key
            if ch not in self._used_channels or (skip_mask >> ch) & 1:
                continue  # 未使用通道不下发 (避免使能空通道轮询致断链噪声);
                          # skip_mask 断链/挂起通道不下发 (周期重推专用)
            if ch == self._common_ch and self._ch_route:
                # 有逻辑通道路由到公共线时不推公共通道自身的 reg_dict 块: 固件里该线
                # 已由路由来的活动通道接管 (其自身通道号不收发), 这块配置发下去只是
                # 空占一个寄存器块. 公共通道若因任何探活/历史写入了 reg_dict (默认零值
                # ADC_EN=0 等), 也不会再覆盖活动通道的配置 -- 两者的寄存器块相互独立
                # (V1.10.0 路由表之前二者共用公共通道的寄存器块, 后写会覆盖, 见
                # klippy(70).log "恒显 148.9°C" 案例).
                # 无路由时不跳: 公共线若有用户直配引脚, 这是唯一下发路径 (配置警告见
                # set_active_channel).
                continue
            if _is_readonly(ch, reg_type,
                            self.reg_dict.get((ch, REG_ADC_EN), 0)):
                continue  # 只读寄存器不下发 (ADC 模式脚的 F0/F1; 此处无 F0/F1)
            value = self.reg_dict[key]
            if reg_type == REG_DATA:
                # 载波位翻转: 周期重推的 DATA 同值帧到不了小板 (主控转发侧
                # changed 抑制), 每轮翻转输入脚 DATA 位迫使全链路按变化转发, 任意
                # 丢失写 (含加热器末次 OFF 卡开) 2s~interval 内自愈. 连接/重启重推
                # 同样受益 (翻转后的值即新影子, 幂等).
                self._flip_carrier(key)
                value = self.reg_dict[key]
            buf += [ch & 0xFF,   # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
                    reg_type & 0x7F,
                    (value >> 8) & 0xFF,
                    value & 0xFF]
            self._note_api(ch, writes=1)  # 按帧计数 (buf 只在非空时整体下发, 帧必发)
        if buf:
            clock = self._mcu.print_time_to_clock(printtime)
            step = SPI_WRITE_BATCH_REGS * 4   # 每批 6 帧×4B = 24B (≤56B data 上限)
            self._touch_heartbeat()
            for i in range(0, len(buf), step):
                self._spi.spi_send(buf[i:i + step],
                                   minclock=self._last_clock, reqclock=clock)
            self._last_clock = clock

    def handle_connect(self):
        """连接时下发所有缓存寄存器, 启动需要的轮询定时器"""
        self._push_all_registers()
        # 路由表无条件整表同步固件 (V1.10.2): ① 配置期 initial_active_channel 已写入
        # _ch_route 但 spi_send 尚不可用; ② STC32G 重启后固件路由表回到恒等; ③ klippy
        # 重启而主控未重启时, 固件里还留着上一会话的路由 (如重启时工具头上有热端,
        # 其通道路由在公共线上). 本方法与 set_active_channel 都只发相对主机路由表
        # "有变化"的项, 新会话的主机表为空, 残留路由若不在此清掉就永远留着: 该逻辑
        # 通道继续从公共线收发, 它的空停靠位被判"在位" -> 开机检测误报全在坞;
        # 随后看门狗按"公共线无小板"挂起公共线, 又把走在这根线上的活动工具断开
        # (2026-12-16 实机 klippy(74).log: 开机约 30s 后工具头热端自动断链).
        # 故未路由的通道一律发恒等路由 (固件对无变化的项不做任何处理).
        for ch in range(1, NUM_CHANNELS):
            self._send_route(ch, self._ch_route.get(ch, ch))
        # 挂起掩码无条件同步固件 (不只 _suspend_dirty 时): ① 配置期 (initial_active_channel
        # 的自动空槽挂起 / 手动 API) 改过掩码但 spi_send 尚不可用, 须补发; ② 固件侧挂起位
        # 不随 klippy 重启清除 (master 保持运行), 上次会话残留的挂起位 (如 UNTOOL 后挂起的
        # 公共通道 P1) 会让固件持续静默该线 -> 开机断链检测/换接等待对它误判断链。
        # 无条件下发 host 期望值把残留位清掉。
        self._send_suspend_mask()
        reactor = self._mcu.get_printer().get_reactor()
        if any(self._input_callbacks.values()):
            self._poll_timer = reactor.register_timer(
                self._input_poll_event, reactor.NOW)
        if self._adc_channels:
            self._adc_timer = reactor.register_timer(
                self._adc_poll_event, reactor.NOW)
        # 收窄用了本扩展器 ADC 的加热器的执行死区. heaters.py 的 pwm_delay
        # 取自 sensor.get_report_time_delta(MCU 批量上报型常量 REPORT_TIME=0.3s),
        # 对主机轮询型 ADC 是纯执行死区 (采样到手即新鲜), 会 3 倍放大数字模式调功
        # 的振荡周期. pwm_delay 是 Heater 实例属性且 set_pwm 每次动态读, connect 后
        # (所有加热器已构造完) 直接改属性即可, 不动 adc_temperature.py / heaters.py.
        if self._adc_channels:
            heaters = self._printer.lookup_object('heaters', None)
            if heaters is not None:
                for name, heater in heaters.heaters.items():
                    adc = getattr(getattr(heater, 'sensor', None),
                                  'mcu_adc', None)
                    if (isinstance(adc, SPIStcIO_adc)
                            and adc._expander is self):
                        heater.pwm_delay = adc.get_report_time_delta()
                        # 链路看门狗联锁表 (热敏开路方向满量程 + 目标>0
                        # -> 强制清零; connect 后所有加热器已构造完, 建表安全).
                        # 同时供意外断链时提前清加热目标使用, 不再要求
                        # 开启链路看门狗.
                        self._wd_heaters.append((name, heater, adc))
        # 心跳/保活: 空闲满 HEARTBEAT_PERIOD(1s) 才 fire 一次 P0 INPUT 保活读, 刷新 master 的
        # last_spi_us (防 spi_watchdog 2s 无 SPI 误清 out_data), 并查 STATUS_REBOOTED 检测 STC32G 重启
        # -> 先清零再重推全量配置. 有事不发: 任何 SPI 读/写都经 _touch_heartbeat 把本定时器自动延后
        # (input/adc 轮询与各类写持续推后, 活动期永不 fire). 无轮询引脚时心跳是唯一保活读, 空闲每 1s 补一次.
        self._heartbeat_timer = reactor.register_timer(
            self._heartbeat_event, reactor.NOW)
        # 周期状态重推 (state_repush_interval, 默认关): 写无回执, 幂等重推
        # 自愈任意丢失写 (数字输出翻转 / 末次 OFF / 硬件 PWM duty), 跳过断链/挂起通道
        if self._repush_interval:
            self._repush_timer = reactor.register_timer(
                self._state_repush_event,
                reactor.monotonic() + self._repush_interval)
        # 链路看门狗: 开机宽限避开换头插件的开机工具检测, 之后每 interval 秒一轮 (联锁扫描每轮无条件, 映射评估须
        # 安静门控, 见 _wd_event). 探测/评估纯 SPI 读, 不产生 gcode 活动.
        if self._wd_interval:
            self._wd_timer = reactor.register_timer(
                self._wd_event, reactor.monotonic() + WD_BOOT_GRACE)

    # ---- 通道路由 (多热端工具切换) ----

    def _phys_ch(self, ch):
        """逻辑通道 ch 当前使用的物理线号 (无路由 = 自己的线). 仅用于按物理线号
        的查询 (挂起掩码等); SPI 帧的 CH 字节恒为逻辑通道号, 不经本函数."""
        return self._ch_route.get(ch, ch)

    def _line_owner(self, line):
        """物理线 line 当前由哪个逻辑通道收发: 有逻辑通道路由到该线即为它, 否则是
        线自己的通道号 (与固件 line_owner[] 一致)."""
        for ch, l in self._ch_route.items():
            if l == line:
                return ch
        return line

    def _send_route(self, ch, line):
        """把"逻辑通道 ch 使用物理线 line"写入固件 REG_DIAG_CH_ROUTE (每通道诊断
        寄存器, 16-bit 写; CH 字节 = 逻辑通道号). 直接 spi_send (同
        _send_suspend_mask 模式), 不经 send_register 以免进 reg_dict 配置缓存.
        固件主循环应用: 该通道无帧在途时换线, 保守标失联 + 短帧探活 + 成功后全量
        重同步 (STATUS 在收到新线上小板应答前一直报失联)."""
        data = [ch & 0xFF, REG_DIAG_CH_ROUTE & 0x7F,
                (line >> 8) & 0xFF, line & 0xFF]
        self._note_api(ch, writes=1)
        self._touch_heartbeat()
        self._spi.spi_send(data)

    def _send_suspend_mask(self):
        """把 _suspend_mask 写入固件 REG_DIAG_CH_SUSPEND (通道无关全局诊断, 16-bit 写).
        直接 spi_send (同 _clear_boot_flag 模式), 不经 send_register 以免进 reg_dict
        配置缓存被 _push_all_registers 重推. 固件 ISR 只暂存, 主循环 ch_suspend_task
        应用变迁 (挂起标失联 / 恢复探活全量重同步)."""
        self._suspend_dirty = False
        data = [LOCAL_CH & 0xFF, REG_DIAG_CH_SUSPEND & 0x7F,
                (self._suspend_mask >> 8) & 0xFF, self._suspend_mask & 0xFF]
        self._note_api(LOCAL_CH, writes=1)
        self._touch_heartbeat()
        self._spi.spi_send(data)

    def _set_suspend_bit(self, ch, suspend, send=True):
        """改 _suspend_mask 的单通道位并同步固件. 返回 True 表示位有变化."""
        if ch == LOCAL_CH or ch < 0 or ch >= NUM_CHANNELS:
            return False  # P0 本地节点不经 UART, 固件侧亦屏蔽
        bit = 1 << ch
        if suspend:
            if self._suspend_mask & bit:
                return False
            self._suspend_mask |= bit
        else:
            if not (self._suspend_mask & bit):
                return False
            self._suspend_mask &= ~bit
        # 恢复时清失联日志限频与兜底重推计时 (固件侧恢复探活期间会短暂报失联)
        if not suspend:
            self._link_lost_logged &= ~bit
            self._link_lost_time.pop(ch, None)
        if self._wd_interval:
            # 挂起位变迁后看门狗静置窗 -- 固件恢复探活/挂起静默期间镜像
            # 状态处于过渡, 须等重同步完成后再评估 (_wd_evaluate settle 检查)
            self._wd_settle_until = (
                self._mcu.get_printer().get_reactor().monotonic() + WD_SETTLE)
        if send and self._heartbeat_timer is not None:
            self._send_suspend_mask()
        else:
            # 未连接 (handle_connect 前 spi_send 不可用) 或明确暂缓: 标脏待补发
            self._suspend_dirty = True
        return True

    def set_channel_suspended(self, ch, suspend=True):
        """挂起/恢复物理通道 ch 的固件轮询 (REG_DIAG_CH_SUSPEND 掩码位).

        挂起: 固件停止在该 UART 线收发 (换接窗口静默公共通道防双 TX 电气冲突 +
        幽灵应答; 静默空槽位免超时噪声), 通道标失联 (STATUS 如实上报).
        恢复: 固件发 ADC_CFG 短帧探活, 首次成功应答走失联恢复路径全量重同步
        (小板换接断电复位后寄存器全丢, 整表重推). 手动调用的位后续
        set_active_channel 的自动管理不会动 (只管理自己挂起的空槽位)."""
        changed = self._set_suspend_bit(ch, suspend)
        logging.info(
            "spi_stc_io '%s': 通道 P%d %s (挂起掩码=0x%04X)",
            self._name, ch, '挂起 (停止轮询)' if suspend else '恢复 (探活重同步)',
            self._suspend_mask)
        return changed

    def get_suspend_mask(self):
        """当前挂起掩码 (bit ch=1 -> 通道 ch 已挂起)."""
        return self._suspend_mask

    def _clear_link_stats(self, ch):
        """写固件 REG_DIAG_STATS_CLEAR (0x28) 清通道 ch 的链路统计:
        ch_tx_total (bit31 断链镜像保留)/ch_tx_loss/ch_rx_loss. 固件同时置
        DIRTY_STATS_CLEAR 复用重启清逻辑经 FT_STATS_CLEAR 帧清小板 tx_err_count --
        tx_loss 是 FT_POLL 回传的小板绝对值, 只清主控侧会被下轮 POLL 旧值回填.
        直接 spi_send (同 _send_suspend_mask 模式), 不经 send_register 以免进
        reg_dict 配置缓存被 _push_all_registers 重推; 也不置通道 enabled."""
        self._note_api(ch, writes=1)
        self._touch_heartbeat()
        self._spi.spi_send([ch & 0xFF, REG_DIAG_STATS_CLEAR & 0x7F, 0x00, 0x00])

    def set_led_mode(self, ch, mode):
        """写固件 REG_DIAG_LED_MODE (0x2A) 设置通道 ch 小板工作指示灯 (P1.4) 正常态模式
        (LED_MODES). 固件存值并置脏, 经 FT_LED_CFG 帧下发小板, 小板确认后才清脏 (失败
        重发); 链路失联恢复时固件自动重发 (小板断电复位会回默认模式).
        直接 spi_send (同 _clear_link_stats 模式), 不经 send_register 以免进 reg_dict;
        也不置通道 enabled (通道未被其他配置使用时, 模式在其启用后的首轮下发)."""
        self._note_api(ch, writes=1)
        self._touch_heartbeat()
        self._spi.spi_send([ch & 0xFF, REG_DIAG_LED_MODE & 0x7F,
                            0x00, mode & 0xFF])

    def set_active_channel(self, logical_ch, repush=True, mapped=True):
        """设定活动工具通道路由: 逻辑通道 logical_ch 改走公共线 (工具头触点线),
        其余通道走回自己的线 (上一个活动工具回到自己的停靠线).

        路由由主控固件执行 (V1.10.0): 本方法把变化了的路由写入固件
        (REG_DIAG_CH_ROUTE), 此后逻辑通道的读写帧 CH 字节不变, 固件负责从正确的线
        收发. 固件应用换线时保守标失联并发短帧探活, 首次应答后按自己的影子全量
        重同步 -- 小板无论是否断电复位都能恢复配置.

        多热端工具切换: 小板随热端移动, 工具头触点换接可能使小板断电复位 (寄存器
        全丢). 故本方法默认 repush=True: 换路由后全量重推 reg_dict, 保证固件影子里
        是各逻辑通道的最新配置 (含 ADC_EN / DIR / PULLUP / 加热 DATA / PWM duty, 即
        停靠保温的末次目标状态).
        调用时机: 物理换接完成后 (旧热端已入坞, 新热端已上工具头).
        logical_ch=None 清除路由 (全部走回自己的线).

        全拉线模式 (未配置 common_channel, 无公共通道): 不做路由, 本方法只登记
        活动工具 (逻辑通道) -- 供坞内热端功率分配豁免 (活动工具的热端不限功率);
        不挂起任何通道 (活动工具的小板就在自己的线上), 也无需重推.

        mapped=False (触点/拉线混合模式): 即使配置了 common_channel 也只登记活动工具,
        不把活动工具路由到公共线、不挂起通道 -- 供拉线热端 (始终走自己的固定通道)
        上头时登记, 仅用于坞内热端功率分配豁免."""
        if logical_ch is not None:
            gcode = self._printer.lookup_object('gcode')
            if logical_ch < 0 or logical_ch >= NUM_CHANNELS:
                raise gcode.error(
                    "set_active_channel: 通道 P%d 越界 (P0..P10)" % logical_ch)
            if logical_ch == LOCAL_CH:
                raise gcode.error(
                    "set_active_channel: 通道不能是 P0 (本地节点无 UART 专线)")
        remap = mapped and self._common_ch is not None
        if not repush:
            # 不重推时先 flush 在途延迟写, 保持"末次命令值已下发"语义; 重推路径由
            # _push_all_registers 统一作废 pending (最新值已在 reg_dict).
            self._flush_deferred_writes()
        old_active = self._active_ch  # 改路由前的旧活动通道 (自动挂起管理用)
        if self._wd_interval and remap and logical_ch != old_active:
            # 路由变迁后看门狗静置窗 (镜像保守断链 + 固件换线探活重同步期间
            # 状态过渡, 等轮询读到真实 STATUS 再评估)
            self._wd_settle_until = (
                self._mcu.get_printer().get_reactor().monotonic() + WD_SETTLE)
        self._active_ch = logical_ch
        if self._power_budget is not None:
            # 坞内热端功率分配: 不受限的热端范围随活动通道变了, 立即把坞内在开的
            # 总功率压回预算内 (刚回坞的原活动热端可能仍在开, 见 enforce).
            self._power_budget.enforce(self._mcu.estimated_print_time(
                self._printer.get_reactor().monotonic()))
        if not remap:
            # 无路由模式 (全拉线, 或 mapped=False 的拉线热端): 仅登记活动工具
            # (上面的功率分配纠正已做), 无路由可建;
            # 小板不随工具移动, 寄存器状态未变, 不重推
            if self._ch_route:
                # 触点/拉线混合: 上一个活动工具是触点热端 (仍路由在公共线上),
                # 拉线热端上头后须把它路由回自己的停靠线 (V1.10.0 重构时此分支
                # 漏清路由表, 固件继续把该通道路由到公共线)
                old_route, self._ch_route = self._ch_route, {}
                if self._heartbeat_timer is not None:
                    for ch in sorted(old_route):
                        self._send_route(ch, ch)
                        self._link_state_mask |= 1 << ch
            logging.info(
                "spi_stc_io '%s': 活动工具 -> %s (无公共通道映射)",
                self._name,
                'P%d' % logical_ch if logical_ch is not None else '无')
            return
        if logical_ch is not None and logical_ch != self._common_ch:
            # 公共通道上若直接配了引脚, 会与活动通道争用同一物理线 (固件里该线由
            # 路由来的活动通道接管, 公共通道自身的引脚读不到数据)
            if self._common_ch in self._used_channels:
                logging.warning(
                    "spi_stc_io '%s': 公共通道 P%d 上配置了引脚, 与活动通道 P%d "
                    "的映射冲突 (活动通道路由到公共线后, 公共通道自身的引脚不再"
                    "收发) - 公共通道应保留给工具头线, 各工具引脚配在自己的停靠通道",
                    self._name, self._common_ch, logical_ch)
        # 下发路由表 (先于下面的挂起位: 固件先换线, 随后"恢复旧活动工具停靠线"
        # 才作用于换线后的占用者). 只发有变化的项, 未连接时无法发送 -- 此时
        # _ch_route 已更新, handle_connect 会把整表补发给固件.
        new_route = {}
        if logical_ch is not None and logical_ch != self._common_ch:
            new_route[logical_ch] = self._common_ch
        old_route, self._ch_route = self._ch_route, new_route
        if self._heartbeat_timer is not None:
            for ch in sorted(set(old_route) | set(new_route)):
                line = new_route.get(ch, ch)
                if line != old_route.get(ch, ch):
                    self._send_route(ch, line)
        # 换接后两块小板的断链状态全部作废: 清失联日志限频与兜底重推计时, 重新观察
        for ch in (logical_ch, self._common_ch):
            if ch is not None:
                self._link_lost_logged &= ~(1 << ch)
                self._link_lost_time.pop(ch, None)
        # 链路状态镜像保守标断链: 换接后新映射的线状态未知 (旧值来自换接前的线,
        # 会误导 STC_IO_WAIT_LINK/宏立即判成功), 待下次轮询读到 STATUS 再刷新为真实值
        for ch in {logical_ch, old_active}:
            if ch is not None:
                self._link_state_mask |= 1 << ch
        # 空槽自动挂起: 活动工具的小板在公共线上, 它的停靠槽是空的 -> 挂起免超时
        # 噪声; 旧活动工具回自己的停靠线 -> 恢复 (探活重同步). 只动这两个位,
        # 用户 STC_IO_SUSPEND 手动挂的位 (如换接窗口的公共通道) 不受影响.
        # 公共通道位同样留给用户宏管理 (换接前挂起, SET_ACTIVE 后恢复).
        if logical_ch is not None and logical_ch != self._common_ch:
            self._set_suspend_bit(logical_ch, True)
        if (old_active is not None and old_active != self._common_ch
                and old_active != logical_ch):
            self._set_suspend_bit(old_active, False)
        logging.info(
            "spi_stc_io '%s': 通道映射切换 -> %s (公共 P%d)",
            self._name, 'P%d' % logical_ch if logical_ch is not None else '恒等',
            self._common_ch)
        if repush:
            self._push_all_registers()

    def set_watchdog_dock_channels(self, channels, force=False):
        """设置链路看门狗的停靠通道表 (供换头插件调用, 见 STC_IO_SUSPEND 同级的
        watchdog_dock_channels 配置项). 触点/拉线混合模式下拉线热端的通道恒为链接
        (热端在坞和在上头时是同一条线), 不能参与"空停靠位"判定, 换头插件据此把
        停靠通道表限定为触点热端. channels: [ch, ...]; 用户已在配置里显式写了
        watchdog_dock_channels 时不覆盖 (返回 False), force=True 强制覆盖."""
        channels = sorted(set(int(ch) for ch in channels))
        if any(ch <= LOCAL_CH or ch >= NUM_CHANNELS for ch in channels):
            raise self._printer.lookup_object("gcode").error(
                "set_watchdog_dock_channels: 通道须在 P1..P10")
        if self._wd_dock_channels is not None and not force:
            return False
        self._wd_dock_channels = channels
        return True

    def get_common_channel(self):
        """公共 (工具头触点) 通道号; 未配置 common_channel (全拉线模式) 时为 None."""
        return self._common_ch

    # ---- ADC 异常宽限  ----

    def _abnormal_delay(self, ch):
        """逻辑通道 ch 的 ADC 异常宽限: 换接窗口内 (set_expected_outage 声明) 用
        ADC_SWITCH_HOLD, 其余用 adc_abnormal_delay."""
        if ch in self._switch_outage:
            return ADC_SWITCH_HOLD
        return self._adc_abnormal_delay

    def _in_switch_window(self, ch):
        """逻辑通道 ch 是否处于换接窗口 (set_expected_outage 声明中)."""
        return ch in self._switch_outage

    def set_expected_outage(self, ch, active=True):
        """声明/撤销"换接窗口": 逻辑通道 ch 上的热端正在换接, 暂时读不到属正常.
        窗口内该通道的加热器 ADC 异常宽限用 ADC_SWITCH_HOLD (默认 40s, 盖住重新抓放
        的重试链), 且不触发意外断链的提前清目标; 非加热器 ADC (断料传感器 / 模拟
        按键等) 在窗口内不采纳任何采样, 沿用窗口前的末次值. 由换头插件在换接动作
        开始时声明、
        链路确认结束后撤销; ch=None 撤销全部."""
        if ch is None:
            self._switch_outage.clear()
        elif active:
            self._switch_outage.add(ch)
        else:
            self._switch_outage.discard(ch)

    def _is_printing(self):
        """虚拟 SD 正在打印 (不含暂停: 暂停期间不做自动入坞切换, 只清加热目标)."""
        pstats = self._printer.lookup_object('print_stats', None)
        return pstats is not None and pstats.state == 'printing'

    def _link_target_guard(self, eventtime):
        """意外断链的加热目标保护 (每次 ADC 轮询调用, 不依赖链路看门狗):
        断链/读失败持续一小段时间 (宽限 - LINK_TARGET_CLEAR_LEAD) 且目标>0 的加热器,
        - 不在打印时 (含暂停): 直接清零加热目标 + 告警, 不做入坞切换;
        - 打印中的非当前工具热端 (停靠备用/保温): 同样只清目标, 不中断打印;
        - 打印中的当前工具热端: 这里不动, 交给换头插件处理 (暂停打印 -> 清目标 ->
          自动入坞切换一次); 没装换头插件时, 宽限到期喂 -200 由 verify_heater 停机兜底.
        换接窗口内的通道不处理 (换头插件已自行清目标)."""
        if not self._wd_heaters:
            return
        print_time = self._mcu.estimated_print_time(eventtime)
        printing = self._is_printing()
        for name, heater, adc in self._wd_heaters:
            if heater.target_temp <= 0.:
                continue
            ch = adc.ch
            if ch in self._switch_outage:
                continue
            if printing and ch == self._active_ch:
                continue
            lld = adc.get_link_lost_duration(print_time)
            if lld is None:
                continue
            delay = self._adc_abnormal_delay
            if lld < delay - min(LINK_TARGET_CLEAR_LEAD, delay * 0.5):
                continue
            target = heater.target_temp
            heater.set_temp(0.)   # 无 print_time, reactor 线程安全
            self._wd_alert(
                'linklost:%s' % name,
                "联锁: %s 链路断/读失败持续 %.1fs 且目标 %.0f°C -> 强制清零 "
                "(加热棒已由小板/主控看门狗强制关断; 请检查该热端的触点)"
                % (name, lld, target), loud=True)

    def get_watchdog_interval(self):
        """链路看门狗轮询周期 (秒); 0 = 未启用."""
        return self._wd_interval

    def get_active_channel(self):
        """当前活动工具的逻辑通道 (None = 无活动工具). 触点模式下即映射到公共
        通道的逻辑通道; 全拉线模式仅登记 (无映射)."""
        return self._active_ch

    def get_status(self, eventtime=None):
        return {
            'version': SPI_STC_IO_VERSION,
            'common_channel': (None if self._common_ch is None
                               else 'P%d' % self._common_ch),
            'adc_abnormal_delay': self._adc_abnormal_delay,
            'switch_outage': sorted('P%d' % ch for ch in self._switch_outage),
            'active_channel': ('P%d' % self._active_ch
                               if self._active_ch is not None else None),
            'channel_map': {'P%d' % lg: 'P%d' % ph
                            for lg, ph in self._ch_route.items()},
            'suspended_channels': ['P%d' % ch
                                   for ch in range(NUM_CHANNELS)
                                   if self._suspend_mask & (1 << ch)],
            # 断链通道列表 (STATUS_LINK_LOST 镜像, 每次轮询刷新; 换头插件判定换接
            # 成功的依据: SET_ACTIVE 后活动通道出现在/消失于此列表). 宏内访问:
            #   {% if 'P1' in printer['spi_stc_io <名>'].link_lost %} ... {% endif %}
            'link_lost': ['P%d' % ch
                          for ch in range(NUM_CHANNELS)
                          if self._link_state_mask & (1 << ch)],
            # 链路看门狗 (link_watchdog_interval=0 时 enabled=False 恒静默):
            #   enabled: 是否启用 / interval: 轮询周期
            #   last_result: 末轮结果 ('boot'/'ok'/'settle'/'cooldown'/'repair:R0*'/
            #     'watch:<规则>'/'sync:A'/'clear:B'/'alert:<规则>')
            #   last_sync: 末次自动同步 {'action','channel'} 或 None
            #   open_circuit: [{'heater','kind','duration'}] (联锁/断链异常中)
            #   interlocked: 联锁强制清零目标中的加热器名
            'watchdog': {
                'enabled': bool(self._wd_interval),
                'interval': self._wd_interval,
                'last_result': self._wd_last_result,
                'last_sync': self._wd_last_sync,
            'place_wait': self._wd_place_wait,
                'open_circuit': list(self._wd_open_circuits),
                'interlocked': list(self._wd_interlocked),
            },
            # 坞内热端功率分配 (未启用为 None): budget_w 预算 / load_w 坞内
            #   当前在开总功率 / exempt_channel 不限功率的活动通道 / heaters 各热端明细
            'power_budget': (self._power_budget.get_status(eventtime)
                             if self._power_budget is not None else None),
        }

    def _check_power_heaters(self):
        """klippy:ready: 启用功率分配后, 本扩展器上的每个加热器引脚都必须在
        heater_powers 里声明功率 -- 漏声明的热端若不参与分配即可绕过预算 (总功率
        失去上限), 故直接报配置错误. 顺便提示声明了却不存在的引脚."""
        heaters = self._printer.lookup_object('heaters', None)
        heater_pwms = set()
        if heaters is not None:
            for name, heater in heaters.heaters.items():
                pwm = getattr(heater, 'mcu_pwm', None)
                if isinstance(pwm, SPIStcIO_pwm) and pwm._expander is self:
                    heater_pwms.add((pwm._ch, pwm._pin_num))
                    if pwm._budget_watts is None:
                        raise self._printer.config_error(
                            "spi_stc_io '%s': 已启用 heater_power_budget, 加热器 '%s' "
                            "的引脚 P%d.%d 未在 heater_powers 中声明功率"
                            % (self._name, name, pwm._ch, pwm._pin_num))
        unused = sorted(set(self._power_budget._powers) - heater_pwms)
        if unused:
            logging.warning(
                "spi_stc_io '%s': heater_powers 中的 %s 没有对应的加热器",
                self._name, ', '.join('P%d.%d' % key for key in unused))

    # ---- 链路看门狗  ----
    #
    # 换头插件中途失败会残留不一致状态 (映射未同步 / 通道挂起残留), 传统表现: 工具头
    # 上的热端温度显示 ~-109°C (满量程 ADC 经热敏表外推) 无人发现. 看门狗定期探测
    # 把通道状态拉回物理实际: 空闲期自动同步映射, 异常态限频告警; 另有一块**不受
    # 安静门控**的热敏开路联锁 -- 链路正常但热敏开路 + 目标>0 是唯一无固件保护的
    # 失控路径 (从机 heater_overtemp_off 只防高温方向, min_temp 堵不住换接期合法
    # 低温显示, 从机 heater_safety_off 只在 UART 断链时动作).
    #
    # 判定表 (A=活动映射, P1=公共线探测, E=空停靠位 [未挂起/非活动/镜像断链]):
    #   规则 A: A=None ∧ P1 有板 ∧ |E|=1  -> 自动同步 set_active(E[0]) + 回调宏 SET
    #   规则 B: A≠None ∧ P1 确认失联      -> 清映射 + 告警 + 回调宏 CLEAR
    #   规则 C: A≠None ∧ |E|≥1            -> 仅告警 (另有热端不在坞)
    #   规则 D: A=None ∧ |E|≥2            -> 仅告警 (歧义, 请手动指定)
    #   规则 E: A=None ∧ P1 失联 ∧ |E|=1  -> 告警"去向不明" + 重挂 P1 + 探测冷却
    #   规则 X: A=None ∧ P1 有板 ∧ |E|=0  -> 仅告警 (矛盾: 头数异常)
    #   OK1-3: 一致态静默; OK3 (无工具+P1 未挂起) 顺手重挂 P1 恢复空线静默
    # 修复步 (立即执行, 免二次确认):
    #   R0a: P1 挂起 ∧ A≠None             -> 恢复 P1 (换接窗口内换头插件中断残留)
    #   R0b: 停靠位挂起 ∧ ≠A              -> 恢复 (放回动作中断残留; 用户故意手动
    #        挂起的停靠位也会被恢复, 见文档风险节)
    #   R0c: P1 挂起 ∧ A=None ∧ |E|=1     -> 恢复 P1 探测 (区分 UNTOOL 后正常静默
    #        与抓取中断残留: 前者停靠位全占用, 后者恰一空); 探测冷却内不重复
    #   R0d: A=None ∧ P1 未使能           -> poke REG_DIR 启用固件轮询 (读不置
    #        enabled, 未使能通道的直读 STATUS 不可靠)
    # 同一判定连续 2 轮 (≥2*interval) 才动作, 防瞬时接触抖动误清/误设映射.

    def _wd_event(self, eventtime):
        try:
            # 联锁不受安静门控: 打印中热敏开路正是失控场景; 换接窗口内换头插件先清目标再
            # 断接触, 不会误触
            self._wd_scan_heaters(eventtime)
            if self._wd_is_quiet():
                self._wd_evaluate(eventtime)
        except Exception:
            # timer 永不死: 看门狗自身异常不能停掉安全监测
            logging.exception("spi_stc_io '%s': 链路看门狗轮次异常", self._name)
        return eventtime + self._wd_interval

    def _wd_is_quiet(self):
        """安静门控: 换头插件全程持 gcode 互斥锁 (含 TEMPERATURE_WAIT/G4 等待),
        天然屏蔽换接窗口; 打印中不评估映射 (打印期映射管理属宏职责). 判定全程
        不碰 toolhead.get_last_move_time(会推进 print_time)."""
        idle = self._printer.lookup_object('idle_timeout', None)
        if idle is not None and idle.state not in ('Idle', 'Ready'):
            return False
        gcode = self._printer.lookup_object('gcode')
        if gcode.get_mutex().test():
            return False
        pstats = self._printer.lookup_object('print_stats', None)
        if pstats is not None and pstats.state == 'printing':
            return False
        return True

    def _wd_scan_heaters(self, eventtime):
        """热敏开路联锁扫描 (每轮无条件, 不受安静门控).

        kind='fullscale' (链路正常但采样持续开路方向满量程) 且持续 > WD_OPEN_SUSTAIN:
        目标>0 -> heater.set_temp(0.) 每轮重触发 (幂等; 用户在故障未排除时重新设
        目标也会被再次清零) + 限频告警; 目标=0 -> 限频警告. 换接窗口内换头插件先清目标再
        断接触, 被移动工具不会误触. 断链/读失败的提前清目标改由 _link_target_guard
        负责, 此处只把已超宽限的断链暴露进 status."""
        if not self._wd_heaters:
            return
        print_time = self._mcu.estimated_print_time(eventtime)
        interlocked = []
        open_circuits = []
        for name, heater, adc in self._wd_heaters:
            oc = adc.get_open_circuit(print_time)
            if oc is None:
                continue
            kind, dur = oc
            open_circuits.append({'heater': name, 'kind': kind,
                                  'duration': round(dur, 1)})
            if kind != 'fullscale' or dur < WD_OPEN_SUSTAIN:
                continue  # 未坐实 / 已有固件保护, 只入 status
            if heater.target_temp > 0.:
                target = heater.target_temp
                heater.set_temp(0.)   # 无 print_time, reactor 线程安全
                interlocked.append(name)
                self._wd_alert(
                    'interlock:%s' % name,
                    "联锁: %s 热敏开路 (ADC 开路方向满量程持续 %.1fs, 链路正常) "
                    "且目标 %.0f°C -> 强制清零 (此路径从机无保护, PID 会满功率"
                    "加热; 请检查热敏/接线)" % (name, dur, target), loud=True)
            else:
                self._wd_alert(
                    'open:%s' % name,
                    "警告: %s 热敏开路方向满量程持续 %.1fs (目标已为 0, 仅提示)"
                    % (name, dur))
        self._wd_interlocked = interlocked
        self._wd_open_circuits = open_circuits

    def _wd_dock_list(self):
        """停靠通道表: 显式配置 (watchdog_dock_channels) 优先, 缺省 = 已使用通道
        减去本地 P0 / 公共通道."""
        if self._wd_dock_channels is not None:
            return self._wd_dock_channels
        return sorted(self._used_channels - {LOCAL_CH, self._common_ch})

    def _wd_empty_docks(self, docks):
        """空停靠位: 未挂起 (挂起 = 设计内静默, 固件报断链不作数) / 非活动 (活动
        工具的槽位本来空) / 镜像断链 (小板不在坞)."""
        return [d for d in docks
                if d != self._active_ch
                and not (self._suspend_mask & (1 << d))
                and self.get_link_lost(d)]

    def poke_dir_enable_polling(self, ch):
        """直接写通道 ch 的 REG_DIR 启用固件轮询 (寄存器写即 enabled). 不经
        send_register: 那会把 ch 加进 _used_channels/reg_dict 缓存, 之后
        _push_all_registers 重推会把 ch 的默认零值寄存器 (ADC_EN=0 等) 推给
        该线上的小板, 覆盖活动通道经映射下发的真实配置 -- 2026-11-25 实机
        klippy(70).log "公共端恒显 148.9°C" 根因: WAIT_LINK P10 探活走
        send_register_now 把公共通道钉进 _used_channels, 此后每次换头重推
        先发活动工具真实配置再后发 P10 默认零值块 (后写覆盖), 主控 ADC_EN
        影子被清零 -> 复位小板默认 0x012E 的 adc_en 也被 ADC_CFG(0) 抹掉 ->
        FT_POLL 两侧同为 8 字节空载长度恰好匹配, 链路"健康"零失联零丢包,
        F0 影子冻结在上一占用者末值, 全部护栏 (跳变/宽限/verify_heater/
        看门狗) 因"恒定且合理"而绕过, 冻值跨占用者存活数小时. DIR 写
        0xFFFF (全输入, 安全方向: 加热脚变输入即断热) 仅用于触发固件开始
        轮询, 链路状态由后续直读刷新. CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)."""
        data = [ch & 0xFF, REG_DIR & 0x7F, 0xFF, 0xFF]
        self._note_api(ch, writes=1)
        self._touch_heartbeat()
        self._spi.spi_send(data)

    def _wd_poke_common(self):
        """R0d: 直接写公共通道 REG_DIR 启用固件轮询 (同 _send_suspend_mask 直发
        模式). 见 poke_dir_enable_polling: 绝不能经 send_register (公共通道进
        reg_dict 缓存后, 重推默认零值会覆盖活动通道映射下发的真实配置)."""
        self.poke_dir_enable_polling(self._common_ch)
        self._wd_poked = True

    def _wd_evaluate(self, eventtime):
        """映射状态评估 (安静门控内每轮调用): 静置检查 -> 修复步 R0* -> 探测 ->
        判定表 (同一判定连续 2 轮才动作)."""
        # 静置窗: 映射/挂起刚变更 (换头插件正常动作或本看门狗自己的修复/同步), 镜像
        # 处于过渡期, 等固件探活重同步 + 轮询读到真实 STATUS 再评估
        if eventtime < self._wd_settle_until:
            self._wd_last_result = 'settle'
            return
        common = self._common_ch
        if common is None:
            # 全拉线模式 (未配置 common_channel): 没有公共通道, 通道映射 /
            # 空槽挂起的自愈与映射自动同步都不适用 (小板不随工具移动, 各热端
            # 常驻自己的走线). 看门狗只跑热敏开路联锁 (_wd_scan_heaters).
            self._wd_last_result = 'wired'
            return
        docks = self._wd_dock_list()
        common_suspended = bool(self._suspend_mask & (1 << common))
        # ---- 修复步 R0* (立即执行, 免二次确认) ----
        # R0a: 公共线挂起但映射在位 = 换头插件在"挂起公共线"与"SET_ACTIVE"之间中断
        if common_suspended and self._active_ch is not None:
            self.set_channel_suspended(common, False)
            self._wd_last_result = 'repair:R0a'
            return
        # R0b: 停靠位挂起但非活动工具槽位 = 放回动作中断残留 -> 恢复轮询看真实状态
        stuck = [d for d in docks
                 if d != self._active_ch and (self._suspend_mask & (1 << d))]
        if stuck:
            for d in stuck:
                self.set_channel_suspended(d, False)
            self._wd_last_result = 'repair:R0b'
            return
        empty = self._wd_empty_docks(docks)
        # R0c: 公共线挂起 + 无映射 + 恰一空停靠位: 可能是抓取中断残留 (头实际在
        # 工具头上) -- 恢复公共线探测区分之; 停靠位全占用 = UNTOOL 后正常静默
        # 不动 (P1 空线保持挂起免噪声)
        if common_suspended and self._active_ch is None:
            if len(empty) == 1:
                if eventtime >= self._wd_probe_after:
                    self.set_channel_suspended(common, False)
                    self._wd_wait_since = None     # 新一轮探测: 重新计放置等待
                    self._wd_last_result = 'repair:R0c'
                else:
                    self._wd_last_result = 'cooldown'
            else:
                self._wd_last_result = 'ok'
            return
        # R0d: 无映射且公共线从未使能 -- 固件无轮询, 直读 STATUS 不可靠 -> poke
        # 启用, 下轮起再判. A≠None 时公共线已被活动通道的映射流量轮询, 无需 poke.
        if (self._active_ch is None and common not in self._used_channels
                and not self._wd_poked):
            self._wd_poke_common()
            self._wd_last_result = 'repair:R0d'
            return
        # ---- 探测: 公共线直读 (读本身刷新 common 镜像) + 停靠位镜像兜底刷新 ----
        # (多数停靠位已被 ADC/输入轮询持续刷新, 此处兜底保证判定用的是新鲜状态)
        _val, status = self.read_register_with_status((common, REG_DIR))
        p1_lost = bool(status & STATUS_LINK_LOST)
        live = [d for d in docks
                if d != self._active_ch and not (self._suspend_mask & (1 << d))]
        if live:
            results = self._read_batch_16([(d, REG_DIR) for d in live])
            for d, (_v, _s, mis) in zip(live, results):
                if mis:
                    # 错位帧退化单帧重读 (镜像不被错位 STATUS 污染)
                    self.read_register_with_status((d, REG_DIR))
            empty = self._wd_empty_docks(docks)
        # ---- 判定表 ----
        if self._active_ch is not None:
            if p1_lost:
                verdict = ('B', self._active_ch)
            elif empty:
                verdict = ('C', empty[0])
            else:
                verdict = ('OK1', None)
        elif len(empty) >= 2:
            verdict = ('D', None)
        elif len(empty) == 1:
            verdict = ('E', empty[0]) if p1_lost else ('A', empty[0])
        elif p1_lost:
            verdict = ('OK3', None)
        else:
            verdict = ('X', None)
        # 放置等待 (规则 E): 唯一空停靠位的热端多半正在被搬到工具头的路上. 公共线
        # 保持轮询, 等满 watchdog_place_wait 秒仍没有小板才进入下面的两轮确认.
        if verdict[0] == 'E' and self._wd_place_wait > 0.:
            if self._wd_wait_since is None:
                self._wd_wait_since = eventtime
            if eventtime - self._wd_wait_since < self._wd_place_wait:
                self._wd_last_result = 'await'
                return
        else:
            self._wd_wait_since = None
        # 同一判定连续 2 轮才动作 (瞬时接触抖动 / 探测毛刺不触发)
        if verdict == self._wd_verdict:
            self._wd_verdict_count += 1
        else:
            self._wd_verdict = verdict
            self._wd_verdict_count = 1
        if self._wd_verdict_count < 2:
            self._wd_last_result = 'watch:%s' % verdict[0]
            return
        rule, ch = verdict
        if rule == 'A':
            # 自动同步: 公共线上有小板且唯一空停靠位指明身份 (今天故障态 ~3 轮自愈)
            self.set_active_channel(ch)
            self._wd_last_sync = {'action': 'set', 'channel': 'P%d' % ch}
            self._wd_run_tool_macro(ch, 'SET')
            self._wd_alert(
                'sync:P%d' % ch,
                "看门狗自动同步: 公共线 P%d 上发现小板且唯一空停靠位为 P%d -> "
                "建立映射并回调 %s 更新工具状态" % (common, ch,
                                                    self._wd_tool_macro),
                loud=True)
            self._wd_last_result = 'sync:A'
        elif rule == 'B':
            # 公共线持续失联: 头不在工具头. 清映射 (旧工具停靠线随之恢复轮询,
            # 下轮探测自动揭示热端实际位置: 回坞 -> OK / 仍缺 -> 规则 C 告警)
            old = self._active_ch
            self.set_active_channel(None)
            self._wd_last_sync = {'action': 'clear', 'channel': 'P%d' % old}
            self._wd_run_tool_macro(old, 'CLEAR')
            self._wd_alert(
                'clear:P%d' % old,
                "看门狗: 活动通道 P%d 的公共线持续失联 -> 清除映射并回调 %s "
                "(旧工具停靠线已恢复轮询, 正在探测热端实际位置)" % (
                    old, self._wd_tool_macro), loud=True)
            self._wd_last_result = 'clear:B'
        elif rule == 'C':
            self._wd_alert(
                'missing:P%d' % ch,
                "看门狗: 映射在位但停靠位 P%d 空缺 (对应热端不在坞, 若非人为"
                "移动请检查)" % ch, loud=True)
            self._wd_last_result = 'alert:C'
        elif rule == 'D':
            self._wd_alert(
                'ambiguous',
                "看门狗: 多个停靠位空缺 (%s) 且无映射, 无法判断哪个热端在工具头"
                " -- 请手动 STC_IO_SET_ACTIVE 指定" % ', '.join(
                    'P%d' % d for d in empty), loud=True)
            self._wd_last_result = 'alert:D'
        elif rule == 'E':
            # 唯一空停靠位的热端不在坞也不在工具头: 重挂公共线 + 探测冷却, 防
            # 探测/告警循环 (冷却期后 R0c 会再探一次)
            self._wd_alert(
                'unknown:P%d' % ch,
                "看门狗: 停靠位 P%d 对应的热端去向不明 (不在坞, 公共线上也无) "
                "-- 请检查热端是否被取下/跌落; 公共线已重新挂起, %.0fs 后重探"
                % (ch, WD_PROBE_COOLDOWN), loud=True)
            self.set_channel_suspended(common, True)
            self._wd_probe_after = eventtime + WD_PROBE_COOLDOWN
            self._wd_wait_since = None
            self._wd_last_result = 'alert:E'
        elif rule == 'X':
            self._wd_alert(
                'contradiction',
                "看门狗: 公共线 P%d 上有小板但所有停靠位都被占用 (头数矛盾) -- "
                "请检查通道配置 / watchdog_dock_channels" % common, loud=True)
            self._wd_last_result = 'alert:X'
        else:  # OK1 / OK3: 一致态
            if (self._active_ch is None and p1_lost
                    and not common_suspended):
                # OK3: 无工具但公共线未挂起 -> 挂起恢复空线静默 (免空线超时噪声)
                self.set_channel_suspended(common, True)
            self._wd_last_result = 'ok'

    def _wd_alert(self, key, msg, loud=False):
        """看门狗告警 (同类 key 限频 WD_ALERT_REPEAT; 联锁动作本身不限频, 只限
        告警). respond_info 不需 gcode 互斥锁, reactor 线程安全."""
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._wd_last_alert.get(key, -1e9) < WD_ALERT_REPEAT:
            return
        self._wd_last_alert[key] = now
        gcode = self._printer.lookup_object('gcode')
        gcode.respond_info(('!! ' if loud else '// 看门狗: ') + msg)

    def _wd_run_tool_macro(self, ch, action):
        """执行工具语义回调宏: <watchdog_tool_macro> CHANNEL=P<n> ACTION=SET|CLEAR.
        回调负责簿记 current_tool / 持久化 (换头插件提供 _STC_TOOLCHANGER_SYNC),
        只做簿记不做运动/加热 -- 看门狗不持有工具语义."""
        gcode = self._printer.lookup_object('gcode')
        try:
            gcode.run_script("%s CHANNEL=P%d ACTION=%s"
                             % (self._wd_tool_macro, ch, action))
        except Exception:
            logging.exception(
                "spi_stc_io '%s': 看门狗回调宏 %s 执行失败",
                self._name, self._wd_tool_macro)
            self._wd_alert(
                'macrofail:%s' % action,
                "看门狗回调宏 %s 执行失败 (见日志), 工具状态可能未同步"
                % self._wd_tool_macro, loud=True)

    # ---- 引脚注册回调 ----

    def register_input_callback(self, ch, bitmask, invert, callback):
        self._input_callbacks[ch].append((bitmask, invert, callback))

    def register_adc_channel(self, adc):
        self._adc_channels.append(adc)

    def _tighten_adc_poll_period(self, adc, requested_report_time):
        """设定单个 ADC 通道自己的轮询周期 (分组轮询, 互不拖累).

        原先 report_time 收紧的是全扩展器共享的 _adc_poll_period -> 一个
        [gcode_button] analog (buttons.py 请求 ADC_REPORT_TIME=0.010, 钳到 50ms)
        把所有 ADC 通道 (温度传感器等) 一起加速数倍, SPI 总流量暴涨
        (STC_IO_API_STATS 实测 200ms->50ms 全通道 x4). 现改为每通道独立:
            adc._poll_period = max(ADC_POLL_MIN, min(adc_poll_period, report_time))
        _adc_poll_event 按各通道 _next_due 只批量读到期通道, 定时器排到最近
        到期时刻 -- 快消费者只加速自己, 不拖累其他通道.

        只收紧不放宽 (同一通道): 后到的慢请求 (如 heater 300ms) 不会拖回已
        收紧的周期. 多在配置加载期 (_adc_timer 尚未建) 调用, handle_connect
        建表即生效; connect 后调用则 update_timer NOW 立即重排. report_time
        低于 50ms (如 buttons 的 10ms) 被钳到 50ms -- 50ms 下 25ms debounce
        仍为单采样, 按钮延迟 ~50-100ms."""
        want = max(ADC_POLL_MIN,
                   min(self._adc_poll_period, requested_report_time))
        if want >= adc._poll_period:
            return
        adc._poll_period = want
        if self._adc_timer is not None:
            reactor = self._printer.get_reactor()
            reactor.update_timer(self._adc_timer, reactor.NOW)

    # ---- 轮询事件 ----

    def _process_input_read(self, ch, new_state, eventtime):
        """INPUT 值消费: 变更检测 + 触发输入回调 (_input_poll_event 与 ADC 捎带共用).

        _input_cache 异或检测天然幂等 -- 同一通道的 INPUT 被 _input_poll_event 和
        _adc_poll_event 捎带两处消费不会重复触发回调 (第二次 new_state == cache 即跳过),
        无需去重状态. 回调异常不向上抛 (与 _input_poll_event 原行为一致, 上层各自兜底)."""
        old_state = self._input_cache[ch]
        if new_state == old_state:
            return
        changed = new_state ^ old_state
        for bitmask, invert, callback in self._input_callbacks[ch]:
            if changed & bitmask:
                value = bool(new_state & bitmask) ^ invert
                callback(eventtime, value)
        self._input_cache[ch] = new_state

    def _input_poll_event(self, eventtime):
        # 批量读: 一次 spi_transfer 读所有有回调通道的 INPUT (零固件改动, 从机 phase
        # 状态机按帧循环), 替代逐通道 N 次事务. 错位帧退化单帧重读 (read_register_with_status).
        # ADC 捎带覆盖 : 该通道存在轮询周期 <= 本输入周期的 ADC 时, 其 INPUT 已由
        # _adc_poll_event 双读捎带刷新 (周期相同或更快), 此处跳过省一次批量 transfer;
        # ADC 更慢 (如加热器 300ms) 的通道仍在此轮询, 按钮延迟不劣化.
        piggy_chs = {adc.ch for adc in self._adc_channels
                     if adc._poll_period <= self._poll_period}
        chs = [ch for ch in range(NUM_CHANNELS)
               if self._input_callbacks[ch] and ch not in piggy_chs]
        reboot_status = 0  # 任一通道 STATUS 都带全局 reboot 位, 取最后一次成功的用于检测
        if chs:
            try:
                results = self._read_batch_16([(ch, REG_INPUT) for ch in chs])
            except Exception as e:
                logging.warning("spi_stc_io '%s' batch read INPUT failed: %s",
                                self._name, e)
                results = [(0, 0, True)] * len(chs)  # 全标错位 -> 逐帧退化单帧重读
            for ch, (new_state, status, mis) in zip(chs, results):
                if mis:
                    # 错位退化: 单帧重读该通道 (read_register_with_status 内含 8 次重试)
                    try:
                        new_state, status = self.read_register_with_status(
                            (ch, REG_INPUT))
                    except Exception as e:
                        logging.warning(
                            "spi_stc_io '%s' read CH%d INPUT failed: %s",
                            self._name, ch, e)
                        continue
                reboot_status = status
                if status & 0x01:
                    self._note_link_lost(ch)
                self._process_input_read(ch, new_state, eventtime)
        self._check_reboot(reboot_status)
        return eventtime + self._poll_period

    def _pack_dual_frames(self, adcs):
        """把到期 ADC 打包成双读帧: 同通道多 ADC 的 F0 两两配对一帧, 帧数从 N 降到
        ~ceil(N/2)+捎带; 有输入回调的通道每轮恰带一帧 INPUT -- _input_poll_event 的
        跳过规则依赖此刷新 (被跳过通道的 INPUT 只能由 ADC 轮询代刷, 一轮都不能漏);
        落单 F0 与 INPUT 配对, 无回调时 INPUT 仅作 reg2 填充 (读影子寄存器无副作用).

        配对方案 (k = 该通道到期 ADC 数):
          k 偶, 无回调: (F0,F0)×k/2                     -- 纯配对, 无 INPUT
          k 偶, 有回调: (F0,F0)×k/2 + (INPUT,F0[0]重读)  -- INPUT 独占一帧, reg2 须非0
                                                       (双读协议约束), 重复读 F0 无副作用
          k 奇:         (F0,F0)×(k-1)/2 + (落单F0,INPUT) -- 落单 F0 恰与 INPUT 互补

        返回帧列表 [(ch, reg1, reg2, adc1, adc2, inp_idx)]:
          adc1/adc2 = 槽位对应的 ADC 对象 (None = INPUT 槽或填充槽, 值不经 process_sample);
          inp_idx = INPUT 在哪个槽 (0=本帧无 INPUT, 1=v1, 2=v2)."""
        by_ch = {}
        for adc in adcs:
            by_ch.setdefault(adc.ch, []).append(adc)
        frames = []
        for ch, ch_adcs in by_ch.items():
            need_inp = bool(self._input_callbacks[ch])
            i, n = 0, len(ch_adcs)
            while i + 1 < n:
                frames.append((ch,
                               REG_PIN_F0_BASE + ch_adcs[i].pin_num,
                               REG_PIN_F0_BASE + ch_adcs[i + 1].pin_num,
                               ch_adcs[i], ch_adcs[i + 1], 0))
                i += 2
            if i < n:
                # 落单 F0 与 INPUT 配对 (有回调=捎带; 无回调=填充)
                frames.append((ch,
                               REG_PIN_F0_BASE + ch_adcs[i].pin_num,
                               REG_INPUT,
                               ch_adcs[i], None, 2))
            elif need_inp:
                # 全配对完但通道有输入回调: INPUT 独占一帧 (v1), reg2 重复读 F0[0] 填充
                frames.append((ch,
                               REG_INPUT,
                               REG_PIN_F0_BASE + ch_adcs[0].pin_num,
                               None, None, 1))
        return frames

    def _adc_poll_event(self, eventtime):
        # 批量双读: 一次 spi_transfer 打包所有到期通道 -- 同通道多 ADC 的 F0 两两配对
        # 一帧 (帧数 ~减半), 有输入回调的通道恰带一帧 INPUT 捎带.
        # 错位帧退化单事务双读重读整帧 (read_dual_register). 打包方案见 _pack_dual_frames.
        # 采样时间用 print_time (非 reactor monotonic): 加热器 set_pwm 的
        # verify_mainthread_time 检查和 pwm_time 调度 (print_time_to_clock) 都在
        # print_time 域. 传 monotonic 会让 read_time > verify 强制 value=0 不加热,
        # 且 print_time_to_clock(pwm_time) 时钟错位. (output_pin 不经此路故不受影响)
        sample_time = self._mcu.estimated_print_time(eventtime)
        reboot_status = 0  # 任一通道 STATUS 都带全局 reboot 位, 取最后一次成功的用于检测
        # 分组轮询: 每通道独立周期 (adc._poll_period, 见 _tighten_adc_poll_period),
        # 本周期只批量读到期通道 (_next_due <= eventtime) -- analog 按钮类 50ms 与
        # 温度传感器类 adc_poll_period 互不拖累 (原先共享周期被单一快消费者整体加速).
        # update_timer NOW 重排可能无通道到期 (adcs 空), 跳过批量读只重排下次唤醒.
        adcs = [adc for adc in self._adc_channels if adc._next_due <= eventtime]
        if adcs:
            # 双读打包: 同通道多 ADC 的 F0 两两配对一帧, 有输入回调的通道恰带一帧
            # INPUT 捎带 (见 _pack_dual_frames 配对方案与跳过规则依赖说明).
            frames = self._pack_dual_frames(adcs)
            try:
                results = self._read_batch_dual(
                    [(ch, r1, r2) for ch, r1, r2, _a1, _a2, _ii in frames])
            except Exception as e:
                logging.warning("spi_stc_io '%s' batch dual read ADC failed: %s",
                                self._name, e)
                results = [((0, 0), 0, True)] * len(frames)  # 全标错位 -> 逐帧退化重读
            # 帧结果展开: 每 ADC (raw, status, fault) + 每通道 INPUT (inp, ok)
            adc_raw = {}   # adc -> [raw, status, fault]
            ch_input = {}  # ch -> [inp, ok]
            for frame, ((v1, v2), status, mis) in zip(frames, results):
                ch, r1, r2, a1, a2, inp_idx = frame
                if mis:
                    # 错位退化: 单事务双读重读整帧 (read_dual_register 内含 8 次重试)
                    try:
                        v1, v2, status = self.read_dual_register(ch, r1, r2)
                    except Exception as e:
                        logging.warning(
                            "spi_stc_io '%s' read CH%d dual (0x%02X,0x%02X) "
                            "failed: %s", self._name, ch, r1, r2, e)
                        # 读失败也是故障: 帧上所有 ADC 计入范围检查故障计数
                        for a in (a1, a2):
                            if a is not None:
                                a.process_read_fault(sample_time)
                                adc_raw[a] = [0, status, True]
                        self._link_target_guard(eventtime)
                        if inp_idx:
                            ch_input[ch] = [0, False]
                        continue
                if a1 is not None:
                    adc_raw[a1] = [v1, status, False]
                if a2 is not None:
                    adc_raw[a2] = [v2, status, False]
                if inp_idx == 1:
                    ch_input[ch] = [v1, True]
                elif inp_idx == 2:
                    ch_input[ch] = [v2, True]
            # 捎带 INPUT 消费: 变更检测+回调 (_process_input_read 幂等, 见其文档).
            # 失联时固件保留 INPUT 影子末次值 (V1.10.0 / 固件 V1.8.0; 此前清 0, 按钮会
            # 如实收到"释放"), 故断链不会产生输入边沿; 数据是否可信看 STATUS. 与
            # _input_poll_event 语义一致.
            for ch, (inp, inp_ok) in ch_input.items():
                if inp_ok and self._input_callbacks[ch]:
                    self._process_input_read(ch, inp, eventtime)
            for adc in adcs:
              raw, status, fault = adc_raw.get(adc, [0, 0, True])
              try:
                if fault:
                    # 帧重读失败: 本轮无有效采样 (若做加热器监测, 故障计数已在展开时计入)
                    continue
                reboot_status = status
                if status & STATUS_LINK_LOST:
                    # 小板失联 (STATUS_LINK_LOST): master on_rsp_timeout 已将 adc_val 影子清 0.
                    # 用户要求: 小板断连 + ADC=0 -> 显示 -200. process_openwire 宽限期
                    # (ADC_ABNORMAL_DELAY 40s) 内沿用末次真实温度, 持续断链超时才喂 -200 (1.0),
                    # 复位故障计数, 保持传感器新鲜. 加热棒由从机 heater_safety_off 关断. 恢复后
                    # ADC 回真实值自动续采. 实机配了 verify_heater: -200 会触发
                    # "not heating at expected rate" 关机, 宽限期须盖住换头重试链
                    # .
                    self._note_link_lost(adc.ch)
                    # 兜底: link_lost 持续超时 -> host 主动重推配置触发 master 发 IO_SYNC 短帧恢复
                    # (绕过 master 可能仍发 FT_POLL 长帧死锁: 小板复位 adc_en=0 致 FT_POLL 长度不匹配).
                    _reactor = self._mcu.get_printer().get_reactor()
                    _now = _reactor.monotonic()
                    _lost_t = self._link_lost_time.get(adc.ch)
                    if _lost_t is None:
                        self._link_lost_time[adc.ch] = _now
                        _lost_t = _now
                    if (_now - _lost_t > LINK_LOST_REPUSH_TIMEOUT
                            and _now >= self._link_lost_repush_next):
                        self._link_lost_repush_next = _now + LINK_LOST_REPUSH_COOLDOWN
                        logging.warning(
                            "spi_stc_io '%s': CH%d link_lost 持续 %.1fs, "
                            "host 主动写 ADC_EN 触发 ADC_CFG 短帧恢复 link",
                            self._name, adc.ch, _now - _lost_t)
                        try:
                            # 轻量: 只写该通道 ADC_EN 触发 DIRTY_ADC_EN -> 发 ADC_CFG
                            # (固定 4 字节短帧, 绕过 FT_POLL 长帧死锁). 不调 _push_all_registers
                            # 写全部 reg_dict, 避免大量 SPI 写事务抬高 MCU 占用率.
                            self.send_register_now((adc.ch, REG_ADC_EN))
                        except Exception:
                            logging.exception(
                                "spi_stc_io '%s' link_lost 重推失败", self._name)
                    adc.process_openwire(sample_time)
                    self._link_target_guard(eventtime)
                    continue
                self._link_lost_time.pop(adc.ch, None)  # 恢复: 清失联计时
                adc.process_sample(sample_time, raw & 0x0FFF)
              except Exception:
                # callback (heater.temperature_callback -> PID -> set_pwm) 抛异常不能逃出本函数:
                # 否则尾部 return (重新调度 timer) 不执行, _adc_poll_event 永久停止 -> 温度不再
                # 更新 ("断开再连接温度不恢复" 的根因之一). 捕获并完整记录 traceback, 保 timer 续跑.
                logging.exception(
                    "spi_stc_io '%s' ADC CH%d PIN%d process error (callback?)",
                    self._name, adc.ch, adc.pin_num)
        try:
            self._check_reboot(reboot_status)
        except Exception:
            # _check_reboot (STATUS_REBOOTED 时 _clear_boot_flag/_push_all_registers) 异常不能
            # 断 _adc_poll timer, 否则温度永久停更新 ("设置目标才更新" 的根因之一). 捕获记录, 保 timer 续跑.
            logging.exception("spi_stc_io '%s' _adc_poll _check_reboot error",
                             self._name)
        # 到期时间推进 (刚读过的通道), 下次唤醒 = 全部通道最近到期时刻.
        # 快通道 (50ms) 每次都醒, 慢通道 (adc_poll_period) 到期才进批量帧;
        # 从 eventtime (而非 next_due) 起算, 周期不因调度延迟累积漂移.
        for adc in adcs:
            adc._next_due = eventtime + adc._poll_period
        return min(adc._next_due for adc in self._adc_channels)

    def _note_link_lost(self, ch):
        bit = 1 << ch
        if not (self._link_lost_logged & bit):
            logging.warning(
                "spi_stc_io '%s': P%d STC8H 小板失联 (单总线无响应)",
                self._name, ch)
            self._link_lost_logged |= bit

    def _note_link_status(self, ch, status):
        """把一次成功读到的 STATUS_LINK_LOST 位镜像进 _link_state_mask (get_status/
        STC_IO_WAIT_LINK 消费). 只在帧非错位时调用 (错位帧 STATUS 是垃圾).
        断->通沿交给既有 _note_link_lost 的对偶: 这里只做状态, 不做日志 (日志由
        各轮询事件按需打). 挂起的通道固件报断链, 镜像如实反映."""
        bit = 1 << ch
        if status & STATUS_LINK_LOST:
            self._link_state_mask |= bit
            self._note_link_lost(ch)
        else:
            self._link_state_mask &= ~bit

    def get_link_lost(self, ch):
        """通道 ch 当前是否断链 (上次成功读到的 STATUS_LINK_LOST 镜像).
        从未读过/刚换接未轮询到 = 保守报断链. 换头插件判定换接成功的依据:
        SET_ACTIVE + 恢复公共通道后, 本位在 1~2 个轮询周期 (adc_poll_period)
        内变为 0 即小板已在位并完成重同步."""
        return bool(self._link_state_mask & (1 << ch))

    # ---- 非阻塞链路探测  ----

    def start_link_probe(self, ch):
        """让固件开始轮询逻辑通道 ch 对应的物理线, 供随后 probe_link 读取.
        典型用法: 在恢复某通道轮询 / 清除通道映射的同一时刻调用 (与走位运动
        并行), 到真正需要结果时再 probe_link, 不必像 STC_IO_WAIT_LINK 那样
        固定静置等待. 通道从未使用 (固件从未轮询) 时直发 DIR poke 启用轮询
        (同 STC_IO_WAIT_LINK 的首次处理). 须在该通道未挂起时调用."""
        phys = self._phys_ch(ch)
        reactor = self._mcu.get_printer().get_reactor()
        poke = ch not in self._used_channels and phys != LOCAL_CH
        if poke:
            self.poke_dir_enable_polling(ch)
        # 探活稳定所需时间: 恢复中的在位小板可能短暂报失联, 须等探活窗口过去
        # 再读 (WAIT_LINK_SETTLE); 首次启用的通道另加 poke 后的首轮轮询时间.
        self._probe_since[ch] = (reactor.monotonic(),
                                 WAIT_LINK_SETTLE
                                 + (WAIT_LINK_POKE_SETTLE if poke else 0.))
        return self._probe_since[ch][0]

    def probe_link(self, ch, wait=True):
        """读取通道 ch 的链路状态, 返回 True=断链 / False=链接.
        先前调用过 start_link_probe 时: 距其时刻不足探活稳定时间才补等, 已够则
        立即读 (走位期间探活早已完成, 不再固定静置); 没调用过则按当前时刻起算.
        随后强制直读, 连续 LINK_CONFIRM_READS 次结果一致才返回 (单次读可能撞上
        探活/瞬态); 1 秒内仍不一致则返回最后一次读到的状态. wait=False 时不等待,
        只直读一次. 挂起中的通道无法判定, 直接报错 (同 STC_IO_WAIT_LINK)."""
        gcode = self._printer.lookup_object("gcode")
        phys = self._phys_ch(ch)
        if self._suspend_mask & (1 << phys):
            raise gcode.error(
                "spi_stc_io '%s': P%d (物理 P%d) 处于挂起中, 固件不收发该 UART "
                "线, 链路状态无法判定" % (self._name, ch, phys))
        reactor = self._mcu.get_printer().get_reactor()
        if wait:
            since, needed = self._probe_since.get(ch, (None, 0.))
            if since is not None:
                remaining = needed - (reactor.monotonic() - since)
                if remaining > 0.:
                    reactor.pause(reactor.monotonic() + remaining)
        # read_register_with_status 已把 STATUS_LINK_LOST 位记入链路镜像 (同
        # STC_IO_WAIT_LINK 的直读); 这里只负责补等与连续确认.
        def read_once():
            try:
                _value, status = self.read_register_with_status((ch, REG_INPUT))
            except Exception:
                logging.warning("spi_stc_io '%s': probe_link P%d 直读失败",
                                self._name, ch)
                return False
            if status & STATUS_REBOOTED:
                # 主控刚重启: 全通道 link_lost=0 是假"链接", 走标准重启处理
                # (清标志 + 重推配置 + 镜像保守全断), 本次读数作废
                self._check_reboot(status)
                return False
            return True

        if not read_once():
            self._probe_since.pop(ch, None)
            return self.get_link_lost(ch)
        if not wait:
            self._probe_since.pop(ch, None)
            return self.get_link_lost(ch)
        lost = self.get_link_lost(ch)
        confirmed = 1
        deadline = reactor.monotonic() + 1.0
        while confirmed < LINK_CONFIRM_READS and reactor.monotonic() < deadline:
            reactor.pause(reactor.monotonic() + 0.05)
            if not read_once():
                continue
            if self.get_link_lost(ch) == lost:
                confirmed += 1
            else:
                confirmed = 1
                lost = self.get_link_lost(ch)
        self._probe_since.pop(ch, None)
        return lost

    def _clear_boot_flag(self):
        """写 0 清固件 boot_sync_flag (REG_DIAG_BOOT_FLAG, 通道无关全局诊断寄存器).
        直接 spi_send, 不经 send_register 以免把握手标志塞进 reg_dict 配置缓存."""
        data = [LOCAL_CH & 0xFF, REG_DIAG_BOOT_FLAG & 0x7F, 0x00, 0x00]
        self._note_api(LOCAL_CH, writes=1)
        self._spi.spi_send(data)

    def _check_reboot(self, status):
        """检查 STATUS bit1 (STATUS_REBOOTED): STC32G 刚重启则先清零固件标志, 再重推全量配置.
        重启位由固件搭每帧 STATUS 捎带, 由各定期读 (心跳/输入轮询/ADC轮询) 各调用一次, 零额外读.
        冷却防多定时器相邻触发重复重推; 推送期间再次重启由冷却到期后下次轮询自愈捕获 (最坏延迟一个冷却期)."""
        if not (status & STATUS_REBOOTED):
            return
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_reboot_push < REBOOT_REPUSH_COOLDOWN:
            return
        self._last_reboot_push = now
        logging.warning(
            "spi_stc_io '%s': STC32G 重启检测 (STATUS_REBOOTED), 重推全量配置", self._name)
        # 先清后推: 推送期间若再次重启, 新启动重置 boot_sync_flag, 冷却到期后下次轮询仍能捕获 -> 自愈.
        # 反之先推后清, 重启落在推送与清零之间会漏检.
        self._clear_boot_flag()
        self._push_all_registers()
        # 固件重启后 ch_suspend 清零: 补发挂起掩码 (空槽静默/换接窗口静默恢复原状)
        if self._suspend_mask:
            self._send_suspend_mask()
        # 固件重启后路由表回到恒等: 补发路由 (全量配置已推入各逻辑通道的影子,
        # 固件应用换线时保守标失联并从影子全量重同步到新线上的小板)
        for ch, line in sorted(self._ch_route.items()):
            self._send_route(ch, line)
        # 固件重启后各通道 enabled 全清 (公共线 poke 亦失效), 置位让看门狗
        # 下轮重新 poke (未使能通道直读 STATUS 不可靠, 见 _wd_poke_common)
        self._wd_poked = False
        self._link_lost_logged = 0  # 复位失联日志限频, 允许重启后重新记录
        # 重启后各通道链路状态未知: 保守全断, 待轮询刷新
        self._link_state_mask = 0x07FE
        # STC_IO_STATS 丢包数据由固件侧自动清零 (主机无需动作): 主控重启时固件自身
        # 计数 (ch_tx_total/ch_rx_loss) 随 channels_init 清零, 小板的 tx_err_count 由
        # 固件重启后对每通道首发的 FT_STATS_CLEAR 帧清零 (最高优先级 + ACK 重发保障).

    def _touch_heartbeat(self):
        """有事不发: 任何 SPI 事务 (读/写) 调本方法把心跳定时器延后到 HEARTBEAT_PERIOD 之后.
        活动期心跳被持续推后, 仅当 HEARTBEAT_PERIOD 内无任何 SPI 事务才 fire 一次保活读.
        心跳自身的保活读也经 spi_xfer -> 本方法, 但 reactor 用 callback 返回值覆盖 waketime
        (reactor.py _check_timers: t.waketime = callback(eventtime)), 故延后值被 return
        eventtime + HEARTBEAT_PERIOD 覆盖, 不会自延后导致永不 fire. handle_connect 前 timer 为 None."""
        if self._heartbeat_timer is not None:
            reactor = self._printer.get_reactor()
            reactor.update_timer(self._heartbeat_timer,
                                 reactor.monotonic() + HEARTBEAT_PERIOD)

    def _heartbeat_event(self, eventtime):
        """空闲保活: 仅当 HEARTBEAT_PERIOD(1s) 内无任何 SPI 事务时才 fire. 读 P0 自检口 INPUT
        刷新 master 的 last_spi_us (防 spi_watchdog 2s 误清 out_data), 并查 STATUS_REBOOTED 检测
        STC32G 重启 -> 先清零再重推全量配置. 重启位由固件搭每帧 STATUS 捎带 (零额外读).
        有事不发: 读/写都经 _touch_heartbeat 把本定时器延后; 返回值覆盖自读的延后, 空闲每 1s 补一次.
        HEARTBEAT_PERIOD(1s) < SPI_WATCHDOG_US(2s), 只要 Klipper 活着 master 就不误关."""
        try:
            _value, status = self.read_register_with_status((LOCAL_CH, REG_INPUT))
        except Exception:
            return eventtime + HEARTBEAT_PERIOD
        self._check_reboot(status)
        return eventtime + HEARTBEAT_PERIOD

    def _state_repush_event(self, eventtime):
        """周期状态重推: 幂等重推全部已用通道寄存器 (同值, 任意丢失写
        2s~interval 内自愈). 跳过断链 (_link_state_mask) / 挂起 (_suspend_mask)
        通道 -- 失联线每轮写都让主控等 ACK 超时, 白占调度; 恢复重推由 link_lost
        兜底路径全量负责. timer 永不死: 异常只记录下轮再试."""
        try:
            self._push_all_registers(
                skip_mask=self._link_state_mask | self._suspend_mask)
        except Exception:
            logging.exception("spi_stc_io '%s': 周期状态重推异常",
                             self._name)
        return eventtime + self._repush_interval

    def _note_api(self, ch, reads=0, writes=0):
        """累计每通道 SPI 请求帧数 (STC_IO_API_STATS): 各读写路径统一打点.
        读按 spi_xfer 实际尝试次数计 (错位重试也是真实请求), 写按下发帧数计
        (批量拼帧逐帧计数, 不按事务数)."""
        st = self._api_stats[ch]
        st[0] += reads
        st[1] += writes

    # ---- 引脚工厂 ----

    def setup_pin(self, pin_type, pin_params):
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        self._used_channels.add(ch)  # 配置了引脚的通道才算已使用 (见 _used_channels)
        if pin_type == 'digital_out':
            return SPIStcIO_digital_out(self, pin_params, ch, pin_num)
        elif pin_type == 'digital_in':
            return SPIStcIO_digital_in(self, pin_params, ch, pin_num)
        elif pin_type == 'pwm':
            # 引脚 12-15 无 F0/F1 数据槽位, 必须拦: F0_BASE+12=0x13=F1_BASE,
            # 不拦会与 pin0 的 F1 槽位 (duty) 混叠写坏.
            if pin_num >= PINS_PER_CHANNEL:
                raise pins.error(
                    "Pin %s: 引脚 %d-%d 无数据槽位, 仅前 %d 脚 (0-%d) 支持 PWM, "
                    "后 4 脚为纯 IO (digital_out/digital_in)"
                    % (pin_params['pin'], PINS_PER_CHANNEL,
                       IO_PER_CHANNEL - 1, PINS_PER_CHANNEL,
                       PINS_PER_CHANNEL - 1))
            # 不校验引脚能力: 主机可任意配置任意引脚为 PWM (含原 LED/WS2812 槽),
            # 小板能否实际执行由用户/硬件负责. 本地 P0 走本地软件 PWM.
            return SPIStcIO_pwm(self, pin_params, ch, pin_num)
        elif pin_type == 'adc':
            # 引脚 12-15 无 F0 槽位存 ADC_VAL, 同上必须拦 (与 PWM 槽位混叠).
            if pin_num >= PINS_PER_CHANNEL:
                raise pins.error(
                    "Pin %s: 引脚 %d-%d 无数据槽位, 仅前 %d 脚 (0-%d) 支持 ADC, "
                    "后 4 脚为纯 IO (digital_out/digital_in)"
                    % (pin_params['pin'], PINS_PER_CHANNEL,
                       IO_PER_CHANNEL - 1, PINS_PER_CHANNEL,
                       PINS_PER_CHANNEL - 1))
            # 不校验远端引脚能力: 主机可任意配置远端引脚为 ADC.
            # 仅本地 P0 节点拒绝 (F0/F1 用于本地软件 PWM, 无 ADC 硬件通道).
            if ch == LOCAL_CH:
                raise pins.error(
                    "Pin %s: 本地 P0 节点无 ADC (F0/F1 用于软件 PWM), "
                    "ADC 仅远端 STC8H 小板可用" % pin_params['pin'])
            return SPIStcIO_adc(self, pin_params, ch, pin_num)
        raise pins.error("Pin %s does not support type %s"
                         % (pin_params['pin'], pin_type))

    def get_mcu(self):
        return self._mcu

    # ---- 寄存器缓存操作 (键为 (ch, reg_type)) ----
    # 这些方法只改缓存, 不发 SPI. 返回 True 表示缓存值发生了变化,
    # 调用方可据此决定是否需要 send_register (避免发未变化的整端口写).

    def clear_bits_in_register(self, key, bitmask):
        old = self.reg_dict.get(key, 0)
        new = old & (~bitmask & 0xFFFF)
        self.reg_dict[key] = new
        return new != old

    def set_bits_in_register(self, key, bitmask):
        old = self.reg_dict.get(key, 0)
        new = (old | bitmask) & 0xFFFF
        self.reg_dict[key] = new
        return new != old

    def set_register(self, key, value):
        value &= 0xFFFF
        old = self.reg_dict.get(key)
        self.reg_dict[key] = value
        return old != value

    # ---- 载波位翻转  ----

    def _flip_carrier(self, key):
        """同值重发前翻转通道载波位, 返回翻转后的 DATA 值 (无可用位返回 None).
        写无回执 + 主控转发侧 changed 抑制 -> 同值帧 (影子未变的补发) 到不了小板,
        末次 OFF 帧丢失即永久恒 ON (2026-11-18 (66).log T4 三次热失控定因). 载波位
        取 DIR=1 (输入) 的最高 DATA 位: 输入脚 DATA 锁存值不驱动引脚, 翻转无硬件
        副作用, 但让每帧与主控影子不同, 迫使整个 DATA (含加热位) 被按变化转发.
        全 16 位都配成输出 (无输入位可借) 时返回 None, 调用方跳过翻转只同值重发."""
        ch, reg_type = key
        if reg_type != REG_DATA or key not in self.reg_dict:
            return None
        dirmask = self.reg_dict.get((ch, REG_DIR), 0xFFFF)
        if not dirmask:
            if ch not in self._carrier_warned:
                self._carrier_warned.add(ch)
                logging.warning(
                    "spi_stc_io '%s': 通道 P%d 全 16 位均为输出, 无输入位可用作"
                    "载波位, 同值补发无法穿透 changed 抑制 (建议留至少一个"
                    "未用引脚为默认输入)", self._name, ch)
            return None
        self.reg_dict[key] ^= 1 << (dirmask.bit_length() - 1)
        return self.reg_dict[key]

    # ---- SPI 通信 ----

    def send_register(self, key, print_time):
        """写寄存器: [CH, REG_TYPE & 0x7F, DATA_H, DATA_L]"""
        ch, reg_type = key
        if _is_readonly(ch, reg_type, self.reg_dict.get((ch, REG_ADC_EN), 0)):
            return  # 只读寄存器不下发 (ADC 模式脚的 F0/F1=ADC_VAL/调试)
        if key not in self.reg_dict:
            return  # 未配置的寄存器 (如未用的 PWM_DUTY) 不下发
        self._used_channels.add(ch)  # 写过即已使用 (重推/统计口径, 见 _used_channels)
        value = self.reg_dict[key]
        data = [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
                reg_type & 0x7F,
                (value >> 8) & 0xFF,
                value & 0xFF]
        self._touch_heartbeat()
        self._note_api(ch, writes=1)
        clock = self._mcu.print_time_to_clock(print_time)
        self._spi.spi_send(data, minclock=self._last_clock, reqclock=clock)
        self._last_clock = clock

    def send_register_now(self, key):
        reactor = self._printer.get_reactor()
        print_time = self._mcu.estimated_print_time(reactor.monotonic())
        self.send_register(key, print_time)

    # ---- 运行期写延迟合并 (set_digital/set_pwm 热路径用) ----

    def _defer_write(self, key, print_time):
        """登记延迟写. 优化: 无待 flush 项 (IDLE) 时第一个写立即走 send_register 即时发
        (单引脚稀疏场景零延迟), 并 arm WRITE_COALESCE_DELAY (1ms) 窗口收集同伴; 窗口内
        后续写进 _pending_writes 合并 flush. 即"第1个即时, 2~N 合并": 单引脚不付延迟代价,
        批量场景仅多 1 个事务 (第1个), N 大时合并率近满. 同 key 连写: 第1次即时发旧值,
        后续取最新值合并 flush (罕见, 多发一次旧值不算错). 替代 send_register 的即时单帧.
        只走 16-bit 路径 (DATA / F1 duty); 32-bit (period+duty/RGB) 仍即时 (见 send_register_32)."""
        if not self._defer_armed:
            # IDLE: 第一个写立即发 (单引脚零延迟), arm 窗口收后续同伴
            self._defer_armed = True
            reactor = self._printer.get_reactor()
            if self._defer_timer is None:
                self._defer_timer = reactor.register_timer(
                    self._defer_flush_event, reactor.NEVER)
            reactor.update_timer(self._defer_timer,
                                 reactor.monotonic() + WRITE_COALESCE_DELAY)
            self.send_register(key, print_time)
        else:
            # ARMED: 窗口内后续写, 进 pending 等批量合并
            self._pending_writes[key] = print_time

    def _defer_flush_event(self, eventtime):
        self._flush_deferred_writes()
        return self._printer.get_reactor().NEVER

    def _flush_deferred_writes(self):
        """把 _pending_writes 全部 key 按 reg_dict 最新值批量下发 (复用 _push_all_registers
        切片逻辑, 但只发 pending key). reqclock 取 max(pending print_time): IO 引脚软调度,
        取最大保证不早于任一请求; lookahead 的未来 print_time 由 MCU reqclock 原样尊重,
        过去的视作 ASAP. flush 读最新 reg_dict, 故中途有即时写插队也不发陈旧值 (可能重发同值)."""
        self._defer_armed = False
        if not self._pending_writes:
            return
        pending = self._pending_writes
        self._pending_writes = {}
        print_time = max(pending.values())
        clock = self._mcu.print_time_to_clock(print_time)
        buf = []
        for key in pending:
            ch, reg_type = key
            if _is_readonly(ch, reg_type, self.reg_dict.get((ch, REG_ADC_EN), 0)):
                continue
            if key not in self.reg_dict:
                continue
            value = self.reg_dict[key]
            # CH 字节 = 逻辑通道号. V1.10.0 重构时此处漏改 (仍用 _phys_ch): 工具在
            # 工具头上时其通道已路由到公共线, 合并帧却按公共线号发出, 落进公共线
            # 自身的寄存器块 -- 该工具的 DATA 开关命令丢失. 1ms 合并窗内的写才会
            # 走到这里 (多个热端的调制 tick 相邻触发时常见), 该工具的 DATA 开关命令
            # 因此丢失: 丢失关沿时加热棒多开到下一次周期重推 (<= state_repush_interval),
            # 实际输出偏离 PID 要求 (温度冲高/回落).
            buf += [ch & 0xFF, reg_type & 0x7F,
                    (value >> 8) & 0xFF, value & 0xFF]
            self._note_api(ch, writes=1)  # 按帧计数 (buf 只在非空时整体下发, 帧必发)
        if buf:
            step = SPI_WRITE_BATCH_REGS * 4   # 每批 6 帧×4B = 24B
            self._touch_heartbeat()
            for i in range(0, len(buf), step):
                self._spi.spi_send(buf[i:i + step],
                                   minclock=self._last_clock, reqclock=clock)
            self._last_clock = clock

    def _cancel_deferred(self):
        """取消待 flush (恢复/重推路径已即时发完全量, pending 作废)."""
        if self._defer_timer is not None and self._defer_armed:
            self._printer.get_reactor().update_timer(self._defer_timer,
                                                     self._printer.get_reactor().NEVER)
        self._defer_armed = False
        self._pending_writes.clear()

    def _flush_deferred_now(self):
        """klippy:shutdown 回调: 同步 flush 一次待发写, 保留"最后命令值已下发"语义.
        加热器关断由固件 spi_watchdog (2s 无 SPI 清 DATA) 兜底."""
        self._flush_deferred_writes()
        # 停周期状态重推 -- klippy 停机后 reactor 仍跑 (进程退出前), 重推会
        # 持续写 DATA 喂活 master spi_watchdog, 阻其 2s 安全清零 (同引脚 _handle_shutdown)
        if self._repush_timer is not None:
            reactor = self._printer.get_reactor()
            reactor.update_timer(self._repush_timer, reactor.NEVER)

    def read_register(self, key):
        """读寄存器: 返回 16-bit 数据 (忽略 STATUS)"""
        value, _ = self.read_register_with_status(key)
        return value

    def _decode_read_response(self, response):
        status = response[2]
        value = (response[3] << 8) | response[4]
        return value, status

    def _spi_misaligned(self, ch, response, status):
        """检测 SPI 读是否错位 (SS 毛刺/相位错位导致字节流移位).
        合法通道 (0..NUM_CHANNELS-1) 读到 STATUS_SPI_ERROR 不可能: 固件仅在
        CH>=NUM_CHANNELS 时置 bit7, 而主机只发 0..NUM_CHANNELS-1.
        filler (resp[5]) 固件 phase 4 硬编码 SPDAT=0x00, 非0 => 字节流错位.
        二者任一异常 => 该次读不可信, 应重读."""
        if (status & STATUS_SPI_ERROR) and ch < NUM_CHANNELS:
            return True
        # filler (resp[5]) 固件硬编码 0x00, 非 0 => 字节流错位
        if len(response) >= 6 and response[5] != 0x00:
            return True
        return False

    def spi_xfer(self, data):
        """spi_transfer 的串行化包装 (所有 SPI 读的唯一入口)。

        持 _spi_mutex 后再调底层 _spi.spi_transfer。因 spi_transfer 内部
        completion.wait会让出 reactor, 此期间心跳/输入轮询/ADC 轮询/其他命令的
        spi_xfer 会在 acquire排队等待, 而非并发覆盖 oid 的响应回调槽。
        见 _ReactorMutex 文档。"""
        self._touch_heartbeat()
        self._spi_mutex.acquire()
        try:
            return self._spi.spi_transfer(data)
        finally:
            self._spi_mutex.release()

    def _read_with_retry(self, ch, reg_type, count=6):
        """spi_transfer 读 count 字节, 检测错位自动重读.
        返回 (value, status, response, retries). retries>0 表示发生了错位重读."""
        req = [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
               reg_type | CMD_READ_BIT] + [0x00] * (count - 2)
        response = bytearray()
        value = 0
        status = 0
        retries = 0
        for _ in range(SPI_READ_RETRIES):
            params = self.spi_xfer(req)
            self._note_api(ch, reads=1)  # 含错位重试 (每次尝试都是真实请求)
            response = bytearray(params['response'])
            value, status = self._decode_read_response(response)
            if not self._spi_misaligned(ch, response, status):
                self._note_link_status(ch, status)  # 链路状态镜像刷新
                return value, status, response, retries
            retries += 1
        # 重试耗尽仍错位: 限频告警 (5s 一次), 提示查 SS 线
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_misalign_log > 5.0:
            self._last_misalign_log = now
            logging.warning(
                "spi_stc_io '%s': SPI 读持续错位 (CH%d reg=0x%02X, %d 次重读仍异常) "
                "- 查 SS(P1.2) 线噪声/上拉/接线",
                self._name, ch, reg_type, SPI_READ_RETRIES)
        return value, status, response, retries

    def _read_batch_16(self, keys):
        """批量 16-bit 读: 按 SPI_READ_BATCH_REGS 切片, 每片一次 spi_transfer 读多个寄存器
        (零固件改动).

        从机 SPI phase 状态机每帧 (6 字节) 处理完回 phase 0, 按帧自适应 16/32-bit,
        故主机把多个完整 16-bit 读帧 [ch, reg|READ, 0,0,0,0] 拼进一次 spi_transfer,
        从机逐帧循环处理, 响应亦按 6 字节切片. N 个寄存器 -> ceil(N/4) 次事务 (替代 N 次
        read_register_with_status), 省每事务固定开销 (Klipper 命令调度+MCU 往返+CS 翻转).
        必须切片: Klipper 单命令 data ≤ 56B (MESSAGE_MAX=64), 10+ 帧 (6B/帧) 超限致读超时退化.

        keys: [(ch, reg_type), ...]
        返回 [(value, status, misaligned), ...], 顺序与 keys 一致.
        misaligned=True 的帧交由调用方退化单帧重读 (read_register_with_status),
        保持本方法纯粹, 且退化只针对真正错位的帧不拖累整批.
        每帧独立走 _decode_read_response/_spi_misaligned 检测错位."""
        if not keys:
            return []
        out = []
        step = SPI_READ_BATCH_REGS   # 每批 4 帧×6B = 24B (≤56B data 上限)
        for i in range(0, len(keys), step):
            chunk_keys = keys[i:i + step]
            buf = []
            for ch, reg_type in chunk_keys:
                buf += [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
                        reg_type | CMD_READ_BIT, 0, 0, 0, 0]
            params = self.spi_xfer(buf)
            for ch, _reg in chunk_keys:
                self._note_api(ch, reads=1)  # 批量按帧逐通道计数
            resp = bytearray(params['response'])
            for j, key in enumerate(chunk_keys):
                off = j * 6
                # 防御: spi_transfer 等长全双工, 响应应 == 6N; 不足 (异常) 标错位退化
                if off + 6 > len(resp):
                    out.append((0, STATUS_SPI_ERROR, True))
                    continue
                piece = resp[off:off + 6]
                value, status = self._decode_read_response(piece)
                mis = self._spi_misaligned(key[0], piece, status)
                if not mis:
                    self._note_link_status(key[0], status)  # 链路状态镜像刷新
                out.append((value, status, mis))
        return out

    def _decode_dual_response(self, response):
        """双 16-bit 读应答解码: resp[2]=STATUS, resp[3..4]=V1, resp[5..6]=V2."""
        status = response[2]
        v1 = (response[3] << 8) | response[4]
        v2 = (response[5] << 8) | response[6]
        return v1, v2, status

    def _spi_misaligned_dual(self, ch, response, status):
        """双 16-bit 读错位检测: 无 filler 字节, 改用 resp[1] (固件入口硬编码 SPDAT=0x00).
        16-bit 在 resp[5]、32-bit 在 resp[7], 双读 resp[5]=V2H 可为任意值不能复用."""
        if (status & STATUS_SPI_ERROR) and ch < NUM_CHANNELS:
            return True
        # resp[1] 固件硬编码 0x00 (ISR 入口 SPDAT=0x00), 非 0 => 字节流错位
        if len(response) >= 2 and response[1] != 0x00:
            return True
        return False

    def _read_batch_dual(self, keys):
        """批量双 16-bit 读: 一次 spi_transfer 每帧读两个 16-bit 寄存器.

        帧 (7B): [ch, reg1|READ, reg2, 0,0,0] -> [x, 0x00, STATUS, V1H, V1L, V2H, V2L]
        byte2=reg2 非 0 即双读 (16-bit 读里该字节恒为 0; 见
        SPI_DUAL_READ_BATCH_REGS 注释). 用途: ADC 轮询捎带 REG_INPUT, 一次事务回
        ADC 值 + INPUT, 省独立的 INPUT 批量读. reg2 仅影子表寄存器有效
        (< REG_TABLE_SIZE), 表外/诊断 reg 固件返 0.

        keys: [(ch, reg1, reg2), ...]
        返回 [((v1, v2), status, misaligned), ...], 顺序与 keys 一致.
        misaligned=True 的帧交由调用方退化 _read_dual_with_retry 单事务重读."""
        if not keys:
            return []
        out = []
        step = SPI_DUAL_READ_BATCH_REGS  # 每批 4 帧×7B = 28B (≤56B data 上限)
        for i in range(0, len(keys), step):
            chunk_keys = keys[i:i + step]
            buf = []
            for ch, reg1, reg2 in chunk_keys:
                buf += [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
                        reg1 | CMD_READ_BIT, reg2, 0, 0, 0, 0]
            params = self.spi_xfer(buf)
            for ch, _r1, _r2 in chunk_keys:
                self._note_api(ch, reads=1)  # 批量按帧逐通道计数
            resp = bytearray(params['response'])
            for j, key in enumerate(chunk_keys):
                off = j * 7
                # 防御: spi_transfer 等长全双工, 响应应 == 7N; 不足 (异常) 标错位退化
                if off + 7 > len(resp):
                    out.append(((0, 0), STATUS_SPI_ERROR, True))
                    continue
                piece = resp[off:off + 7]
                v1, v2, status = self._decode_dual_response(piece)
                mis = self._spi_misaligned_dual(key[0], piece, status)
                if not mis:
                    self._note_link_status(key[0], status)  # 链路状态镜像刷新
                out.append(((v1, v2), status, mis))
        return out

    def read_register_with_status(self, key):
        """读寄存器: [CH, REG_TYPE|0x80, 0,0,0,0] -> [dummy,dummy,STATUS,DATA_H,DATA_L,x]
        自动检测 SPI 事务错位 (合法通道读到 STATUS_SPI_ERROR / filler 非0) 并重读.
        线视角: 通道号是被路由接管的线 (如活动工具在公共线上时的公共通道号) 时, 改读
        接管该线的逻辑通道 -- 该线自身的通道号在固件里不收发, 直读它得到的是换线前的
        陈旧状态. 链路看门狗探测公共线 / STC_IO_WAIT_LINK 指到公共通道号时走这里."""
        ch, reg_type = key
        owner = self._line_owner(ch)
        if owner != ch:
            ch = owner
        value, status, _resp, _retries = self._read_with_retry(ch, reg_type, 6)
        return value, status

    # ---- 32-bit (4 字节) 读写: F0[n]+F1[n] 配对 (PWM period+duty / RGB R/G+B 一次事务) ----

    def send_register_32(self, key_f0, print_time):
        """32-bit 写: [CH, 0x40|REG&0x3F, D0H, D0L, D1H, D1L]
        key_f0 = (ch, REG_PIN_F0_BASE+n); F1[n] 自动配对. 两值读自 reg_dict.
        D0->F0[n] (period / R·G), D1->F1[n] (duty / B). ADC 模式脚只读不下发."""
        ch, reg = key_f0
        if _is_readonly(ch, reg, self.reg_dict.get((ch, REG_ADC_EN), 0)):
            return
        self._used_channels.add(ch)  # 写过即已使用 (重推/统计口径, 见 _used_channels)
        v0 = self.reg_dict.get(key_f0, 0) & 0xFFFF
        v1 = self.reg_dict.get(
            (ch, REG_PIN_F1_BASE + (reg - REG_PIN_F0_BASE)), 0) & 0xFFFF
        data = [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
                (reg & 0x3F) | CMD_SIZE32_BIT,
                (v0 >> 8) & 0xFF, v0 & 0xFF,
                (v1 >> 8) & 0xFF, v1 & 0xFF]
        self._touch_heartbeat()
        self._note_api(ch, writes=1)
        clock = self._mcu.print_time_to_clock(print_time)
        self._spi.spi_send(data, minclock=self._last_clock, reqclock=clock)
        self._last_clock = clock

    def send_register_now_32(self, key_f0):
        reactor = self._printer.get_reactor()
        print_time = self._mcu.estimated_print_time(reactor.monotonic())
        self.send_register_32(key_f0, print_time)

    def enable_ws2812(self, ch, pin=9):
        """注册通道的 WS2812 (由 [spi_stc_io_led] 调用): 标记通道已使用 + 预置黑帧
        (PWM_EN bit<n> + F0[n]=F1[n]=0). WS2812 自锁存, klippy 重启后小板仍显示上次颜色
        (小板/STC32G 不随 klippy 重启, gcode 设的颜色也随 reg_dict 重建丢失), 黑帧随
        connect 全量下发触发小板 FT_PWM_CFG(置 ws2812_pending)+FT_PWM_DUTY -> rgb_write
        复位熄灭. 幂等: 重复调用只保留已置的 bit/值. 仅 [spi_stc_io_led] 声明的通道预置,
        不再无条件给所有远端通道预置 (那会使空通道被使能轮询, 见 _used_channels).

        pin = WS2812 借用的数据槽位号 (0..11, 默认 9). 槽位仅是颜色数据的
        载体, 实际驱动哪个物理引脚由小板固件决定."""
        self._used_channels.add(ch)
        self.set_bits_in_register((ch, REG_PWM_EN), 1 << pin)
        self.set_register((ch, REG_PIN_F0_BASE + pin), 0x0000)  # R/G = 0
        self.set_register((ch, REG_PIN_F1_BASE + pin), 0x0000)  # B = 0

    def set_ws2812_rgb(self, ch, r, g, b, pin=9):
        """设置通道 WS2812 颜色 (R/G/B 各 0..255), 供 spi_stc_io_led (SET_LED) 调用.

        WS2812 颜色借用第 pin 个数据槽位 (0..11, 默认 9): F0[n]=pwm_period[n]
        (高字节R 低字节G), F1[n]=pwm_duty[n] (=B); 触发 PWM_EN bit<n>. 实际驱动哪个
        物理引脚由小板固件决定 .
        PWM_EN 用 set_bits 安全 OR 置 bit<n>, 不清其他 PWM 位 (如加热棒 bit0/风扇
        bit4); 仅 bit<n> 未置位时才发 FT_PWM_CFG (幂等, 之后调本方法不重复发). SPI 侧
        一次 32-bit 写 F0[n](R/G)+F1[n](B), 任一变化即发 (未变重发同值, 从机不置脏
        不触发额外 bit-bang); 从机侧 F0[n] 走 FT_PWM_CFG, F1[n] 走 FT_PWM_DUTY, 各触发
        一次 ws2812_update bit-bang. GRB 重排序由从机处理."""
        if self.set_bits_in_register((ch, REG_PWM_EN), 1 << pin):
            self.send_register_now((ch, REG_PWM_EN))
        rg = (r << 8) | g
        changed_f0 = self.set_register((ch, REG_PIN_F0_BASE + pin), rg)
        changed_f1 = self.set_register((ch, REG_PIN_F1_BASE + pin), b)
        if changed_f0 or changed_f1:
            self.send_register_now_32((ch, REG_PIN_F0_BASE + pin))

    def _spi_misaligned_32(self, ch, response, status):
        """32-bit 读错位检测: filler 在 resp[7] (16-bit 在 resp[5])."""
        if (status & STATUS_SPI_ERROR) and ch < NUM_CHANNELS:
            return True
        if len(response) >= 8 and response[7] != 0x00:
            return True
        return False

    def _read_with_retry_32(self, ch, reg_type):
        """32-bit 读 (8 字节): [CH, 0xC0|REG, 0,0,0,0,0,0] -> [d,d,STATUS,D0H,D0L,D1H,D1L,filler]
        错位自动重读. 返回 (v0, v1, status, response, retries). 32-bit 读仅诊断用."""
        req = [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
               (reg_type & 0x3F) | CMD_READ_BIT | CMD_SIZE32_BIT] + [0x00] * 6
        response = bytearray()
        v0 = 0
        v1 = 0
        status = 0
        retries = 0
        for _ in range(SPI_READ_RETRIES):
            params = self.spi_xfer(req)
            self._note_api(ch, reads=1)  # 含错位重试 (每次尝试都是真实请求)
            response = bytearray(params['response'])
            status = response[2]
            v0 = (response[3] << 8) | response[4]
            v1 = (response[5] << 8) | response[6]
            if not self._spi_misaligned_32(ch, response, status):
                self._note_link_status(ch, status)  # 链路状态镜像刷新
                return v0, v1, status, response, retries
            retries += 1
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_misalign_log > 5.0:
            self._last_misalign_log = now
            logging.warning(
                "spi_stc_io '%s': SPI 32-bit 读持续错位 (CH%d reg=0x%02X, %d 次重读仍异常) "
                "- 查 SS(P1.2) 线噪声/上拉/接线",
                self._name, ch, reg_type, SPI_READ_RETRIES)
        return v0, v1, status, response, retries

    def read_dual_register(self, ch, reg1, reg2):
        """双 16-bit 读 (7 字节): [CH, REG1|0x80, REG2, 0,0,0]
        -> [x, 0x00, STATUS, V1H, V1L, V2H, V2L], 错位自动重读.
        返回 (v1, v2, status). reg2 仅影子表寄存器有效, 表外/诊断 reg 返 0.
        ADC 轮询捎带 REG_INPUT 的错位退化路径也走这里 (单事务重读两个值)."""
        req = [ch & 0xFF,                 # CH 字节 = 逻辑通道号 (走哪根线由固件路由表决定)
               reg1 | CMD_READ_BIT, reg2, 0x00, 0x00, 0x00, 0x00]
        for _ in range(SPI_READ_RETRIES):
            params = self.spi_xfer(req)
            self._note_api(ch, reads=1)  # 含错位重试 (每次尝试都是真实请求)
            response = bytearray(params['response'])
            v1, v2, status = self._decode_dual_response(response)
            if not self._spi_misaligned_dual(ch, response, status):
                self._note_link_status(ch, status)  # 链路状态镜像刷新
                return v1, v2, status
        # 重试耗尽仍错位: 限频告警 (5s 一次), 与 _read_with_retry/_32 同格式
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_misalign_log > 5.0:
            self._last_misalign_log = now
            logging.warning(
                "spi_stc_io '%s': SPI 双读持续错位 (CH%d reg1=0x%02X reg2=0x%02X, "
                "%d 次重读仍异常) - 查 SS(P1.2) 线噪声/上拉/接线",
                self._name, ch, reg1, reg2, SPI_READ_RETRIES)
        return v1, v2, status

    def read_register_32_with_status(self, key):
        """32-bit 读 F0[n]+F1[n]: 返回 (value0, value1, status).
        key = (ch, REG_PIN_F0_BASE+n)."""
        ch, reg_type = key
        v0, v1, status, _r, _rt = self._read_with_retry_32(ch, reg_type)
        return v0, v1, status

    # ---- 整端口操作 (供自定义模块一次操作整通道 16 个引脚) ----
    # 这些 API 绕过单引脚 RMW, 直接以 16 位值读写整端口, 用于需要原子地
    # 同时翻转多个引脚或一次刷新整个端口的场景.

    def set_port_dir(self, ch, value, print_time=None):
        if self.set_register((ch, REG_DIR), value):
            self._send_key((ch, REG_DIR), print_time)

    def set_port_data(self, ch, value, print_time=None):
        if self.set_register((ch, REG_DATA), value):
            self._send_key((ch, REG_DATA), print_time)

    def set_port_pullup(self, ch, value, print_time=None):
        if self.set_register((ch, REG_PULLUP), value):
            self._send_key((ch, REG_PULLUP), print_time)

    def read_port(self, ch):
        """读整通道 INPUT: 返回 (value16, status)"""
        return self.read_register_with_status((ch, REG_INPUT))

    def _send_key(self, key, print_time):
        if print_time is None:
            self.send_register_now(key)
        else:
            self.send_register(key, print_time)


# ============================================================================
# 数字输出
# ============================================================================
class SPIStcIO_digital_out(object):
    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self._ch = ch
        self._pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._mcu.register_config_callback(self._build_config)
        self._start_value = self._shutdown_value = self._invert
        self._max_duration = 0.  # 默认不启用看门狗 (普通 LED/输出保持); 配 maximum_mcu_duration (加热器) 时 setup_max_duration 设值才启用
        # 主机侧看门狗 (仅当 max_duration>0 时启用): 若超过 max_duration 未收到
        # 新的 set_digital, 强制关断到 off. 注意: 这是主机侧看门狗, 只能保护
        # 主机卡死, 不能保护 MCU<->STC32G SPI 链路掉线 (那需 STC32G 固件侧
        # 实现 SPI 超时安全态).
        self._watchdog_timer = None
        self._wd_logged = False
        # DIR=0 -> 输出; 同时关 PWM_EN / ADC_EN 防误配
        self._expander.clear_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PWM_EN), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_ADC_EN), self._bitmask)

    def _build_config(self):
        # digital_out 允许带 max_duration (可用于加热器等), 由主机侧看门狗提供
        # 超时关断保护. 不再拒绝.
        if self._max_duration:
            reactor = self._mcu.get_printer().get_reactor()
            self._watchdog_timer = reactor.register_timer(
                self._watchdog_event, reactor.NEVER)

    def get_mcu(self):
        return self._mcu

    def setup_max_duration(self, max_duration):
        self._max_duration = max_duration

    def setup_start_value(self, start_value, shutdown_value):
        self._start_value = (not not start_value) ^ self._invert
        self._shutdown_value = self._invert
        if self._start_value:
            self._expander.set_bits_in_register((self._ch, REG_DATA),
                                                self._bitmask)
        else:
            self._expander.clear_bits_in_register((self._ch, REG_DATA),
                                                  self._bitmask)

    def _apply_digital(self, value, print_time):
        """改 DATA 位, 变化时经 _defer_write 延迟合并下发整端口帧; 返回是否变化"""
        if int(value) ^ self._invert:
            changed = self._expander.set_bits_in_register(
                (self._ch, REG_DATA), self._bitmask)
        else:
            changed = self._expander.clear_bits_in_register(
                (self._ch, REG_DATA), self._bitmask)
        if changed:
            self._expander._defer_write((self._ch, REG_DATA), print_time)
        return changed

    def _arm_watchdog(self, print_time):
        """把看门狗重置到 print_time + max_duration 触发"""
        if not self._watchdog_timer:
            return
        reactor = self._mcu.get_printer().get_reactor()
        mono = reactor.monotonic()
        ptnow = self._mcu.estimated_print_time(mono)
        # print_time 可能在未来 (lookahead), 看门狗在该命令生效后 max_duration 触发
        fire = mono + max(0., print_time - ptnow) + self._max_duration
        reactor.update_timer(self._watchdog_timer, fire)
        self._wd_logged = False  # 主机恢复发命令, 允许下次失联再记一次

    def _watchdog_event(self, eventtime):
        # 超时未收到新命令: 强制关断到 off (尊重 invert), 即时下发.
        # (对齐 pwm 类 /6.9 语义): 影子未变也补发一帧并翻转载波位
        # 穿透 changed 抑制 (同值帧到不了小板, 见 _flip_carrier); 周期重臂使单帧
        # 丢失在下一 max_duration 内自愈 (原 fire 一次即停, 唯一补发机会再丢帧就
        # 永久定格). 停机后不再重臂 (不喂活 master spi_watchdog 的 2s 清零兜底).
        if not self._wd_logged:
            logging.warning(
                "spi_stc_io '%s' P%d.%d watchdog: no update within %.3fs, "
                "forcing pin OFF", self._expander._name,
                self._ch, self._pin_num, self._max_duration)
            self._wd_logged = True
        pt = self._mcu.estimated_print_time(eventtime)
        key = (self._ch, REG_DATA)
        if not self._apply_digital(0., pt):
            self._expander._flip_carrier(key)
            self._expander.send_register_now(key)
        printer = self._mcu.get_printer()
        if printer.is_shutdown():
            return printer.get_reactor().NEVER
        return eventtime + self._max_duration

    def set_digital(self, print_time, value):
        self._apply_digital(value, print_time)
        if self._watchdog_timer:
            self._arm_watchdog(print_time)

    def set_pwm(self, print_time, value, cycle_time=None):
        # 兼容 fan.py 等以 set_pwm(0/1) 调用 digital_out 的场景
        self.set_digital(print_time, value >= 0.5)


# ============================================================================
# 数字输入 (主机侧轮询, 不能用于 endstop)
# ============================================================================
class SPIStcIO_digital_in(object):
    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self._ch = ch
        self._pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._last_value = False

        # DIR=1 输入, 默认上拉, 关 PWM/ADC
        self._expander.set_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.set_bits_in_register((ch, REG_PULLUP), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PWM_EN), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_ADC_EN), self._bitmask)

        self._expander.register_input_callback(
            ch, self._bitmask, self._invert, self._on_state_change)

    def get_mcu(self):
        return self._mcu

    def setup_internal_pullup(self, pullup):
        if pullup:
            self._expander.set_bits_in_register(
                (self._ch, REG_PULLUP), self._bitmask)
        else:
            self._expander.clear_bits_in_register(
                (self._ch, REG_PULLUP), self._bitmask)
        # 即时下发; 若发生在 connect 之前, handle_connect 的全量重推会再覆盖 (幂等)
        self._expander.send_register_now((self._ch, REG_PULLUP))

    def _on_state_change(self, eventtime, value):
        self._last_value = value

    def get_last_value(self):
        return self._last_value


# ============================================================================
# ============================================================================
# 坞内热端功率分配
# ============================================================================
class _HeaterPowerBudget(object):
    """限制本扩展器上所有热端同时为高的总功率 (含工具头上的热端).

    heater_power_budget (W) 是总预算. 工具头上的热端 (活动通道 / 直接配在公共通道上)
    不限: 它要开就立即开, 它正在加热时占用的功率实时从总预算里扣除; 它不加热时
    这份功率让给停靠坞里的热端. 剩余部分 (坞内预算, 见 dock_budget) 分给坞内热端.

    加热器数字模式的开关全由 klippy 决定 (小板只输出收到的电平), 所以在主机侧
    分配即可得到瞬时上限. 各热端的调制器各跑各的 tick (无公共节拍), 故采用
    "申请 + 抢占": 想开的坞内热端在自己的 tick 申请名额, 有余量即开; 余量不足则挤掉
    当前在开且 "近期在开比例" (pwm._budget_duty, 指数滑动平均) 最高的坞内热端,
    且只允许挤掉比例明显高于自己的 (BUDGET_FAIR_MARGIN). 被挤下的热端在开比例
    随时间下降, 很快就比在开的热端低 -> 下次申请成功, 各头在开比例趋于相同.
    工具头热端开启的同一时刻, 坞内在开的总功率若已超过缩小后的坞内预算, 按同样的
    被挤优先级立即让出超出的部分. 抢占与申请同 print_time 一关一开, 任何时刻
    总功率不超预算.
    坞内预算容不下某个坞内热端自己的功率时 (工具头热端占用后剩余不足), 该热端
    本 tick 不开 (下个 tick 重新申请), 并记一次 WARNING.
    """

    def __init__(self, expander, budget, config):
        self._expander = expander
        self.budget = budget
        self._powers = {}   # (ch, pin) -> 加热片功率 W (heater_powers 声明)
        self._members = {}  # (ch, pin) -> SPIStcIO_pwm (已登记的加热器引脚)
        self._starved = set()  # 因坞内预算容不下而未获批准的 (ch, pin), 告警去重用
        raw = config.get('heater_powers', '').strip()
        if not raw:
            raise config.error(
                "spi_stc_io '%s': heater_power_budget > 0 时须用 heater_powers 声明每个"
                "热端的加热片功率, 例如 heater_powers: P1.0=60, P2.0=60"
                % expander._name)
        for item in raw.split(','):
            item = item.strip()
            if not item:
                continue
            pin, _, watts = item.partition('=')
            try:
                ch, pin_num = _parse_pin_name(pin.strip())
                watts = float(watts)
            except (pins.error, ValueError, TypeError):
                raise config.error(
                    "spi_stc_io '%s': heater_powers 项 '%s' 无效 "
                    "(应为 P<通道>.<引脚>=<瓦数>)" % (expander._name, item))
            if not (watts > 0. and math.isfinite(watts)):
                raise config.error(
                    "spi_stc_io '%s': heater_powers 项 '%s' 的功率必须是大于 0 的有限数值"
                    % (expander._name, item))
            self._powers[(ch, pin_num)] = watts

    def register(self, pwm):
        """加热器引脚登记: 在 heater_powers 中声明过的返回其功率 (W), 否则 None."""
        key = (pwm._ch, pwm._pin_num)
        if key not in self._powers:
            return None
        self._members[key] = pwm
        return self._powers[key]

    def is_exempt(self, pwm):
        """工具头上的热端 (当前活动的逻辑通道, 或直接配在公共通道上):
        不占坞内名额, 也不会被挤下 (它加热时占用的功率见 reserved)."""
        return pwm._ch in (self._expander._active_ch,
                           self._expander._common_ch)

    def reserved(self):
        """工具头上的热端此刻占用的功率 (W): 只有它正在加热 (输出为开) 时才占用
        总预算, 不加热时为 0 -- 这份功率让给坞内热端."""
        return sum(self._powers[(q._ch, q._pin_num)]
                   for q in self._members.values()
                   if self.is_exempt(q) and q._mod_last_out)

    def dock_budget(self, extra_reserved=0.):
        """坞内预算 (W) = 总预算 - 工具头热端此刻占用的功率, 分给停靠坞里的热端.
        extra_reserved: 一并扣除的额外占用 (调用方即将开启的工具头热端, 其输出
        状态尚未置位)."""
        return max(0., self.budget - self.reserved() - extra_reserved)

    def _docked_on(self, requester):
        """当前在开的坞内热端, 按被挤的优先级排序 (最先被挤的在最前): 近期在开
        比例 (_budget_duty) 高的先挤. 满功率时各在开热端的欠账 (_mod_acc) 恒为 0
        无法区分先后, 只按欠账排序会总是挤到同一个热端 (模拟实测: 5 头 4 个名额
        分到 20%/80%/100%/100%/100%); 按近期在开比例排序则各头最终分到相同比例."""
        on = [q for q in self._members.values()
              if q is not requester and q._mod_last_out and not self.is_exempt(q)]
        on.sort(key=lambda q: q._budget_duty, reverse=True)
        return on

    def request(self, pwm, print_time):
        """pwm 想在本 tick 开. 返回 True = 已获批 (必要时已挤掉其他坞内热端),
        False = 预算已满且在开的热端近期分到的比例都不比它多 (本 tick 保持关)."""
        if self.is_exempt(pwm):
            # 工具头上的热端不受限. 它即将开启 (尚未置位, 输出状态还是关): 它占用的
            # 功率立即从总预算里扣除, 坞内在开的总功率若超过缩小后的坞内预算,
            # 此刻 (同 print_time, 一关一开无重叠) 让出超出的部分.
            extra = 0. if pwm._mod_last_out else self._powers[
                (pwm._ch, pwm._pin_num)]
            self.enforce(print_time, extra)
            return True
        power = self._powers[(pwm._ch, pwm._pin_num)]
        budget = self.dock_budget()
        on = self._docked_on(pwm)
        load = sum(self._powers[(q._ch, q._pin_num)] for q in on)
        while load + power > budget + 1e-6 and on:
            victim = on[0]
            if victim._budget_duty <= pwm._budget_duty + BUDGET_FAIR_MARGIN:
                return False
            on.pop(0)
            # 与本申请同 print_time 一关一开: 两者经同一延迟合并窗口下发, 无重叠.
            victim._apply_digital(0, print_time)
            victim._mod_last_out = False
            load -= self._powers[(victim._ch, victim._pin_num)]
        key = (pwm._ch, pwm._pin_num)
        if load + power > budget + 1e-6:
            # 没有可挤的坞内热端仍容不下: 坞内预算 (总预算减工具头热端此刻占用) 比
            # 这个热端自己的功率还小. 本 tick 不开 (否则总功率超预算), 工具头热端
            # 关闭后预算恢复即可申请成功. 有加热目标的热端长时间不加热会被
            # verify_heater 停机, 故明确告警一次.
            if key not in self._starved:
                self._starved.add(key)
                logging.warning(
                    "spi_stc_io '%s': 加热器 P%d.%d (%.0fW) 放不进坞内预算 %.0fW "
                    "(总预算 %.0fW - 工具头热端占用 %.0fW), 暂不加热",
                    self._expander._name, pwm._ch, pwm._pin_num, power,
                    budget, self.budget, self.reserved())
            return False
        self._starved.discard(key)
        return True

    def enforce(self, print_time, extra_reserved=0.):
        """把坞内在开的总功率压回坞内预算 (总预算 - 工具头热端此刻占用的功率,
        见 dock_budget) 以内, 只关不开. 两个调用时机:
        - 活动通道变更后 (set_active_channel): 原活动热端回到坞内时可能仍在开,
          与其他坞内热端合计超出预算, 而在开的热端不会再申请, 没有人触发纠正;
        - 工具头热端开启的同时 (request): 坞内预算随之缩小.
        预算变大时 (工具头热端关闭 / 活动工具变更) 各坞内热端在自己的下个调制
        tick 自行申请, 这里不处理."""
        budget = self.dock_budget(extra_reserved)
        on = self._docked_on(None)
        load = sum(self._powers[(q._ch, q._pin_num)] for q in on)
        while load > budget + 1e-6 and on:
            victim = on.pop(0)
            victim._apply_digital(0, print_time)
            victim._mod_last_out = False
            load -= self._powers[(victim._ch, victim._pin_num)]

    def get_status(self, eventtime):
        heaters, load = [], 0.
        for (ch, pin_num), pwm in sorted(self._members.items()):
            on = bool(pwm._mod_last_out)
            exempt = self.is_exempt(pwm)
            if on and not exempt:
                load += self._powers[(ch, pin_num)]
            heaters.append({'pin': 'P%d.%d' % (ch, pin_num),
                            'power_w': self._powers[(ch, pin_num)],
                            'on': on, 'exempt': exempt,
                            'duty': pwm._mod_duty})
        active = self._expander._active_ch
        reserved = self.reserved()
        return {'budget_w': self.budget,        # 总预算 (配置值, 所有热端)
                'reserved_w': reserved,         # 工具头热端此刻占用 (不加热时为 0)
                'dock_budget_w': self.budget - reserved,  # 分给坞内热端
                'load_w': load,                 # 坞内在开负载
                'total_w': load + reserved,     # 全部在开负载 (<= budget_w)
                'exempt_channel': None if active is None else 'P%d' % active,
                'heaters': heaters}


# PWM 输出 (缺省数字模式时间比例调功; hardware_pwm=True 走固件 PWM. STC8H 小板执行)
# ============================================================================
class SPIStcIO_pwm(object):
    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self._ch = ch
        self._pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._duty_key = (ch, REG_PIN_F1_BASE + pin_num)
        self._period_key = (ch, REG_PIN_F0_BASE + pin_num)
        self._data_key = (ch, REG_DATA)
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._mcu.register_config_callback(self._build_config)
        self._start_value = self._shutdown_value = float(self._invert)
        self._max_duration = 0.
        # 默认数字模式 (时间比例调功): 用 DATA 位, 不开 PWM_EN.
        # setup_cycle_time(hardware_pwm=True) 切到固件 PWM (servo/output_pin).
        self._hardware_pwm = False
        self._cycle_time = 0.
        self._pwm_period_unit = expander._pwm_period_unit
        # 主机侧看门狗 (数字模式 + max_duration 时启用): 超时强制 DATA=off
        self._watchdog_timer = None
        self._wd_logged = False
        # 数字模式时间比例调功 : set_pwm 连续值经 delta-sigma 调制为 0/1
        # 序列, 平均功率==占空比, 加热器 PID 获得比例执行权 (原 >=0.5 阈值量化使
        # PID 退化为开关 -> 极限环大幅振荡)
        self._pwm_tick = MOD_TICK_MIN  # 调制 tick (setup_cycle_time 按 cycle_time 收紧, 下限 MOD_TICK_MIN)
        self._mod_timer = None         # 调制 reactor 定时器 (懒注册)
        self._mod_active = False       # 定时器是否在调度中 (防 set_pwm 周期性 update_timer 把 tick 永久推后)
        self._mod_duty = 0.            # 当前目标占空比 (0..1)
        self._mod_acc = 0.             # delta-sigma 累加器
        self._mod_last_out = False     # 上 tick 实际输出 (False=off)
        self._mod_last_write_pt = None # 最近一次实际 DATA 下发 print_time (恒 ON 重发计时锚点)
        # 坞内热端功率分配:heater_powers 声明过的加热器引脚 -> 加热片功率 W,
        # 开之前须经 _HeaterPowerBudget.request 申请; 未声明 (风扇/舵机等) 为 None 不受限.
        self._budget_watts = (expander._power_budget.register(self)
                              if expander._power_budget is not None else None)
        self._budget_duty = 0.  # 近期在开比例 (指数滑动平均, 分配公平性依据)
        self._mcu.get_printer().register_event_handler(
            "klippy:shutdown", self._handle_shutdown)
        # DIR=0 输出, 关 ADC/上拉. PWM_EN 在 _build_config 按模式决定 (数字模式不开).
        self._expander.clear_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PULLUP), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_ADC_EN), self._bitmask)

    def _build_config(self):
        if self._hardware_pwm:
            # 固件 PWM (servo/output_pin hardware_pwm=True): PWM_EN=1, 写 PWM_PERIOD/DUTY.
            # 此模式无主机看门狗, 固件 spi_watchdog 也不清 PWM_DUTY -> 不要用于加热器.
            self._expander.set_bits_in_register((self._ch, REG_PWM_EN), self._bitmask)
            self._expander.set_register(self._duty_key, 0)
            self._write_period(self._cycle_time)
        else:
            # 数字模式 (加热器, 时间比例调功): 不开 PWM_EN, 用 DATA 位.
            # 主机 max_duration 看门狗超时强制 DATA=off (主机卡死保护);
            # 固件 spi_watchdog_check (2s 无 SPI) 清 DATA 兜底主机崩溃.
            # 注意: 仅非反相加热器崩溃安全 -- 反相脚 (!) DATA=0=导通, 固件清 0 反而加热,
            # 须配硬件栅极下拉使关断态=0.
            if self._max_duration:
                reactor = self._mcu.get_printer().get_reactor()
                self._watchdog_timer = reactor.register_timer(
                    self._watchdog_event, reactor.NEVER)

    def _apply_digital(self, value, print_time):
        """改 DATA 位 (逻辑 value, 尊重 invert: int(bool(value))^invert), 变化时经
        _defer_write 延迟合并下发整端口帧"""
        if int(bool(value)) ^ self._invert:
            changed = self._expander.set_bits_in_register(
                self._data_key, self._bitmask)
        else:
            changed = self._expander.clear_bits_in_register(
                self._data_key, self._bitmask)
        if changed:
            self._expander._defer_write(self._data_key, print_time)
            # 记录实际下发锚点: _modulator_tick 恒 ON 超时重发的计时起点
            # (watchdog_event 的强制关断同样经此更新)
            self._mod_last_write_pt = print_time
        return changed

    def _arm_watchdog(self, print_time):
        """把看门狗重置到 print_time + max_duration 触发 (仅数字模式)"""
        if not self._watchdog_timer:
            return
        reactor = self._mcu.get_printer().get_reactor()
        mono = reactor.monotonic()
        ptnow = self._mcu.estimated_print_time(mono)
        fire = mono + max(0., print_time - ptnow) + self._max_duration
        reactor.update_timer(self._watchdog_timer, fire)
        self._wd_logged = False

    def _watchdog_event(self, eventtime):
        # 超时未收到新 set_pwm: 强制逻辑 off (尊重 invert), 即时下发.
        # (2026-11-16, klippy(63).log T4 150->300°C 失控定因): ① 无条件
        # 下发 -- _apply_digital 只在 reg_dict 影子值变化时才发帧 (changed 抑制),
        # 若 ON 帧已送达小板而随后的 OFF 帧在不稳定链路上丢失, 影子已是 0,
        # 此后一切"关断"路径 (调制器 duty=0 / 本看门狗) 全部静默空操作, 加热器
        # 恒 ON 无自愈. 影子未变时显式补发一帧, 不受抑制. ② 周期重臂 -- 空闲期
        # (duty=0) 每 max_duration 重发一次 OFF 心跳, 单帧丢失在下一周期内自愈,
        # 不再"fire 一次即停" (原 NEVER: 唯一一帧再丢就永久失控). 停机后不再
        # 重臂: 不喂活 master spi_watchdog, 留其 2s 清零兜底 (同 _handle_shutdown).
        if not self._wd_logged:
            logging.warning(
                "spi_stc_io '%s' P%d.%d pwm(bang-bang) watchdog: no update "
                "within %.3fs, forcing OFF", self._expander._name,
                self._ch, self._pin_num, self._max_duration)
            self._wd_logged = True
        pt = self._mcu.estimated_print_time(eventtime)
        changed = self._apply_digital(0, pt)
        if not changed:
            # 影子已是 off (此前的 OFF 帧可能丢失): 补发一帧, 穿透 changed 抑制.
            # 同值帧到不了小板 (主控转发侧同样 changed 抑制, 11-18 复发
            # 证明 的同值补发无效), 先翻转载波位迫使全链路按变化转发整个
            # DATA (加热位=0), 下一周期再丢帧再翻转自愈.
            self._expander._flip_carrier(self._data_key)
            self._expander.send_register_now(self._data_key)
        # 同步调制器输出缓存: 否则恢复后 set_pwm(满功率) 的"立即开"会被
        # _mod_last_out 误判跳过, 输出卡在关断
        self._mod_last_out = False
        printer = self._mcu.get_printer()
        if printer.is_shutdown():
            return printer.get_reactor().NEVER
        return eventtime + self._max_duration

    def _mod_start(self):
        """启动/维持调制定时器. duty>0 期间常驻运行: 全开/全关的 tick 零流量
        (输出不变不写), 且每 tick 重臂看门狗 -- Heater.set_pwm 有小变化抑制
        (MIN_PWM_CHANGE_RATIO, 可 >2s 不调用), 不能靠 set_pwm 喂看门狗."""
        if self._mod_active:
            return
        self._mod_active = True
        reactor = self._mcu.get_printer().get_reactor()
        if self._mod_timer is None:
            self._mod_timer = reactor.register_timer(
                self._modulator_tick, reactor.NEVER)
        reactor.update_timer(self._mod_timer,
                             reactor.monotonic() + self._pwm_tick)

    def _mod_stop(self, print_time, off):
        """停止调制, 状态定格. off=True 时确保输出为关断."""
        if self._mod_active:
            self._mod_active = False
            if self._mod_timer is not None:
                self._mcu.get_printer().get_reactor().update_timer(
                    self._mod_timer,
                    self._mcu.get_printer().get_reactor().NEVER)
        self._mod_acc = 0.
        if off and self._mod_last_out:
            self._apply_digital(0, print_time)
            self._mod_last_out = False

    def _modulator_tick(self, eventtime):
        # delta-sigma: 每 tick 累加 duty, >=1 输出 ON 并扣 1, 否则 OFF. 输出序列
        # 的时间平均功率 == duty (0.4 -> 5 tick 中 2 个 ON, 脉冲自动分散, 无固定
        # 周期纹波); tick(0.1s) << 热时间常数, 热学纹波可忽略.
        # 写调度到 print_time+MOD_SCHED_AHEAD: 两沿同路径同延迟, 脉宽=tick 不因
        # 传播延迟失真 (只有相位平移).
        pt = self._mcu.estimated_print_time(eventtime) + MOD_SCHED_AHEAD
        self._mod_acc += self._mod_duty
        want = self._mod_acc >= 1.
        out = want
        if want and self._budget_watts is not None:
            # 坞内热端功率分配:已在开则名额已持有, 不在开才须申请
            # (可能挤掉近期在开比例更高的坞内热端).
            if not self._mod_last_out:
                out = self._expander._power_budget.request(self, pt)
                if not out:
                    # 未获名额: 这次没开成的功率不记欠账. 累加器若保留, 被限流的
                    # 每个 tick 都让 _mod_acc +1, 等预算松开 (别的热端到温 / 工具头
                    # 热端停加热) 后只要 _mod_acc >= 1 就连续满功率开通, 直到欠账
                    # 抵完 -- 实际输出远超 PID 此刻要求的功率, 温度冲高后再回落
                    # (2026-12-16 实机: 多个坞内热端同时升温后冲到 170°C 以上;
                    # 模拟: 5 头限流 10s 后 PID 要 20%, 实际给了 52%).
                    # 钳到 1: 下个 tick 仍会再申请, 获批后只多开这一个 tick.
                    # 少掉的功率由 PID 按实际温度自行提高占空比补回.
                    self._mod_acc = 1.
        if out:
            self._mod_acc -= 1.
        if self._budget_watts is not None:
            # 近期在开比例的指数滑动平均 (时间常数 BUDGET_FAIR_TAU), 供分配比较.
            alpha = -math.expm1(-self._pwm_tick / BUDGET_FAIR_TAU)
            self._budget_duty += ((1. if out else 0.) - self._budget_duty) * alpha
        if out != self._mod_last_out:
            if self._apply_digital(out, pt):
                self._mod_last_write_pt = pt
            self._mod_last_out = out
        elif out and (self._mod_last_write_pt is None
                      or pt - self._mod_last_write_pt >= STUCK_OUTPUT_REFRESH):
            # 恒 ON 沿丢失自愈 : 写无回执, 满功率段"立即开"那帧丢了就是
            # 加热棒静默不热且链路一切正常. 超 STUCK_OUTPUT_REFRESH 幂等重发整端口
            # DATA (reg_dict 即最新期望值, 顺带自愈同端口其他引脚丢失位).
            # 先翻转载波位 -- 同值重发到不了小板 (主控转发侧 changed 抑制),
            # ON 方向与看门狗的 OFF 方向同一坑.
            self._expander._flip_carrier(self._data_key)
            self._expander.send_register(self._data_key, pt)
            self._mod_last_write_pt = pt
        if self._watchdog_timer:
            self._arm_watchdog(pt)
        if self._mod_duty <= 0. and not out:
            # duty 归零且已关断: 停定时器 (再次 set_pwm>0 时 _mod_start 重启)
            self._mod_active = False
            return self._mcu.get_printer().get_reactor().NEVER
        return eventtime + self._pwm_tick

    def _handle_shutdown(self):
        # klippy 停机: 立即停调制并强制关断. 调制器若继续运行会持续写 DATA 喂活
        # master spi_watchdog (2s 无 SPI 才清 DATA), 阻止其安全关断兜底.
        self._mod_duty = 0.
        self._mod_stop(self._mcu.estimated_print_time(
            self._mcu.get_printer().get_reactor().monotonic()), off=True)

    def _write_period(self, cycle_time):
        period_ticks = int(cycle_time / self._pwm_period_unit + 0.5)
        if period_ticks < 1:
            period_ticks = 1
        if period_ticks > 0xFFFF:
            logging.warning(
                "spi_stc_io '%s' P%d.%d cycle_time=%.4fs -> %d ticks > 65535, "
                "clamped (lower freq not supported)",
                self._expander._name, self._ch,
                self._pin_num, cycle_time, period_ticks)
            period_ticks = 0xFFFF
        self._expander.set_register(self._period_key, period_ticks)

    def _period_ticks(self):
        """当前 cycle_time 换算的 PWM_PERIOD (tick, pwm_period_unit 单位). 与固件 counter/period 同单位.
        duty 直接以 tick 下发 (0..period): 调光分辨率 = period tick 数, duty 永远 <= period 不会饱和."""
        pt = int(self._cycle_time / self._pwm_period_unit + 0.5)
        if pt < 1:
            pt = 1
        return pt

    def get_mcu(self):
        return self._mcu

    def setup_max_duration(self, max_duration):
        self._max_duration = max_duration

    def setup_cycle_time(self, cycle_time, hardware_pwm=False):
        self._cycle_time = cycle_time
        self._hardware_pwm = hardware_pwm
        # 数字模式: cycle_time 语义 = 调制 tick (占空比分辨率 1/tick). SPI/UART
        # 转发抖动 ~10-50ms, 更短的 tick 脉宽失真大, 钳到 MOD_TICK_MIN 下限.
        if not hardware_pwm:
            self._pwm_tick = max(MOD_TICK_MIN, cycle_time)

    def setup_start_value(self, start_value, shutdown_value):
        if self._hardware_pwm:
            if self._invert:
                start_value = 1. - start_value
                shutdown_value = 1. - shutdown_value
            self._start_value = max(0., min(1., start_value))
            self._shutdown_value = max(0., min(1., shutdown_value))
            # duty 以 period tick 为单位 (0..period), 与固件 counter/period 同单位.
            duty = int(self._start_value * self._period_ticks() + 0.5)
            self._expander.set_register(self._duty_key, duty)
        else:
            # 数字模式: 缓存 DATA 位 (逻辑 start_value, 尊重 invert), connect 时统一下发
            self._start_value = (not not start_value) ^ self._invert
            self._shutdown_value = self._invert
            # 同步调制器输出缓存, 防首帧 set_pwm 跳过需要的开/关写
            self._mod_last_out = bool(start_value)
            if self._start_value:
                self._expander.set_bits_in_register(self._data_key, self._bitmask)
            else:
                self._expander.clear_bits_in_register(self._data_key, self._bitmask)

    def next_aligned_print_time(self, print_time, allow_early=0.):
        # 硬件 PWM 由 STC8H 定时器自维持; 数字模式无需对齐 -- 均直接返回
        return print_time

    def set_pwm(self, print_time, value, cycle_time=None):
        if self._hardware_pwm:
            if self._invert:
                value = 1. - value
            period_changed = (cycle_time is not None
                               and cycle_time != self._cycle_time)
            if period_changed:
                self._cycle_time = cycle_time
                self._write_period(cycle_time)  # 缓存 F0 (period), 不单独发
            # PWM_DUTY[n] (period tick 0..period, 与固件 counter 同单位)
            v = int(max(0., min(1., value)) * self._period_ticks() + 0.5)
            self._expander.set_register(self._duty_key, v)  # 缓存 F1 (duty)
            if period_changed:
                # period+duty 都变: 一次 32-bit 写 F0[n]+F1[n] (原子, 省一次 SPI 事务)
                self._expander.send_register_32(self._period_key, print_time)
            else:
                # 仅 duty 变: 16-bit 写 F1[n]
                self._expander._defer_write(self._duty_key, print_time)
        else:
            # 数字模式时间比例调功 : 0<duty<1 经 delta-sigma 调制 (每
            # _pwm_tick 输出 0/1, 平均功率==duty), 0/满功率直接开关零额外流量.
            # _apply_digital 内部处理 invert. 原版 value>=0.5 阈值把 PID 连续输出
            # 量化成开关 -> 极限环振荡 (幅度 ≈ 死区 x 升温速率), 此版修复.
            if value <= 0.:
                self._mod_duty = 0.
                self._mod_stop(print_time, off=True)
            else:
                self._mod_duty = max(0., min(1., value))
                if self._mod_duty >= 1. and not self._mod_last_out:
                    # 满功率: 立即开, 不等下个 tick (升温段不被调制延迟).
                    # 坞内热端功率分配:须先申请名额; 没有余量时不硬开,
                    # 留给调制 tick 去申请 (未获名额不记欠账, 见 _modulator_tick).
                    if (self._budget_watts is None
                            or self._expander._power_budget.request(
                                self, print_time)):
                        self._apply_digital(1, print_time)
                        self._mod_last_out = True
                    self._mod_acc = 0.
                self._mod_start()
            if self._watchdog_timer:
                self._arm_watchdog(print_time)


# ============================================================================
# ADC (主机侧轮询, STC8H 小板执行采样)
# ============================================================================
class SPIStcIO_adc(object):
    """
    ADC 引脚 - 主机侧轮询, STC8H 12-bit 采样

    * 引脚 0..11 任意可配 (setup_pin 不校验能力, 12~15 因 F1 槽位混叠被拒; 小板
      "真 IO"硬件参考 PIN_0,2~8), 引脚到 STC8H ADC 通道的映射由小板固件负责
    * 可用于加热器温度传感器 (extruder / heater_bed 的 sensor_pin):
      通过主机侧范围检查复刻 MCU 的 range_check_count 行为 —— 越界/断链/读失败
      (带 1s 启动预热 ADC_RANGE_WARMUP + 异常宽限 ADC_ABNORMAL_DELAY, ; 10s->40s 盖住换头重试链)
      连续 range_check_count 次, 主机 invoke_async_shutdown 关停加热器.
    * 注意: 主机侧范围检查只能保护"主机仍在运行且能读到值"; 若 MCU<->STC32G
      SPI 链路掉线导致读不到值, 应配合 digital_out 加热器引脚的主机侧看门狗
      (max_duration) 兜底, 或由 STC32G 固件侧 SPI 超时安全态保护.
    * 实现 Klipper MCU_adc 兼容接口, 但采样逻辑在主机侧运行.
    """

    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self.ch = ch
        self.pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._pin = pin_params['pin']
        self._adc_max = expander._adc_max
        self._printer = expander._printer

        self._callback = None
        self._min_sample = 0.
        self._max_sample = 1.
        self._sample_time = 0.
        self._sample_count = 1
        self._report_time = 0.
        self._range_check_count = 0
        self._last_state = (0., 0.)
        self._has_valid_sample = False  # 曾读到 raw>0 (从机真实采样); False=启动竞态, raw==0 喂 -200 而非 0->高温
        self._invalid_count = 0        # 越界计数 (日志用)
        self._range_fault_count = 0    # 连续越界计数 (停机用)
        self._fault_triggered = False  # 已触发停机, 避免重复
        self._warmup_end = -1.0        # range-check 启动预热截止 (print_time); <0 尚未首次采样
        self._abnormal_since = None    # 持续异常锚点 (断链/raw==0/读失败共用, print_time);
                                       # None=正常; 超过 ADC_ABNORMAL_DELAY 才喂异常值/计故障
        # 链路看门狗联锁用 (不改显示行为):
        self._open_fullscale_since = None  # 开路方向满量程锚点 (print_time); 链路正常但
                                           # raw 持续 >= 阈值 (热敏开路/接触不良) 时锚定,
                                           # 采样回阈值内即清; 跨链路抖动不重计 (持续开路
                                           # 检测不被断链打断重启)
        self._abnormal_source = None   # 当前异常种类: 'openwire'(断链)/'readfault'(SPI读失败)
                                       # /'zero'(raw==0)/None(正常); get_open_circuit 分类用
        # 跳变护栏状态: _jump_last_raw 只记已采纳的末次 raw (异常分支不更新);
        # _jump_pending_raw/_jump_count 为疑似跳变的确认进度 (连续 ADC_JUMP_CONFIRM 次一致)
        self._jump_last_raw = None
        self._jump_pending_raw = None
        self._jump_count = 0
        # 跳变采纳回滚 + 毒值隔离: _jump_adopted_at/_jump_prev_value/
        # _jump_prev_raw = 跳变确认采纳的回滚登记 (采纳后短窗内异常则回滚, 见
        # _rollback_jump_adopt); _jump_quarantine_raw/_jump_quarantine_until =
        # 回滚后错值电平隔离窗 (窗内落回该电平的采样不采纳, 滚动续期)
        self._jump_adopted_at = None
        self._jump_prev_value = None
        self._jump_prev_raw = None
        self._jump_quarantine_raw = None
        self._jump_quarantine_until = 0.
        self._window_hold = False  # 非加热器 ADC: 正处于换接窗口的沿用状态 (日志只记一次)
        # 本通道轮询周期 (分组轮询): 默认 = 扩展器 adc_poll_period, setup_adc_sample
        # 可收紧到 max(ADC_POLL_MIN, min(adc_poll_period, report_time)), 只作用于本通道.
        # _next_due: 下次到期时刻 (reactor monotonic), 0 = 立即到期 (首次轮询即采样).
        self._poll_period = self._expander._adc_poll_period
        self._next_due = 0.

        # ADC 使能, DIR=1 输入, 关上拉/PWM
        self._expander.set_bits_in_register((ch, REG_ADC_EN), self._bitmask)
        self._expander.set_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PULLUP), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PWM_EN), self._bitmask)

        self._expander.register_adc_channel(self)

    def get_mcu(self):
        return self._mcu

    def setup_adc_sample(self, report_time, sample_time=0., sample_count=1,
                         batch_num=1, minval=0., maxval=1.,
                         range_check_count=0):
        # range_check_count>0 表示该 ADC 做加热器温度监测: 主机侧范围检查会在
        # 连续越界 range_check_count 次时 invoke_async_shutdown 关停加热器.
        self._report_time = report_time
        self._sample_time = sample_time
        self._sample_count = max(1, sample_count)
        self._min_sample = minval
        self._max_sample = maxval
        self._range_check_count = range_check_count
        # 时基修正: report_time 此前存而不用 (实际按 adc_poll_period 走) ->
        # [gcode_button] analog 请求 10ms 却按 300ms 采样. 现收紧本通道自己的
        # 轮询周期到 max(ADC_POLL_MIN, min(配置, report_time)) -- 分组轮询,
        # 只加速本通道不拖累其他通道, 见 SPIStcIO._tighten_adc_poll_period.
        self._expander._tighten_adc_poll_period(self, report_time)

    def setup_adc_callback(self, callback):
        self._callback = callback

    def get_last_value(self):
        return self._last_state

    def get_report_time_delta(self):
        """主机轮询型 ADC 的等效报告周期 (调用方: 扩展器 handle_connect 给 Heater
        补 pwm_delay): 采样到手即新鲜, 只需覆盖轮询周期, 原生 REPORT_TIME(0.3s) 对
        主机轮询是纯执行死区 (直接放大数字模式调功的振荡幅度). 下限 0.1s: 与调制
        tick (MOD_TICK_MIN) 同量级, 再小无意义."""
        return max(0.100, self._poll_period)

    def _arm_warmup(self, eventtime):
        """首次 ADC 活动时锚定 range-check 预热截止时刻 (print_time + ADC_RANGE_WARMUP).
        锚定在首次采样而非首次故障: 真实运行中故障不受预热延迟影响. process_sample 与
        _note_fault (read_fault 先于首次 sample 时) 均调用, 幂等."""
        if self._warmup_end < 0.0:
            self._warmup_end = eventtime + ADC_RANGE_WARMUP

    def _in_abnormal_grace(self, eventtime):
        """异常宽限期判定: 断链 / raw==0 / SPI 读失败首次出现锚定 _abnormal_since,
        持续 < 宽限返回 True (期间沿用末次数据, 不喂异常值不计故障).
        三种异常共用一个锚点 (同一"无有效数据"状态, 链路抖动时可交错出现); 正常采样
        (process_sample raw>0) 清锚点, 下次异常重新计时.
        宽限时长按通道区分 : 换接窗口内的通道用 ADC_SWITCH_HOLD (盖住重新
        抓放的重试链), 其余用 adc_abnormal_delay (意外断链尽快如实显示)."""
        if self._abnormal_since is None:
            self._abnormal_since = eventtime
        return (eventtime - self._abnormal_since
                < self._expander._abnormal_delay(self.ch))

    def _hold_value(self):
        """异常期喂 callback 的"沿用值": 有过真实采样用末次真实温度; 否则 -200 方向
        (1.0, 非 0.0 -> 温度表外推 1800° 高温误显)."""
        return self._last_state[1] if self._has_valid_sample else 1.0

    def _hold_in_window(self, eventtime):
        """非加热器 ADC 换接窗口内沿用末次值: 采样一个都不采纳 (触点弹跳的错值 /
        影子未刷新的 0 都进不来), 每轮照喂末次值保持读数新鲜 -- 断料传感器不会因
        错值判缺料, 模拟按键不会误触发. 窗口结束后新读数须过跳变护栏 (连续
        ADC_JUMP_CONFIRM 次一致) 才替换沿用值."""
        if not self._window_hold:
            self._window_hold = True
            logging.info(
                "spi_stc_io ADC P%d.%d 换接窗口内沿用末次值 %.4f (非加热器 ADC)",
                self.ch, self.pin_num, self._last_state[1])
        self._last_state = (eventtime, self._last_state[1])
        if self._callback is not None:
            self._callback([(eventtime, self._last_state[1])])

    def _rollback_jump_adopt(self, eventtime):
        """跳变采纳回滚: 异常 (断链/raw==0/读失败) 落在跳变确认采纳后短窗内
        (max(ADC_JUMP_ROLLBACK, 3x 本通道轮询周期)) = 采纳值是触点未稳的持续错值
        (见 ADC_JUMP_ROLLBACK 注释), 回滚显示值与末次采纳 raw 到跳变前水平, 并把
        错值电平隔离 ADC_JUMP_QUARANTINE 秒 (隔离窗内落回该电平的采样不采纳,
        滚动续期 -- 间歇复发不重进宽限锚点). 只动显示层与护栏状态, 不动
        _abnormal_since/_has_valid_sample (宽限语义原样); 触点真恢复后正常采样
        自然重新采纳真实值."""
        # 隔离窗滚动续期 (异常事件侧): 断链/读失败间歇复发期间隔离窗不过期 --
        # 否则窗一过, 错值电平被护栏重新确认采纳 (2026-11-24 案即"健康帧+异常帧"
        # 交错), verify_heater 在看门狗清目标之前杀机. 链路真稳定 (连续
        # ADC_JUMP_QUARANTINE 秒无异常且无错值帧) 隔离才解除.
        if (self._jump_quarantine_raw is not None
                and eventtime < self._jump_quarantine_until):
            self._jump_quarantine_until = eventtime + ADC_JUMP_QUARANTINE
        if self._jump_adopted_at is None:
            return
        window = max(ADC_JUMP_ROLLBACK, 3.0 * self._poll_period)
        if eventtime - self._jump_adopted_at < window:
            poison_raw = self._jump_last_raw
            logging.warning(
                "spi_stc_io ADC P%d.%d 跳变采纳后 %.2fs 内出现异常, 回滚显示值 "
                "%.3f -> %.3f 并隔离错值电平 raw=%d (%.1fs, 触点未稳)",
                self.ch, self.pin_num, eventtime - self._jump_adopted_at,
                self._last_state[1], self._jump_prev_value,
                poison_raw, ADC_JUMP_QUARANTINE)
            self._jump_quarantine_raw = poison_raw
            self._jump_quarantine_until = eventtime + ADC_JUMP_QUARANTINE
            self._jump_last_raw = self._jump_prev_raw
            self._last_state = (eventtime, self._jump_prev_value)
        self._jump_adopted_at = None
        self._jump_prev_value = None
        self._jump_prev_raw = None

    def _note_fault(self, eventtime, value, raw, is_read_fault=False):
        """记录一次越界/读失败, 达到 range_check_count 则主机停机.

        启动预热期内 (ADC_RANGE_WARMUP) 不累计: 从机 adc_val 上电为 0, 首帧轮询可能跑
        在从机首次采样之前, 0 是启动竞态非真故障. 预热过期后恢复正常计数."""
        if not self._range_check_count or self._fault_triggered:
            return
        self._arm_warmup(eventtime)
        if eventtime < self._warmup_end:
            return  # 启动竞态: 从机尚未产出有效采样, 不计故障
        self._range_fault_count += 1
        if self._range_fault_count >= self._range_check_count:
            self._fault_triggered = True
            self._printer.invoke_async_shutdown(
                "spi_stc_io ADC P%d.%d out of range / read fault: %d "
                "consecutive (range_check_count=%d, value=%.3f, "
                "min=%.3f max=%.3f)" % (
                    self.ch, self.pin_num,
                    self._range_fault_count, self._range_check_count,
                    value, self._min_sample, self._max_sample))

    def process_sample(self, eventtime, raw):
        """由主类 _adc_poll_event 调用. raw: 0..adc_max"""
        self._arm_warmup(eventtime)
        # 非加热器 ADC (range_check_count=0) 在换接窗口内: 该通道的小板正被拔插, 读到的
        # 什么都不可信 -- 沿用窗口前的末次值, 见 _hold_in_window. 加热器 ADC 不走这里
        # (它有自己的宽限 / 跳变确认 / 回滚隔离, 窗口内一致的真实读数照常采纳).
        if not self._range_check_count:
            if self._expander._in_switch_window(self.ch):
                self._hold_in_window(eventtime)
                return
            self._window_hold = False
        # 加热器温度 ADC (range_check_count>0): raw==0 且 STATUS 正常 (非 STATUS_LINK_LOST
        # 主动断连) = 启动竞态 (从机刚上电 adc_val=0 未采样) / 恢复窗口 (影子未刷新) / 热敏短路.
        # 异常宽限 : 有有效采样时 raw==0 先沿用末次真实温度 ADC_ABNORMAL_DELAY (40s),
        # 持续超时才喂真实 0.0 (短路=高温方向) 并计 range fault -- 恢复窗口/链路抖动宽限期内
        # 恢复不误显高温不误停机, 真短路宽限+range_check_count 次采样后停机 (期间从机本地
        # adc_val 的 heater_overtemp_off 兜底). 无有效采样 (启动竞态): 无末次可沿用, 立即
        # 喂 -200 (1.0, 断线方向) -- 非 0.0 (0->高温 1800+ 显示且可能触发 max_temp).
        # master 几轮 FT_POLL 刷新 adc_val 后自动喂真实值.
        # 非加热器 ADC (range_check_count=0): 0 是有效读数, 正常处理.
        if raw == 0 and self._range_check_count:
            self._rollback_jump_adopt(eventtime)  # 采纳后短窗内 raw==0 = 触点未稳
            self._invalid_count = 0
            self._range_fault_count = 0
            self._abnormal_source = 'zero'  # raw==0 异常源 (get_open_circuit 判 None)
            if not self._has_valid_sample:
                # 启动竞态 (从机尚未采样): -200 (非 0.0->1800+)
                cb_value = 1.0
            elif self._in_abnormal_grace(eventtime):
                # 宽限期内 (<40s): 沿用末次真实温度, 不计故障
                cb_value = self._last_state[1]
            else:
                # raw==0 持续超宽限: 真异常 (NTC 短路 GND / 影子死零), 喂真实 0.0
                # (短路=高温方向) 并计故障, 达 range_check_count 次停机
                cb_value = 0.0
                self._note_fault(eventtime, 0.0, raw)
                if self._range_fault_count == 1:
                    # 首次计入: 提示宽限已过 (后续轮询不重复刷)
                    logging.warning(
                        "spi_stc_io ADC P%d.%d raw==0 持续超 %.1fs, 喂 0.0 "
                        "(短路=高温方向) 并计故障 (min=%.3f max=%.3f)",
                        self.ch, self.pin_num,
                        self._expander._abnormal_delay(self.ch),
                        self._min_sample, self._max_sample)
            self._last_state = (eventtime, self._last_state[1])  # value 保留末次真实温度
            if self._callback is not None:
                self._callback([(eventtime, cb_value)])
            return
        value = raw / self._adc_max
        # 跳变护栏 (所有 ADC): 量程内但较末次采纳值单周期跳变超限的样本
        # 先不采纳 -- 2026-11-15 23:09 实机放回 T0 瞬间触点弹跳 149.1°C 即由此进门,
        # 成为异常宽限"沿用末次真实温度"的毒锚点, verify_heater 2s 杀机. 疑似样本
        # 连续 ADC_JUMP_CONFIRM 次一致才采纳 (真实水平变化, 0.2s 内跟上); 不一致则
        # 重置疑似值继续沿用末次真实温度 (持续乱跳永不喂毒). 期间不改任何锚点/末次值
        # (_has_valid_sample/_abnormal_since 均不动: 后续若真断链, openwire/read_fault
        # 宽限从既有锚点继续, 与护栏前语义一致). 首个采样 (_jump_last_raw None) 不护栏:
        # 含落座触点从开路/断链回真实值的合法大跳变.
        # 非加热器 ADC 同样过本护栏 (V1.9.4): 断料传感器 / 模拟按键等原本单帧错值
        # 即采纳 (ADC 型断料传感器连续 3 帧带外即判缺料). 真实电平变化是持续的,
        # 最多晚一个轮询周期采纳. 回滚 / 毒值隔离仍只对加热器 ADC (依赖其异常宽限).
        if (self._jump_last_raw is not None
                and abs(raw - self._jump_last_raw) > ADC_JUMP_MAX_RAW):
            if (self._jump_pending_raw is not None
                    and abs(raw - self._jump_pending_raw) <= ADC_JUMP_MAX_RAW):
                self._jump_count += 1
            else:
                self._jump_pending_raw = raw
                self._jump_count = 1
            if self._jump_count < ADC_JUMP_CONFIRM:
                self._last_state = (eventtime, self._last_state[1])
                if self._callback is not None:
                    self._callback([(eventtime, self._last_state[1])])
                return
            # 连续一致: 是真实水平变化 (含开路 4095), 走正常路径采纳
            jump_adopted = True
        else:
            jump_adopted = False
        # 毒值电平隔离: 回滚后隔离窗内落回被隔离电平 (±ADC_JUMP_MAX_RAW)
        # 的采样不采纳 -- 触点间歇复发的错值 (见 ADC_JUMP_ROLLBACK 注释). 沿用回滚
        # 值, 不清异常锚点 (间歇复发不重置 40s 宽限, 看门狗才赶得及在 -200 喂入前
        # 清目标), 窗口滚动续期 (持续复发持续隔离). 其他电平 (触点真恢复/真实降温)
        # 照常走下方正常路径, 隔离随首个正常采纳解除.
        if (self._jump_quarantine_raw is not None
                and eventtime < self._jump_quarantine_until
                and abs(raw - self._jump_quarantine_raw)
                    <= ADC_JUMP_MAX_RAW):
            self._jump_quarantine_until = eventtime + ADC_JUMP_QUARANTINE
            self._last_state = (eventtime, self._last_state[1])
            if self._callback is not None:
                self._callback([(eventtime, self._last_state[1])])
            return
        # 回滚登记: 跳变确认采纳 -> 记跳变前显示值/raw (短窗内异常则回滚);
        # 正常采样 -> 清登记与隔离窗 (电平已被持续正常采样坐实). 登记须在
        # _jump_last_raw 覆盖前完成 (prev_raw = 跳变前末次采纳 raw).
        if self._range_check_count:
            if jump_adopted:
                self._jump_adopted_at = eventtime
                self._jump_prev_value = self._last_state[1]
                self._jump_prev_raw = self._jump_last_raw
            else:
                self._jump_adopted_at = None
                self._jump_prev_value = None
                self._jump_prev_raw = None
                self._jump_quarantine_raw = None
                self._jump_quarantine_until = 0.
        self._jump_last_raw = raw
        self._jump_pending_raw = None
        self._jump_count = 0
        self._has_valid_sample = True  # raw>0 = 从机真实采样
        self._abnormal_since = None    # 恢复正常: 清异常锚点 (下次异常重计宽限)
        self._abnormal_source = None   # 正常采样清异常源标记
        # 开路方向满量程锚点 (联锁判定, 不改显示: 满量程照旧外推 ~-109°C):
        # 合法 NTC 读数不会持续在阈值上 (Generic 3950 + 4700 上拉下 0.998 ≈ -90°C
        # 以下区间), 达到即视为热敏开路/接触不良. 只对加热器传感器 (range_check_count)
        # 锚定 -- 按钮等非加热 ADC 满量程可能是合法电平.
        if (self._range_check_count
                and value >= self._expander._wd_open_threshold):
            if self._open_fullscale_since is None:
                self._open_fullscale_since = eventtime
        else:
            self._open_fullscale_since = None
        cb_value = value
        if value < self._min_sample or value > self._max_sample:
            self._invalid_count += 1
            if self._invalid_count == 1 or self._invalid_count % 50 == 0:
                logging.warning(
                    "spi_stc_io ADC P%d.%d out of range: "
                    "%.3f (min=%.3f max=%.3f, raw=%d, count=%d)",
                    self.ch, self.pin_num, value,
                    self._min_sample, self._max_sample, raw, self._invalid_count)
            self._note_fault(eventtime, value, raw)
        else:
            self._invalid_count = 0
            self._range_fault_count = 0  # 恢复在范围内, 复位故障计数
        self._last_state = (eventtime, cb_value)
        if self._callback is not None:
            self._callback([(eventtime, cb_value)])

    def process_openwire(self, eventtime):
        """断线/失联 (STATUS_LINK_LOST): master on_rsp_timeout 已将 adc_val 影子清 0.
        NTC 接 GND 拓扑下断线 (开路) 方向 = -200° (cb_value=1.0). 用户要求: 小板断连 +
        ADC=0 -> 显示 -200 -- 加异常宽限: 断链持续超 ADC_ABNORMAL_DELAY (40s)
        才喂 -200, 期间沿用末次真实温度 (链路抖动不误显断线温度); 复位越界/故障计数
        (断线非越界故障, 不计停机); 更新 _last_state 保持传感器新鲜 (避免 get_temp 因
        QUELL_STALE_TIME 返回 0). 加热棒由从机 heater_safety_off (链路掉线) /
        heater_overtemp_off (ADC<90) 强制关断兜底, 不会误开热. 恢复后 ADC 回真实值,
        process_sample 自动续采 (自动恢复温度). 实机 verify_heater 配了 max_error: -200
        会在 ~1s 内累计满触发 "not heating at expected rate" 关机, 所以换接窗口内
        的宽限必须盖住重新抓放的重试过程.
        注意: _last_state 只刷新时间戳不覆盖 value (保留断连前真实末次), 供恢复窗口
        (status OK, raw==0) process_sample 喂末次温度 (用户要求: 恢复->末次温度)."""
        self._arm_warmup(eventtime)
        self._rollback_jump_adopt(eventtime)  # 采纳后短窗内断链 = 触点未稳
        self._invalid_count = 0
        self._range_fault_count = 0
        # 断链异常源标记; 满量程锚点保留 (热敏开路不因链路抖动重计持续时长)
        self._abnormal_source = 'openwire'
        if self._range_check_count:
            if self._in_abnormal_grace(eventtime):
                # 宽限期内 (<40s): 沿用末次真实温度, 不喂 -200 (链路抖动不误显)
                cb_value = self._hold_value()
            else:
                cb_value = 1.0  # 断链持续超宽限: 断线方向 -200° (喂 callback 显示)
        else:
            cb_value = self._last_state[1]  # 非加热器 ADC: 保留末次值
        self._last_state = (eventtime, self._last_state[1])  # 时间戳刷新, value 保留末次
        if self._callback is not None:
            self._callback([(eventtime, cb_value)])

    def process_read_fault(self, eventtime):
        """SPI 读 ADC 失败 (host<->master 链路故障 = 运行中断链): 读不到值. 用户要求:
        运行中断链 -> 显示上次温度. 喂末次值保持传感器新鲜 (避免 get_temp 返回 0).
        加异常宽限: 读失败持续超 ADC_ABNORMAL_DELAY (40s) 才计 range fault
        (链路抖动不误停机; 持续失败达 range_check_count 仍停机 -- 安全兜底), 重新连接后
        自动恢复. 加热棒由 master spi_watchdog (2s 无 host 通信) 关断兜底."""
        self._arm_warmup(eventtime)
        self._rollback_jump_adopt(eventtime)  # 采纳后短窗内读失败 = 触点未稳
        self._abnormal_source = 'readfault'  # SPI 读失败异常源标记
        if self._range_check_count and not self._fault_triggered:
            # 加热器 ADC: 喂末次温度 (显示上次温度, 传感器新鲜)
            cb_value = self._hold_value()
            self._last_state = (eventtime, self._last_state[1])
            if self._callback is not None:
                self._callback([(eventtime, cb_value)])
            if self._in_abnormal_grace(eventtime):
                self._range_fault_count = 0  # 宽限期内 (<40s): 不计故障
            else:
                self._note_fault(eventtime, -1.0, -1, is_read_fault=True)
        # 非加热器 ADC: 原行为 (不计故障不喂)

    def get_open_circuit(self, print_time):
        """链路看门狗联锁判定: 返回 (kind, 持续时长) 或 None (正常).

        * 'fullscale': 链路正常但采样持续开路方向满量程 (raw>=阈值) -- **联锁主
          目标**: 从机 heater_overtemp_off 只防高温方向 (ADC<90), min_temp 堵不住
          换接期合法低温显示, 这是唯一无固件保护的失控路径 (PID 满功率加热).
        * 'openwire' / 'readfault': 断链/读失败超宽限 (从机 heater_safety_off /
          master spi_watchdog 已强制关断, 此处仅纵深防御暴露状态).
        * 'zero' (短路高温方向): 由 max_temp / range-check 停机保护, 返回 None.
        print_time 为 print_time 域 (与 _open_fullscale_since/_abnormal_since 同域)."""
        if self._open_fullscale_since is not None:
            return 'fullscale', print_time - self._open_fullscale_since
        if (self._abnormal_source is None
                or self._abnormal_source == 'zero'
                or self._abnormal_since is None):
            return None
        if (print_time - self._abnormal_since
                < self._expander._abnormal_delay(self.ch)):
            return None  # 宽限期内: 可能只是链路抖动, 异常未坐实
        return self._abnormal_source, print_time - self._abnormal_since

    def get_link_lost_duration(self, print_time):
        """断链/读失败持续时长 (print_time 域, **不受宽限门控**): abnormal
        源为 openwire/readfault 且已锚定时返回持续时长, 否则 None. 供
        _link_target_guard 在宽限到期 (喂 -200 撞 verify_heater) **之前**提前清
        非活动工具的加热目标 (提前量 LINK_TARGET_CLEAR_LEAD). 毒值隔离窗内的间歇
        错值采样不清锚点 (见 process_sample), 断续复发也会持续计时."""
        if (self._abnormal_source in ('openwire', 'readfault')
                and self._abnormal_since is not None):
            return print_time - self._abnormal_since
        return None


# ============================================================================
# G-code 查询命令 (单例 - 所有 spi_stc_io 实例共用)
# ============================================================================
class SPIStcIOQuery:
    def __init__(self, printer):
        self._printer = printer
        # STC_IO_PERF 频率计算用: 上次 loopCount / 时刻
        self._last_perf_loopcnt = None
        self._last_perf_mono = None
        self._printer.register_event_handler(
            "klippy:connect", self._handle_connect)

    def _handle_connect(self):
        gcode = self._printer.lookup_object("gcode")
        gcode.register_command("STC_IO_READ", self.cmd_STC_IO_READ,
                               desc=self.cmd_STC_IO_READ_help)
        gcode.register_command("STC_IO_READ_RAW",
                               self.cmd_STC_IO_READ_RAW,
                               desc=self.cmd_STC_IO_READ_RAW_help)
        gcode.register_command("STC_IO_REG_TEST",
                               self.cmd_STC_IO_REG_TEST,
                               desc=self.cmd_STC_IO_REG_TEST_help)
        gcode.register_command("STC_IO_SPI_TEST",
                               self.cmd_STC_IO_SPI_TEST,
                               desc=self.cmd_STC_IO_SPI_TEST_help)
        gcode.register_command("STC_IO_PERF",
                               self.cmd_STC_IO_PERF,
                               desc=self.cmd_STC_IO_PERF_help)
        gcode.register_command("STC_IO_ADC",
                               self.cmd_STC_IO_ADC,
                               desc=self.cmd_STC_IO_ADC_help)
        gcode.register_command("STC_IO_ADC_EN",
                               self.cmd_STC_IO_ADC_EN,
                               desc=self.cmd_STC_IO_ADC_EN_help)
        gcode.register_command("STC_IO_STATS",
                               self.cmd_STC_IO_STATS,
                               desc=self.cmd_STC_IO_STATS_help)
        gcode.register_command("STC_IO_API_STATS",
                               self.cmd_STC_IO_API_STATS,
                               desc=self.cmd_STC_IO_API_STATS_help)
        gcode.register_command("STC_IO_VERSION",
                               self.cmd_STC_IO_VERSION,
                               desc=self.cmd_STC_IO_VERSION_help)
        gcode.register_command("STC_IO_SET_ACTIVE",
                               self.cmd_STC_IO_SET_ACTIVE,
                               desc=self.cmd_STC_IO_SET_ACTIVE_help)
        gcode.register_command("STC_IO_SUSPEND",
                               self.cmd_STC_IO_SUSPEND,
                               desc=self.cmd_STC_IO_SUSPEND_help)
        gcode.register_command("STC_IO_WAIT_LINK",
                               self.cmd_STC_IO_WAIT_LINK,
                               desc=self.cmd_STC_IO_WAIT_LINK_help)
        gcode.register_command("STC_IO_WATCHDOG", self.cmd_STC_IO_WATCHDOG,
                               desc=self.cmd_STC_IO_WATCHDOG_help)
        gcode.register_command("STC_IO_LED",
                               self.cmd_STC_IO_LED,
                               desc=self.cmd_STC_IO_LED_help)
        gcode.register_command("STC_IO_LED_MODE",
                               self.cmd_STC_IO_LED_MODE,
                               desc=self.cmd_STC_IO_LED_MODE_help)

    def _get_expanders(self):
        result = {}
        for name, obj in self._printer.lookup_objects("spi_stc_io"):
            parts = name.split()
            if len(parts) == 2 and isinstance(obj, SPIStcIO):
                result[parts[1]] = obj
        return result

    def _get_expander(self, gcmd):
        expanders = self._get_expanders()
        expander_name = gcmd.get('EXPANDER', None)
        if expander_name is None and len(expanders) == 1:
            expander_name = list(expanders.keys())[0]
        if expander_name not in expanders:
            raise gcmd.error("Unknown expander '%s'. Available: %s"
                             % (expander_name,
                                ', '.join(expanders.keys()) or '<none>'))
        return expander_name, expanders[expander_name]

    def _parse_channel(self, gcmd):
        """解析 CHANNEL=<P0..P10|0..10> -> ch"""
        ch_str = gcmd.get('CHANNEL')
        if ch_str is None:
            raise gcmd.error("Missing parameter 'CHANNEL'")
        ch_str = ch_str.strip()
        if ch_str[:1].upper() == 'P':
            # P0..P10 (P + 通道号, 通道号 = SPI CH 字节 = P 号)
            try:
                ch = int(ch_str[1:], 0)
            except ValueError:
                raise gcmd.error("Invalid CHANNEL '%s' (expect P0..P10 or 0..10)"
                                 % ch_str)
        else:
            try:
                ch = int(ch_str, 0)
            except ValueError:
                raise gcmd.error("Invalid CHANNEL '%s' (expect P0..P10 or 0..10)"
                                 % ch_str)
        if ch < 0 or ch >= NUM_CHANNELS:
            raise gcmd.error("CHANNEL out of range (0-%d)" % (NUM_CHANNELS - 1))
        return ch

    def _parse_channel_pin(self, gcmd, max_pin, default_pin=None,
                           fixed_ch=None):
        """解析带引脚命令的 PIN 参数 -> (ch, pin).

        统一写法 PIN=P<通道>.<引脚号> (如 PIN=P4.10): 通道与引脚合在一起写, 不必再给
        CHANNEL. 兼容旧写法 CHANNEL=P4 PIN=10 (两者同给时 CHANNEL 须与 PIN 的通道一致).
        PIN 省略时取 default_pin, 此时须给 CHANNEL. 命令只作用于单一通道时传
        fixed_ch, 此时 PIN 也可只写引脚号 (通道取 fixed_ch)."""
        pin_str = gcmd.get('PIN', None)
        if pin_str is not None:
            pin_str = pin_str.strip()
        has_channel = gcmd.get('CHANNEL', None) is not None
        pin = default_pin
        if pin_str is not None and '.' in pin_str:
            # 统一写法: PIN=P<通道>.<引脚号>
            try:
                ch, pin = _parse_pin_name(pin_str.upper())
            except pins.error as e:
                raise gcmd.error(str(e))
            if has_channel and self._parse_channel(gcmd) != ch:
                raise gcmd.error(
                    "CHANNEL '%s' conflicts with PIN '%s' (channel P%d) - "
                    "drop CHANNEL" % (gcmd.get('CHANNEL').strip(), pin_str, ch))
        elif has_channel:
            # 旧写法: CHANNEL=P4 PIN=10
            ch = self._parse_channel(gcmd)
        elif pin_str is not None and fixed_ch is not None:
            ch = fixed_ch
        elif pin_str is not None:
            raise gcmd.error(
                "PIN '%s' needs CHANNEL=P<通道>, or use PIN=P<通道>.<引脚> "
                "(e.g. PIN=P4.10)" % pin_str)
        elif pin is None:
            raise gcmd.error(
                "Missing parameter 'PIN' (e.g. PIN=P4.10)")
        else:
            raise gcmd.error("Missing parameter 'CHANNEL'")
        if pin_str is not None and '.' not in pin_str:
            try:
                pin = int(pin_str)
            except ValueError:
                raise gcmd.error(
                    "Invalid PIN '%s' - expect P<0..%d>.<0..%d> (e.g. P4.10)"
                    % (pin_str, NUM_CHANNELS - 1, IO_PER_CHANNEL - 1))
        if pin < 0 or pin > max_pin:
            raise gcmd.error("PIN P%d.%d out of range (P%d.0-P%d.%d)"
                             % (ch, pin, ch, ch, max_pin))
        return ch, pin

    def _format_bytes(self, data):
        return ' '.join(['0x%02X' % (b & 0xFF) for b in data])

    def _write_readback(self, expander, ch, reg, value):
        key = (ch, reg)
        expander.set_register(key, value)
        expander.send_register_now(key)
        return expander.read_register_with_status(key)

    cmd_STC_IO_READ_help = (
        "读取 spi_stc_io 扩展器某通道方向/输出/输入寄存器状态 "
        "(REG=INPUT|DATA|DIR, 可组合, 默认 INPUT)")

    def cmd_STC_IO_READ(self, gcmd):
        """用法: STC_IO_READ [EXPANDER=<名称>] PIN=<P0..P10>.<0..15>
                   [REG=INPUT|DATA|DIR|...] [QUIET=0|1] [SETTLE=<秒>]
                   或读整通道: CHANNEL=<P0..P10|0..10> [PIN=ALL]
                   (兼容旧写法 CHANNEL=<P4> PIN=<10>)

        REG 选择打印哪些 16 位寄存器 (默认 INPUT, 可用 | 组合多个):
          INPUT  输入寄存器 (0x04, 只读; 输出脚被固件跳过故恒 0)
          DATA   输出数据寄存器 (0x02; SET_PIN 写的就是它, 主控影子缓存)
          DIR    方向寄存器 (0x01; bit=1 输入, bit=0 输出)
        例: REG=DIR|DATA|INPUT 一条命令看全 (方向+输出缓存+输入状态)

        QUIET=1 抑制全部回显 (寄存器照读, 链路镜像照刷新), 供宏内静默探测用.
        SETTLE 读前先 reactor.pause 让出 <秒> (默认 0 不等): 用于刚 STC_IO_SUSPEND
          ENABLE=0 / SET_ACTIVE 恢复轮询的通道, 等固件毫秒级探活完成再读, 保证
          STATUS 反映的是恢复后真实链路状态而非挂起残留的 link_lost=1.
        """
        expander_name, expander = self._get_expander(gcmd)
        # 解析引脚: 单脚 PIN=P<通道>.<引脚号>; 整通道 (PIN 省略或 ALL) 须给 CHANNEL
        pin_str = gcmd.get('PIN', None)
        if pin_str is None or pin_str.strip().upper() == 'ALL':
            ch = self._parse_channel(gcmd)
            pin_iter = range(IO_PER_CHANNEL)
        else:
            ch, pin_num = self._parse_channel_pin(gcmd, IO_PER_CHANNEL - 1)
            pin_iter = [pin_num]
        quiet = gcmd.get_int('QUIET', 0, minval=0, maxval=1) == 1
        settle = gcmd.get_float('SETTLE', 0., minval=0., maxval=5.)
        if settle > 0.:
            reactor = self._printer.get_reactor()
            reactor.pause(reactor.monotonic() + settle)

        # 解析 REG: DIR / DATA / INPUT 任意组合. 默认 INPUT
        reg_str = gcmd.get('REG', 'INPUT').upper()
        wanted = set()
        for tok in reg_str.split('|'):
            tok = tok.strip()
            if tok in ('DIR', 'DATA', 'INPUT'):
                wanted.add(tok)
            elif tok:
                raise gcmd.error(
                    "REG '%s' invalid - expect DIR/DATA/INPUT (e.g. DIR|DATA|INPUT)"
                    % reg_str)
        if not wanted:
            raise gcmd.error("REG '%s' empty" % reg_str)

        # 按需读寄存器并打摘要行 (顺序固定 DIR -> DATA -> INPUT)
        vals = {}  # name -> (value, status)
        for name, reg in (('DIR', REG_DIR), ('DATA', REG_DATA), ('INPUT', REG_INPUT)):
            if name in wanted:
                v, st = expander.read_register_with_status((ch, reg))
                vals[name] = (v, st)
                if not quiet:
                    gcmd.respond_info(
                        "spi_stc_io '%s' P%d_%s: 0x%04X  STATUS: 0x%02X"
                        % (expander_name, ch, name, v, st))

        if quiet:
            return
        # per-pin 展开:
        #  单寄存器: 沿用原格式无前缀 (P3.0: HIGH/LOW; DIR 用 IN/OUT)
        #  多寄存器: 并排带前缀 (DIR=OUT DATA=HIGH INPUT=LOW)
        single = len(vals) == 1
        for i in pin_iter:
            if single:
                name = next(iter(vals))
                v = vals[name][0]
                if name == 'DIR':
                    label = "IN" if (v & (1 << i)) else "OUT"
                else:
                    label = "HIGH" if (v & (1 << i)) else "LOW"
                gcmd.respond_info("  P%d.%d: %s" % (ch, i, label))
            else:
                cols = []
                for name in ('DIR', 'DATA', 'INPUT'):
                    if name in vals:
                        v = vals[name][0]
                        if name == 'DIR':
                            cols.append("DIR=%s" % ("IN" if (v & (1 << i)) else "OUT"))
                        else:
                            cols.append("%s=%s" % (
                                name, "HIGH" if (v & (1 << i)) else "LOW"))
                gcmd.respond_info("  P%d.%d: %s" % (ch, i, " ".join(cols)))

    cmd_STC_IO_READ_RAW_help = "读取 spi_stc_io 原始 SPI 返回字节"

    def cmd_STC_IO_READ_RAW(self, gcmd):
        """用法: STC_IO_READ_RAW EXPANDER=<名称> CHANNEL=<P0..P10|0..10> REG=<hex> [COUNT=<n>]
        自动错位重读 (SS 毛刺等); retries>0 表示该次读发生了重读."""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        reg = gcmd.get('REG', parser=lambda v: int(v, 0), minval=0, maxval=0x7f)
        count = gcmd.get_int('COUNT', 6, minval=6, maxval=8)
        value, status, response, retries = expander._read_with_retry(ch, reg, count)
        msg = "spi_stc_io '%s' CH%d raw reg=0x%02X count=%d: %s" % (
            expander_name, ch, reg, count, self._format_bytes(response))
        if count >= 5:
            msg += "  decoded=0x%04X status=0x%02X" % (value, status)
        if retries:
            msg += "  retries=%d (错位重读)" % retries
        gcmd.respond_info(msg)

    cmd_STC_IO_REG_TEST_help = "测试 spi_stc_io 寄存器写入和读回"

    def cmd_STC_IO_REG_TEST(self, gcmd):
        """用法: STC_IO_REG_TEST EXPANDER=<名称> CHANNEL=<P0..P10|0..10> REG=<hex> VALUE=<hex>"""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        reg = gcmd.get('REG', parser=lambda v: int(v, 0), minval=0, maxval=0x7f)
        value = gcmd.get('VALUE', parser=lambda v: int(v, 0),
                         minval=0, maxval=0xffff)
        key = (ch, reg)
        expander.set_register(key, value)
        expander.send_register_now(key)
        read_value, status = expander.read_register_with_status(key)
        params = expander.spi_xfer(
            [ch & 0xFF, reg | CMD_READ_BIT,
             0x00, 0x00, 0x00, 0x00])
        raw = bytearray(params['response'])
        gcmd.respond_info(
            "spi_stc_io '%s' CH%d reg 0x%02X write=0x%04X read=0x%04X "
            "status=0x%02X raw=%s"
            % (expander_name, ch, reg, value, read_value, status,
               self._format_bytes(raw)))

    cmd_STC_IO_ADC_help = (
        "读取 spi_stc_io 某引脚 ADC 值 (PIN=P<通道>.<引脚>, 如 P4.10; 12-bit 0..4095)")

    def cmd_STC_IO_ADC(self, gcmd):
        """用法: STC_IO_ADC [EXPANDER=<名称>] PIN=<P0..P10>.<0..11>

        读 F0[pin]=pwm_period[pin] (ADC 模式脚即 ADC_VAL), 取低 12 位 (0..4095).
        前提: 该脚已用 STC_IO_ADC_EN 使能 ADC, 否则从机不采样, 读到 0.
        无需 Klipper adc 配置: STC_IO_ADC_EN 写 ADC_EN 即标记通道 enabled, 主控默认
        FT_POLL 会把从机 adc_val 拉回影子, 本命令 SPI 读 F0[pin] 即得新鲜值."""
        expander_name, expander = self._get_expander(gcmd)
        ch, pin = self._parse_channel_pin(gcmd, PINS_PER_CHANNEL - 1)
        raw, status = expander.read_register_with_status((ch, REG_PIN_F0_BASE + pin))
        val = raw & 0x0FFF
        gcmd.respond_info(
            "spi_stc_io '%s' P%d.%d ADC = %d (0x%03X)  status=0x%02X"
            % (expander_name, ch, pin, val, val, status))

    cmd_STC_IO_ADC_EN_help = (
        "使能/停用 spi_stc_io 某引脚 ADC (PIN=P<通道>.<引脚>, 如 P4.10, ENABLE=0|1)")

    def cmd_STC_IO_ADC_EN(self, gcmd):
        """用法: STC_IO_ADC_EN [EXPANDER=<名称>] PIN=<P0..P10>.<0..11> [ENABLE=0|1]

        置位(ENABLE=1, 默认)/清零(ENABLE=0) ADC_EN 的对应 pin 位, 经 FT_ADC_CFG 下发小板.
        写 ADC_EN 即标记通道 enabled, 主控默认 FT_POLL 拉回 adc_val, 之后 STC_IO_ADC 可读.
        纯 G-code 使能任意远端引脚 ADC (setup_pin 不再校验引脚能力).
        非 ADC 硬件脚使能后读值为 0 (从机 pin_to_adc_chs 返回 0xFF 跳过采样), 无害."""
        expander_name, expander = self._get_expander(gcmd)
        ch, pin = self._parse_channel_pin(gcmd, PINS_PER_CHANNEL - 1)
        enable = gcmd.get_int('ENABLE', 1, minval=0, maxval=1)
        bit = 1 << pin
        if enable:
            changed = expander.set_bits_in_register((ch, REG_ADC_EN), bit)
        else:
            changed = expander.clear_bits_in_register((ch, REG_ADC_EN), bit)
        if changed:
            expander.send_register_now((ch, REG_ADC_EN))
        adc_en = expander.reg_dict.get((ch, REG_ADC_EN), 0)
        gcmd.respond_info(
            "spi_stc_io '%s' P%d.%d ADC %s (ADC_EN=0x%04X)"
            % (expander_name, ch, pin, "enabled" if enable else "disabled", adc_en))

    cmd_STC_IO_LED_help = (
        "直接控制某通道 WS2812 颜色, 无需 [spi_stc_io_led] 配置节: "
        "PIN=P<通道>.<槽位> (如 P4.10, 通道 P1..P10; 缺省 CHANNEL=P<n> 槽位 9) "
        "+ RED/GREEN/BLUE (0.~1., 缺省 0)")

    def cmd_STC_IO_LED(self, gcmd):
        """用法: STC_IO_LED [EXPANDER=<名称>] PIN=<P1..P10>.<0..11>
                       [RED=0.~1.] [GREEN=0.~1.] [BLUE=0.~1.]
               或沿用默认槽位 9: CHANNEL=<P1..P10> [RED=0.~1.] ...

        直接设置该通道 WS2812 颜色 (临时点灯/宏内控制/调试用), 不必先配
        [spi_stc_io_led] 节. 颜色语义与 SET_LED 一致: 0.~1. 浮点 (内部转 0..255),
        缺省 0 (全缺省 = 熄灭). 路径与 [spi_stc_io_led] 完全相同 (set_ws2812_rgb,
        颜色借 PWM 槽位 F0[pin]=R/G / F1[pin]=B 经 32-bit 写下发小板 bit-bang).

        首次对该通道该槽位使用时自动注册 (等价 [spi_stc_io_led] 的 enable_ws2812):
        标记通道已使用 + 置 PWM_EN bit<pin> + 显式下发黑帧 (含首次即设黑色的情形
        -- 仅靠缓存变化检测不会发, 灯不会灭). 与 [spi_stc_io_led] 同通道共用时
        以最后下发者为准 (同寄存器同路径, 无冲突).

        注意: ① P0 本地节点无 WS2812; ② 槽位 (PIN, 默认 9) 不能与该通道真实
        PWM 引脚混用 (F0/F1 是同一存储); ③ klippy 重启后无 [spi_stc_io_led] 节
        则不重推颜色 -- WS2812 自锁存, 灯保持最后颜色不自动熄灭, 需要重启恢复/
        熄灭请配 [spi_stc_io_led] (其黑帧机制随 connect 下发)."""
        expander_name, expander = self._get_expander(gcmd)
        ch, pin = self._parse_channel_pin(gcmd, PINS_PER_CHANNEL - 1,
                                          default_pin=9)
        if ch == LOCAL_CH:
            raise gcmd.error(
                "STC_IO_LED: P0 本地节点无 WS2812 (仅 P1..P10)")
        red = gcmd.get_float('RED', 0., minval=0., maxval=1.)
        green = gcmd.get_float('GREEN', 0., minval=0., maxval=1.)
        blue = gcmd.get_float('BLUE', 0., minval=0., maxval=1.)
        r, g, b = (int(red * 255. + 0.5), int(green * 255. + 0.5),
                   int(blue * 255. + 0.5))
        # 首次使用该槽位: 注册通道 (标记已使用 + 置 bit + 预置黑帧缓存) 并显式下发
        # 黑帧 -- set_ws2812_rgb 靠缓存变化决定是否发, 首次设黑色 (0,0,0) 时缓存同为
        # 黑 -> 不发 -> 小板从未进 WS2812 模式, 灯不灭. 故此处先把 bit+黑帧推到小板.
        if not expander.reg_dict.get((ch, REG_PWM_EN), 0) & (1 << pin):
            expander.enable_ws2812(ch, pin)
            expander.send_register_now((ch, REG_PWM_EN))
            expander.send_register_now_32((ch, REG_PIN_F0_BASE + pin))
        # 已注册: 直接设色 (同值不发, 小板不 bit-bang; 见 set_ws2812_rgb)
        expander.set_ws2812_rgb(ch, r, g, b, pin)
        gcmd.respond_info(
            "spi_stc_io '%s' P%d.%d WS2812 -> R=%d G=%d B=%d"
            % (expander_name, ch, pin, r, g, b))

    cmd_STC_IO_LED_MODE_help = (
        "设置通道小板工作指示灯 (P1.4) 正常态的模式 "
        "(CHANNEL=<P1..P10>, MODE=BLINK|ON|SLOW|OFF)")

    def cmd_STC_IO_LED_MODE(self, gcmd):
        """用法: STC_IO_LED_MODE [EXPANDER=<名称>] CHANNEL=<P1..P10> MODE=<BLINK|ON|SLOW|OFF>

        配置该通道小板的板载工作指示灯在链路正常时的表现 (需主控固件 V1.9.0+,
        喷头小板固件 V2.8.0+ 或风扇小板固件 V1.2.0+):
          BLINK  0.5s 亮 / 0.5s 灭 (默认)
          ON     常亮
          SLOW   1s 亮 / 1s 灭
          OFF    常灭
        链路断联时的 0.1s 快闪不受模式影响 (常灭时仍能看出哪块板掉线).

        模式由固件保存并下发; 链路失联恢复 / 小板换接后固件自动重发. 但主控固件
        (STC32G) 重启后会回到默认 BLINK, 需重新执行本命令 (可在开机宏里设置).
        通道尚未被任何配置使用时, 模式在该通道启用后的首轮通信下发."""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        if ch == LOCAL_CH:
            raise gcmd.error(
                "STC_IO_LED_MODE: P0 本地节点无小板指示灯 (仅 P1..P10)")
        mode_str = gcmd.get('MODE', None)
        if mode_str is None:
            raise gcmd.error("Missing parameter 'MODE'")
        mode = LED_MODES.get(mode_str.strip().upper())
        if mode is None:
            raise gcmd.error(
                "Invalid MODE '%s' (expect %s)"
                % (mode_str, '|'.join(sorted(LED_MODES))))
        expander.set_led_mode(ch, mode)
        gcmd.respond_info(
            "spi_stc_io '%s': P%d 小板工作指示灯模式 -> %s"
            % (expander_name, ch, mode_str.strip().upper()))

    cmd_STC_IO_STATS_help = (
        "读取每通道链路可靠性统计: 发包总量 / 主机->小板丢包 / 小板->主机丢包 / 丢包率. "
        "CHANNEL 指定单通道; 省略则列出所有远端小板 P1..P10. "
        "CLEAR=1 先报当前值再清零重新累计")

    def cmd_STC_IO_STATS(self, gcmd):
        """用法: STC_IO_STATS [EXPANDER=<名称>] [CHANNEL=<P0..P10|0..10>] [CLEAR=0|1]

        读 STC32G 每通道链路可靠性统计 (经两次 32-bit SPI 读 0x25 + 0x26):
          - 发包总量 (32-bit, ch_tx_total): 主控向该通道小板累计发送的请求帧数; bit31=断链镜像.
          - 发送错误 (ch_tx_loss, 0x26 的 v0): 主机->小板丢包 = 小板 tx_err_count (请求 CRC错 + 帧断裂), POLL 回传.
          - 接受错误 (ch_rx_loss, 0x26 的 v1): 小板->主机丢包 = 主控侧应答超时 + 应答 CRC错.
        并据发包总量算丢包率 (loss/total). 断链期间 tx_loss 为末次 POLL 快照 (陈旧), rx_loss 持续累积.
        丢包计数为 16 位, 饱和封顶于 65535 不回绕 -- 封顶后显示的百分比失真 (真实丢包 >= 65535).
        计数从 STC32G 固件重启起重新计: 主控自身计数随重启清零, 小板 tx_err_count
        由固件重启后首发的 FT_STATS_CLEAR 帧清零.
        仅远端通道 P1..P10 有小板; 本地 P0 无小板 (恒 0).
        指定 CHANNEL 读单通道; 省略则列出远端小板 (跳过从未使用的空通道: 未配置引脚/
        WS2812 且发包=0 且未断链 -- 空通道不被使能轮询, 无有意义统计).
        CLEAR=1: 先报当前值再清零 (长压测分段测丢包率用) -- 写每通道
        REG_DIAG_STATS_CLEAR (0x28): 发包总量/rx_loss 即时清零, tx_loss 待固件经
        FT_STATS_CLEAR 帧清小板计数后归零 (帧 ACK 前极短窗口回读可能仍见旧值).
        指定 CHANNEL 清该通道; 省略清全部远端 P1..P10."""
        expander_name, expander = self._get_expander(gcmd)
        ch_str = gcmd.get('CHANNEL', None)
        if ch_str is not None:
            chs = [self._parse_channel(gcmd)]
        else:
            # 省略 CHANNEL: 列出所有远端小板 (P1..P10, 跳过本地 P0 无小板)
            chs = [ch for ch in range(NUM_CHANNELS) if ch != LOCAL_CH]

        lines = []
        for ch in chs:
            try:
                v0, v1, _st = expander.read_register_32_with_status(
                    (ch, REG_DIAG_TX_TOTAL_LO))
                tx_total = ((v1 << 16) | v0) & 0xFFFFFFFF
                link_lost = (tx_total >> 31) & 1
                count = tx_total & 0x7FFFFFFF
                # 0x26 单次 32-bit 读: v0=发送错误(tx_loss), v1=接受错误(rx_loss)
                lv0, lv1, _stl = expander.read_register_32_with_status(
                    (ch, REG_DIAG_LOSS))
                tx_loss = lv0 & 0xFFFF
                rx_loss = lv1 & 0xFFFF
            except Exception as e:
                lines.append("  P%d: read failed: %s" % (ch, e))
                continue
            # 空通道 (未配置引脚/WS2812 且从未发包且未断链) 不列出
            if (count == 0 and not link_lost
                    and ch not in expander._used_channels):
                continue
            # 丢包率: count==0 时无法计算 (显示 "-")
            if count > 0:
                tx_rate_s = "%.4f%%" % (tx_loss * 100.0 / count)
                rx_rate_s = "%.4f%%" % (rx_loss * 100.0 / count)
            else:
                tx_rate_s = "-"
                rx_rate_s = "-"
            link_s = "是" if link_lost else "否"
            lines.append(
                "  P%d: 发包=%d  断链=%s  主机->小板丢包=%d (%s)  小板->主机丢包=%d (%s)"
                % (ch, count, link_s, tx_loss, tx_rate_s, rx_loss, rx_rate_s))
        if gcmd.get_int('CLEAR', 0, minval=0, maxval=1):
            # 先报后清 (同 STC_IO_API_STATS RESET=1): 控制台留档清零前的值.
            # 清零范围: 指定 CHANNEL 清该通道; 省略清全部远端 P1..P10 (chs 即该列表).
            cleared = []
            for ch in chs:
                try:
                    expander._clear_link_stats(ch)
                    cleared.append(ch)
                except Exception as e:
                    lines.append("  P%d: 清零失败: %s" % (ch, e))
            if cleared:
                lines.append(
                    "  (P%s 计数已清零重新累计; 小板 tx_err_count 经 FT_STATS_CLEAR "
                    "帧清除, 极短窗口内回读 tx_loss 可能仍见旧值)"
                    % "/P".join(str(c) for c in cleared))
        gcmd.respond_info(
            "spi_stc_io '%s' 链路可靠性统计:\n%s"
            % (expander_name, "\n".join(lines)))

    cmd_STC_IO_VERSION_help = "显示 spi_stc_io 插件版本与已配置的扩展器"

    def cmd_STC_IO_VERSION(self, gcmd):
        expanders = sorted(self._get_expanders())
        gcmd.respond_info("spi_stc_io: V%s (expanders: %s)"
                          % (SPI_STC_IO_VERSION,
                             ", ".join(expanders) if expanders else "none"))

    cmd_STC_IO_WATCHDOG_help = (
        "显示链路看门狗状态 (只读, 不改映射不运动): 末轮结果及含义、空闲门控、"
        "停靠坞/公共通道的链路与挂起状态. 排查手动放置热端后迟迟不被识别时使用")

    # 末轮结果 -> 含义 (get_status().watchdog.last_result 的取值)
    WD_RESULT_MEANING = {
        'boot': 'klippy 启动后的开机宽限期内, 尚未开始评估',
        'ok': '映射与各通道链路状态一致, 无需处理',
        'settle': '映射或挂起刚变更, 正在静置等待链路状态稳定',
        'cooldown': '上次探测时公共线上没有小板, 处于重探冷却期',
        'await': '停靠位已空出, 公共线上还没有小板, 正在等待热端放到位',
        'wired': '未配置公共通道 (全拉线模式), 不做映射评估',
        'repair:R0a': '修复: 公共线挂起但映射在位, 已恢复公共线轮询',
        'repair:R0b': '修复: 非活动工具的停靠位处于挂起, 已恢复轮询',
        'repair:R0c': '修复: 恰有一个停靠位空出, 已恢复公共线轮询以探测工具头',
        'repair:R0d': '修复: 公共线从未使能, 已启用固件轮询',
        'sync:A': '自动同步: 公共线上发现小板, 已按唯一的空停靠位建立映射',
        'clear:B': '活动通道的公共线持续失联, 已清除映射',
        'alert:C': '告警: 映射在位, 但对应热端不在停靠坞',
        'alert:D': '告警: 多个停靠位空缺, 无法判断工具头上是哪个热端 (不会自动同步)',
        'alert:E': ('告警: 唯一空停靠位的热端既不在坞里也不在工具头上, '
                    '公共线已重新挂起, 冷却期满后重探'),
        'alert:X': '告警: 公共线上有小板但所有停靠位都被占用, 请检查通道配置',
    }

    def cmd_STC_IO_WATCHDOG(self, gcmd):
        expander_name, exp = self._get_expander(gcmd)
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        status = exp.get_status(now)
        wd = status['watchdog']
        if not wd['enabled']:
            gcmd.respond_info("[看门狗 %s] 未启用 (link_watchdog_interval=0)"
                              % expander_name)
            return
        result = wd['last_result']
        if result.startswith('watch:'):
            meaning = '判定为规则 %s, 等待下一轮复核 (连续两轮相同才动作)' \
                % result.split(':', 1)[1]
        else:
            meaning = self.WD_RESULT_MEANING.get(result, '未知')
        lines = ["[看门狗 %s] 周期 %.1fs | 末轮结果: %s -- %s"
                 % (expander_name, wd['interval'], result, meaning),
                 "最近一次自动同步: %s" % (
                     '%s %s' % (wd['last_sync']['action'],
                                wd['last_sync']['channel'])
                     if wd['last_sync'] else '无')]
        # 空闲门控: 不满足时看门狗不做映射评估 (末轮结果也不再更新)
        idle = self._printer.lookup_object('idle_timeout', None)
        idle_state = idle.state if idle is not None else 'Ready'
        pstats = self._printer.lookup_object('print_stats', None)
        if pstats is not None and pstats.state == 'printing':
            why = '打印中'
        elif idle_state not in ('Idle', 'Ready'):
            why = 'idle_timeout 状态为 %s' % idle_state
        else:
            why = ''
        lines.append("空闲门控: %s" % (
            '不满足 (%s), 暂不评估映射' % why if why
            else '满足, 空闲时每轮评估映射'))
        settle = exp._wd_settle_until - now
        if result == 'settle' and settle > 0.:
            lines.append("静置剩余: %.1fs" % settle)
        cooldown = exp._wd_probe_after - now
        if cooldown > 0.:
            lines.append("重探冷却剩余: %.1fs" % cooldown)
        waiting = (exp._wd_place_wait - (now - exp._wd_wait_since)
                   if exp._wd_wait_since is not None else 0.)
        if waiting > 0.:
            lines.append("等待热端放到位, 还会再等: %.1fs (公共通道保持轮询)"
                         % waiting)
        if status['common_channel'] is None:
            gcmd.respond_info('\n'.join(lines))
            return
        docks = exp._wd_dock_list()
        lost = [int(ch[1:]) for ch in status['link_lost']]
        suspended = [int(ch[1:]) for ch in status['suspended_channels']]
        fmt = lambda chs: ', '.join('P%d' % ch for ch in chs) or '无'
        active = ('P%d' % int(status['active_channel'][1:])
                  if status['active_channel'] else '无 (空载)')
        lines.extend([
            "活动工具通道: %s | 公共通道: %s%s"
            % (active, status['common_channel'],
               ' (挂起中, 固件不轮询)' if int(status['common_channel'][1:])
               in suspended else ''),
            "停靠坞通道: %s" % fmt(docks),
            "空停靠位 (断链且未挂起): %s" % fmt(exp._wd_empty_docks(docks)),
            "挂起的通道: %s" % fmt(suspended),
            "断链的通道: %s" % fmt(lost),
        ])
        gcmd.respond_info('\n'.join(lines))

    cmd_STC_IO_API_STATS_help = (
        "统计主机向每通道发送的 SPI 请求数: 读帧 / 写帧 / 合计 及全部通道总量. "
        "CHANNEL 指定单通道; 省略则列出所有非零通道. RESET=1 读后清零重新累计")

    def cmd_STC_IO_API_STATS(self, gcmd):
        """用法: STC_IO_API_STATS [EXPANDER=<名称>] [CHANNEL=<P0..P10|0..10>] [RESET=0|1]

        读主机侧每通道 SPI 请求帧计数 (klippy 启动起累计, 内存计数, 零额外 SPI 事务):
          - 读 = spi_transfer 读帧, 含错位重试 (每次尝试都是真实发出的请求);
            覆盖 输入轮询 / ADC 轮询 / 心跳 / 手动 STC_IO_READ 等.
          - 写 = spi_send 写帧, 批量拼帧按帧逐个计数 (非事务数);
            覆盖 SET_PIN / SET_LED / 配置重推 / link_lost 重推等.
        排查用: 看哪个通道请求量异常 (空通道被轮询 / 轮询周期 / 写合并失效).
        与 STC_IO_STATS 区别: 那是主控固件侧对小板 UART 的发包/丢包, 本命令是主机
        对 STC32G 的 SPI 请求 (上游一层).
        REG_TEST/PERF 的裸 spi_xfer 诊断读不计入. RESET=1 先报当前值再全部清零."""
        expander_name, expander = self._get_expander(gcmd)
        ch_str = gcmd.get('CHANNEL', None)
        if ch_str is not None:
            chs = [self._parse_channel(gcmd)]
        else:
            chs = list(range(NUM_CHANNELS))

        lines = []
        tot_r = tot_w = 0
        for ch in chs:
            reads, writes = expander._api_stats[ch]
            # 省略 CHANNEL 时跳过全零通道 (从未请求, 无信息量)
            if ch_str is None and reads == 0 and writes == 0:
                continue
            tot_r += reads
            tot_w += writes
            lines.append("  P%d: 读=%d  写=%d  合计=%d"
                         % (ch, reads, writes, reads + writes))
        if ch_str is None:
            lines.append("  总计: 读=%d  写=%d  合计=%d"
                         % (tot_r, tot_w, tot_r + tot_w))
        msg = "spi_stc_io '%s' SPI 请求统计:\n%s" % (
            expander_name, "\n".join(lines) if lines else "  (无)")
        if gcmd.get_int('RESET', 0, minval=0, maxval=1):
            for ch in range(NUM_CHANNELS):
                expander._api_stats[ch] = [0, 0]
            msg += "\n  (计数已清零, 重新累计)"
        gcmd.respond_info(msg)

    cmd_STC_IO_SET_ACTIVE_help = (
        "多热端工具切换: 设定/清除活动通道映射 "
        "(CHANNEL=<P1..P10|NONE>, 把该逻辑通道映射到公共/工具头通道)")

    def cmd_STC_IO_SET_ACTIVE(self, gcmd):
        """用法: STC_IO_SET_ACTIVE [EXPANDER=<名称>] CHANNEL=<P0..P10|NONE> [REPUSH=0|1]

        小板随热端移动: 工具头上的热端经公共线 (common_channel, 须配置) 通信,
        停靠坞上的热端经各自停靠线 (P2..P10) 通信. Klipper 配置按停靠通道给每个
        工具配引脚; 物理换接完成后调本命令, 把 CHANNEL 指定的逻辑通道路由到公共线
        (上一个活动工具自动走回自己的停靠线). 路由由主控固件执行 (V1.10.0, 需固件
        V1.8.0+): Klipper 始终按逻辑通道读写, 固件负责从正确的线收发.

        触点换接可能使小板断电复位, 寄存器全丢 -> 默认 REPUSH=1 全量重推 reg_dict,
        保证固件影子里是各逻辑通道的最新配置; 固件换线后按影子向新线上的小板与
        停靠线上的旧小板全量重同步 (ADC_EN / DIR / PULLUP / 加热 DATA / PWM duty,
        即各自的保温末次状态). 换接/失联期间固件保留 INPUT/ADC 影子末次值, STATUS
        照常报失联.

        自动挂起: 本命令会自动挂起新活动工具的空停靠槽 (免空槽 2ms/轮超时噪声),
        恢复旧活动工具的停靠线 (探活 + 全量重同步). 公共通道位不自动管理 --
        换接窗口的公共通道静默由宏手动控制 (见 STC_IO_SUSPEND).

        换头插件时序 (完整, 含换接窗口静默与断链保护):
          1. 旧工具降温/保温 (SET_HEATER_TEMPERATURE HEATER=<旧工具> TARGET=...)
          2. STC_IO_SET_ACTIVE CHANNEL=NONE + STC_IO_WAIT_LINK CHANNEL=P<旧工具停靠
             通道> EXPECT=LOST  (放回前确认目标停靠坞为空, 占用则抛错中止防撞机)
          3. STC_IO_SUSPEND CHANNEL=P1 ENABLE=1  (静默公共通道: 换接中双触点
             短暂同时接触, 两线 TX 推挽互打 + 应答串线; 静默最稳妥)
          4. 物理换接: 停靠旧热端 + 拾取新热端 (触点换接, 两块小板断电复位)
          5. STC_IO_SET_ACTIVE CHANNEL=P<n>   (n=新工具的停靠通道; 自动重推+挂起空槽)
          6. STC_IO_SUSPEND CHANNEL=P1 ENABLE=0  (恢复公共通道, 固件探活后全量重同步)
          7. ACTIVATE_EXTRUDER EXTRUDER=extruder<k> + 设定新工具温度
        CHANNEL=NONE 清除映射 (恢复全恒等, 旧活动工具停靠线自动恢复).

        全拉线模式 (未配置 common_channel): 无公共通道, 不做映射. 本命令仅登记
        活动工具 (CHANNEL=P<n> / NONE), 供热端功率分配 (heater_power_budget) 把
        活动工具的热端当作不限功率; 不挂起通道、不需要重推 (REPUSH 被忽略)."""
        expander_name, expander = self._get_expander(gcmd)
        ch_str = gcmd.get('CHANNEL').strip()
        if ch_str.upper() in ('NONE', 'OFF', '-'):
            logical_ch = None
        else:
            logical_ch = self._parse_channel(gcmd)
            if logical_ch == LOCAL_CH:
                raise gcmd.error(
                    "CHANNEL 不能是 P0 (本地节点无 UART 专线, 无从映射)")
        repush = gcmd.get_int('REPUSH', 1, minval=0, maxval=1) == 1
        # QUIET=1 (默认): 成功不回显 (换头插件高频调用, 正常路径零噪音);
        # 排障时手动命令传 QUIET=0 可看映射/重推详情
        quiet = gcmd.get_int('QUIET', 1, minval=0, maxval=1) == 1
        expander.set_active_channel(logical_ch, repush=repush)
        if quiet:
            return
        if logical_ch is None:
            msg = ("spi_stc_io '%s' 通道映射已清除 (全恒等)"
                   % expander_name)
        else:
            msg = ("spi_stc_io '%s' 活动通道: P%d -> P%d (公共/工具头), "
                   "其余恒等" % (expander_name, logical_ch,
                                 expander._common_ch))
        if repush and expander._common_ch is not None:
            msg += ", 已按新映射全量重推寄存器"
        elif expander._common_ch is None:
            msg = ("spi_stc_io '%s' 活动工具: %s (全拉线模式, 无公共通道映射)"
                   % (expander_name,
                      'P%d' % logical_ch if logical_ch is not None else '无'))
        gcmd.respond_info(msg)

    cmd_STC_IO_SUSPEND_help = (
        "挂起/恢复通道的固件 UART 轮询 "
        "(CHANNEL=<P1..P10|ALL>, ENABLE=1 挂起 / 0 恢复)")

    def cmd_STC_IO_SUSPEND(self, gcmd):
        """用法: STC_IO_SUSPEND [EXPANDER=<名称>] CHANNEL=<P1..P10|ALL> [ENABLE=0|1]

        挂起 (ENABLE=1): 固件停止在该通道 UART 线收发, 通道立即标失联 (STATUS
        如实上报). 用途: ① 多热端换接窗口静默公共通道 -- 换接中工具头触点与停靠
        坞触点短暂同时接触, 两条线的 TX (推挽) 经小板 RX 互打 (电气冲突), 应答
        也会串到非请求线上; ② 静默无小板的空通道 (免每轮 2ms 超时 + rx_loss 噪声,
        拖慢同 UART 其他通道).
        恢复 (ENABLE=0): 固件发 ADC_CFG 短帧探活, 首次成功应答走失联恢复路径
        全量重同步 (小板若断电复位过, 寄存器全丢, 整表重推后自动恢复正常).

        注意: set_active_channel 只自动管理活动工具的空停靠槽位; 本命令的手动位
        不会被自动管理覆盖 (如换接窗口手动挂起的公共通道, 须手动恢复).
        换头插件推荐时序见 STC_IO_SET_ACTIVE."""
        expander_name, expander = self._get_expander(gcmd)
        ch_str = gcmd.get('CHANNEL')
        if ch_str is None:
            raise gcmd.error("Missing parameter 'CHANNEL'")
        enable = gcmd.get_int('ENABLE', 1, minval=0, maxval=1) == 1
        ch_str = ch_str.strip()
        if ch_str.upper() == 'ALL':
            chs = [ch for ch in range(1, NUM_CHANNELS)]
        else:
            ch = self._parse_channel(gcmd)
            if ch == LOCAL_CH:
                raise gcmd.error(
                    "CHANNEL 不能是 P0 (本地节点不经 UART, 无可挂起)")
            chs = [ch]
        for ch in chs:
            expander.set_channel_suspended(ch, enable)
        # QUIET=1 (默认): 成功不回显 (换头插件每步都挂起/恢复, 正常路径零噪音);
        # 排障时手动命令传 QUIET=0 可看掩码详情
        if gcmd.get_int('QUIET', 1, minval=0, maxval=1) == 1:
            return
        mask = expander.get_suspend_mask()
        suspended = [ch for ch in range(1, NUM_CHANNELS) if mask & (1 << ch)]
        msg = ("spi_stc_io '%s': %s通道 %s, 当前挂起掩码=0x%04X"
               % (expander_name, '挂起' if enable else '恢复',
                  ', '.join('P%d' % ch for ch in chs), mask))
        if suspended:
            msg += " (挂起中: %s)" % ', '.join('P%d' % ch for ch in suspended)
        gcmd.respond_info(msg)

    cmd_STC_IO_WAIT_LINK_help = (
        "等待通道链路到达期望状态 (换头插件判定换接成功/停靠坞为空; "
        "CHANNEL=<P1..P10> [TIMEOUT=<秒>] [FIRST_TIMEOUT=<秒>] [EXPECT=LINKED|LOST] "
        "[ERROR=0|1] [RETRY=<gcode>] [MAX_RETRY=<n>] [RETRY_WAIT=<秒>])")

    def cmd_STC_IO_WAIT_LINK(self, gcmd):
        """用法: STC_IO_WAIT_LINK [EXPANDER=<名称>] CHANNEL=<P1..P10> [TIMEOUT=5]
                     [FIRST_TIMEOUT=<秒>] [EXPECT=LINKED|LOST] [ERROR=0|1]
                     [RETRY=<gcode>] [MAX_RETRY=<n>] [RETRY_WAIT=<秒>]

        阻塞等待通道链路到达期望状态, 换头插件用来判定换接是否成功:
        - EXPECT=LINKED (默认): 等链路恢复 (STATUS_LINK_LOST 镜像变 0), 连续
          LINKED_CONFIRM_READS 次直读一致才确认 。STC_IO_SET_ACTIVE +
          恢复公共通道后调本命令, 在 1~2 个轮询周期内返回 = 小板已接到位并完成
          重同步; 超时仍断链 = 换接失败 (小板没接到/接触不良)。
        - EXPECT=LOST: 等链路确认断开。放回热端前确认目标停靠坞位为空 (防撞机):
          先静置 WAIT_LINK_SETTLE 秒跳过通道恢复探活窗口 (在位小板恢复期间可能
          短暂报失联, 立即确认会把占用的坞位误判为空), 再连续 LINK_CONFIRM_READS
          次强制直读断链才确认。超时仍链接 = 坞位被占用 (或链路不稳), 抛错。
        - FIRST_TIMEOUT : 首轮等待用该超时, 重试动作后的
          续轮回到 TIMEOUT。换头接触不良链路确认用 FIRST_TIMEOUT=首轮吸收小板落
          座供电欠压复位自愈窗口 (~8s, 纯等待有效), 续轮 TIMEOUT 短 (~2.5s) -- 机
          械重坐对供电自愈无益, 短超时让整条重试链 (动作+确认) 收敛到 ADC 异常宽
          限以内, 赶在 verify_heater 之前自愈或如实报错。仅 EXPECT=LINKED 有意义
          (EXPECT=LOST 无重试轮)。
        - ERROR=0: 超时不抛错只提示 (开机链路探测等需要无错分支的场合), 调用方
          随后从 printer['spi_stc_io <名>'].link_lost 读最终镜像状态分支。
        - RETRY=<gcode> : 本轮超时后执行该 gcode
          (通常是"重新抓放"之类的修复动作宏, 须纯动作不带链路校验 -- 校验循环在
          本命令内, 重试动作内再嵌 WAIT_LINK RETRY 会逐轮加深 Python 调用栈),
          再静置 RETRY_WAIT 秒进入下一轮等待 (每轮重新计时 TIMEOUT), 直到链路
          恢复 / MAX_RETRY 用尽 / RETRY gcode 抛错 (异常原样上抛, 中止整个调用
          链安全停下)。MAX_RETRY=0 (默认) = 无限重试直到链路成功。RETRY gcode 经
          run_script_from_command 执行, 每轮从全新宏调用栈进入 -- 绕开 gcode_macro
          的宏自递归保护 (in_script), 换头插件的"校验失败→重抓→再校验"回环因此
          落在本命令内闭环而非宏层递归。EXPECT=LOST 是放回前的安全预检, 无
          "重试修复"可言, 带 RETRY 直接报错。

        等待期每个迭代强制直读一次该通道刷新链路镜像 (按逻辑通道直读, 走哪根线由
        固件路由表决定, 活动工具的逻辑通道即工具头公共线), 不依赖背景轮询 -- 未配
        引脚的通道也能判定。直读同时检查 STATUS_REBOOTED : 主控重启后固件全通道
        link_lost=0/enabled=0 = 假"链接", 检测到即走标准重启处理 (重推+镜像保守
        全断) 并作废本轮已累计的确认, 防止换头插件据假"链接"误判热端位置。
        从未使用的通道固件从未轮询 (link_lost 初始 0 = 假"在位"), 先补写
        一次 DIR 缓存 (默认全输入, 无副作用) 强制使能固件轮询, 静置
        WAIT_LINK_POKE_SETTLE 秒等首个轮询周期后再判定。挂起中的通道固件不收发
        该 UART 线 (如实报断链, 无从判定真实在位状态), 每轮等待开始前检查
        (RETRY gcode 可能改过映射/挂起状态), 挂起中直接报错。

        实现: reactor.pause 让出主线程, 期间 ADC/输入轮询定时器正常推进 (与 M109
        等温同机制), 不阻塞其他任务."""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        if ch == LOCAL_CH:
            raise gcmd.error("CHANNEL 不能是 P0 (本地节点无链路概念)")
        timeout = gcmd.get_float('TIMEOUT', 5.0, minval=0.1, maxval=60.0)
        # 首轮等待超时 (默认=TIMEOUT), 见 docstring
        first_timeout = gcmd.get_float('FIRST_TIMEOUT', timeout,
                                       minval=0.1, maxval=60.0)
        expect = gcmd.get('EXPECT', 'LINKED').strip().upper()
        if expect not in ('LINKED', 'LOST'):
            raise gcmd.error("EXPECT 必须是 LINKED 或 LOST")
        raise_on_timeout = gcmd.get_int('ERROR', 1, minval=0, maxval=1) == 1
        want_lost = (expect == 'LOST')
        retry_gcode = gcmd.get('RETRY', '').strip()
        retry_wait = gcmd.get_float('RETRY_WAIT', 0., minval=0., maxval=60.)
        max_retry = gcmd.get_int('MAX_RETRY', 0, minval=0, maxval=1000)
        # QUIET=1 (默认): 达到期望不回显 (换头插件高频调用, 正常路径零噪音);
        # 超时/重试等异常路径不受此开关影响, 始终如实报. 排障时手动命令传
        # QUIET=0 可看确认耗时与重试次数
        quiet = gcmd.get_int('QUIET', 1, minval=0, maxval=1) == 1
        if retry_gcode and want_lost:
            raise gcmd.error(
                "RETRY 仅支持 EXPECT=LINKED (EXPECT=LOST 是放回前的安全预检, "
                "不存在自动重试修复)")
        reactor = self._printer.get_reactor()
        gcode = self._printer.lookup_object("gcode")
        confirm_needed = (LINK_CONFIRM_READS if want_lost
                          else LINKED_CONFIRM_READS)
        attempt = 0
        first_round = True
        while True:
            # 挂起检查按物理通道 (每轮重做: RETRY gcode 可能改过映射/挂起状态):
            # 挂起中固件不收发该线, 断链/在位均无从判定
            phys = expander._phys_ch(ch)
            if expander.get_suspend_mask() & (1 << phys):
                raise gcmd.error(
                    "spi_stc_io '%s': P%d (物理 P%d) 处于挂起中, 固件不收发该 "
                    "UART 线, 链路状态无法判定 - 先 STC_IO_SUSPEND CHANNEL=P%d "
                    "ENABLE=0 恢复再等待"
                    % (expander_name, ch, phys, phys))
            start = reactor.monotonic()
            # 首轮 FIRST_TIMEOUT 吸收供电自愈窗口, 续轮回到短 TIMEOUT
            cur_timeout = first_timeout if first_round else timeout
            if first_round and ch not in expander._used_channels:
                # 从未使用的通道: 固件从未轮询, link_lost 初始 0 (假"在位")。补写一次
                # DIR 强制使能固件轮询 (寄存器写即 enabled), 静置等首个轮询周期后
                # STATUS 才真实 (空线 2ms 超时即标失联)。
                # 改直发 poke (不经 send_register) -- 走 send_register_now 会
                # 把通道钉进 _used_channels/reg_dict 缓存, 其后每次 _push_all_registers
                # 重推都会把该通道默认零值块 (ADC_EN=0 等) 后发覆盖活动通道的真实
                # 配置 (同轮 klippy(70).log 公共端恒显 148.9°C 冻值根因, 见
                # poke_dir_enable_polling)。
                logging.info(
                    "spi_stc_io '%s': WAIT_LINK P%d 通道从未使用, 直发 DIR poke"
                    "使能固件轮询", expander_name, ch)
                expander.poke_dir_enable_polling(ch)
                reactor.pause(reactor.monotonic() + WAIT_LINK_POKE_SETTLE)
            first_round = False
            if want_lost:
                # 静置跳过通道恢复探活窗口 (SET_ACTIVE 空槽恢复 / SUSPEND ENABLE=0 后)
                reactor.pause(reactor.monotonic() + WAIT_LINK_SETTLE)
            confirmed = 0
            while confirmed < confirm_needed:
                if reactor.monotonic() - start >= cur_timeout:
                    break
                # 强制直读刷新镜像 (按逻辑通道直读; 单次读失败不致命, 由超时兜底)
                status = 0
                try:
                    _value, status = expander.read_register_with_status(
                        (ch, REG_INPUT))
                except Exception:
                    logging.warning(
                        "spi_stc_io '%s': WAIT_LINK P%d 直读失败, 继续等待",
                        expander_name, ch)
                if status & STATUS_REBOOTED:
                    # 直读也查 STATUS_REBOOTED (此前只有定时器读查)。
                    # 重启后固件 channels_init 把全通道抹成 link_lost=0 = 假
                    # "链接" (enabled=0 无人轮询), EXPECT=LINKED 单次确认 =
                    # 换头插件误判"热端仍在工具头上"重放回, 撞上停靠坞防撞保护。
                    # 检测到即走标准重启处理 (清标志+重推配置+镜像保守全断),
                    # 本轮已累计的确认作废, 继续等真实链路。
                    expander._check_reboot(status)
                    confirmed = 0
                    # 重推后等固件跑完首轮轮询再判定 (空线攒满 LINK_LOST_THRES
                    # 次 miss 标失联约需几十 ms), 否则下一读仍落在假"链接"窗口
                    reactor.pause(reactor.monotonic() + WAIT_LINK_SETTLE)
                elif expander.get_link_lost(ch) == want_lost:
                    confirmed += 1
                else:
                    confirmed = 0
                if confirmed < confirm_needed:
                    reactor.pause(reactor.monotonic() + 0.05)
            if confirmed >= confirm_needed:
                if not quiet:
                    gcmd.respond_info(
                        "spi_stc_io '%s': P%d 链路%s (%.0fms%s)"
                        % (expander_name, ch,
                           '已确认断开' if want_lost else '已恢复 (换接成功)',
                           (reactor.monotonic() - start) * 1000.,
                           '' if not retry_gcode or not attempt
                           else ', 经 %d 次重试' % attempt))
                return
            # 本轮超时未达期望: 无重试动作 / 重试用尽 -> 按原超时语义收尾
            if (want_lost or not retry_gcode
                    or (max_retry and attempt >= max_retry)):
                if not raise_on_timeout:
                    gcmd.respond_info(
                        "spi_stc_io '%s': P%d 链路等待超时 (%.1fs, EXPECT=%s, "
                        "ERROR=0 不抛错), 当前断链: %s"
                        % (expander_name, ch, cur_timeout, expect,
                           expander.get_link_lost(ch)))
                    return
                if want_lost:
                    raise gcmd.error(
                        "spi_stc_io '%s': P%d 断链等待超时 (%.1fs) - 通道仍链接, "
                        "停靠坞位被占用 (或链路不稳), 取消放回以避免撞机"
                        % (expander_name, ch, cur_timeout))
                raise gcmd.error(
                    "spi_stc_io '%s': P%d 链路等待超时 (%.1fs) - 通道仍断链, "
                    "小板未接到位/接触不良"
                    % (expander_name, ch, cur_timeout))
            # 执行重试动作 (修复性再切换, 须纯动作宏), 完成后静置再进入下一轮等待
            attempt += 1
            gcmd.respond_info(
                "spi_stc_io '%s': P%d 链路未恢复, 执行重试动作 (第 %d%s 次): %s"
                % (expander_name, ch, attempt,
                   '/∞' if not max_retry else '/%d' % max_retry, retry_gcode))
            gcode.run_script_from_command(retry_gcode)
            if retry_wait > 0.:
                reactor.pause(reactor.monotonic() + retry_wait)

    cmd_STC_IO_SPI_TEST_help = "检测 Klipper MCU 与 STC32G 的 SPI 通信"

    def cmd_STC_IO_SPI_TEST(self, gcmd):
        """用法: STC_IO_SPI_TEST [EXPANDER=<名称>] [PIN=P0.<0..7>] [TOGGLE=0|1]

        使用 STC32G 本地节点 P0(CH0/P2.0-P2.7) 做写后读回检测:
        1) 读出 P0 DIR/DATA/PULLUP 原值;
        2) 写入两组 DATA 测试花样并读回;
        3) 可选把 P0<PIN> 短暂拉低/拉高, 方便观察板载 LED;
        4) 恢复原值.
        """
        expander_name, expander = self._get_expander(gcmd)
        ch, pin = self._parse_channel_pin(gcmd, 7, default_pin=1,
                                          fixed_ch=LOCAL_CH)
        if ch != LOCAL_CH:
            raise gcmd.error(
                "STC_IO_SPI_TEST: PIN P%d.%d invalid - only the local node "
                "P0.0-P0.7 is tested" % (ch, pin))
        do_toggle = gcmd.get_int('TOGGLE', 1, minval=0, maxval=1)
        bit = 1 << pin
        failures = []

        try:
            old_dir, st_dir = expander.read_register_with_status((ch, REG_DIR))
            old_data, st_data = expander.read_register_with_status((ch, REG_DATA))
            old_pullup, st_pullup = expander.read_register_with_status(
                (ch, REG_PULLUP))
        except Exception as e:
            raise gcmd.error(
                "spi_stc_io '%s' SPI TEST FAIL: unable to read P0 "
                "registers: %s" % (expander_name, e))

        old_dir &= 0x00FF
        old_data &= 0x00FF
        old_pullup &= 0x00FF
        if st_dir or st_data or st_pullup:
            failures.append("initial status DIR/DATA/PULLUP = 0x%02X/0x%02X/0x%02X"
                            % (st_dir, st_data, st_pullup))

        test_dir = old_dir & (~bit & 0x00FF)
        test_pullup = old_pullup & (~bit & 0x00FF)
        pattern_a = old_data ^ bit
        pattern_b = old_data
        if pattern_a == pattern_b:
            pattern_a ^= bit

        try:
            rb_dir, st = self._write_readback(expander, ch, REG_DIR, test_dir)
            if (rb_dir & 0x00FF) != test_dir or st:
                failures.append("DIR write/read mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (test_dir, rb_dir & 0x00FF, st))
            rb_pullup, st = self._write_readback(expander, ch, REG_PULLUP,
                                                 test_pullup)
            if (rb_pullup & 0x00FF) != test_pullup or st:
                failures.append("PULLUP write/read mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (test_pullup, rb_pullup & 0x00FF, st))
            rb_data_a, st_a = self._write_readback(expander, ch, REG_DATA,
                                                   pattern_a)
            rb_data_b, st_b = self._write_readback(expander, ch, REG_DATA,
                                                   pattern_b)
            if (rb_data_a & 0x00FF) != pattern_a or st_a:
                failures.append("DATA pattern A mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (pattern_a, rb_data_a & 0x00FF, st_a))
            if (rb_data_b & 0x00FF) != pattern_b or st_b:
                failures.append("DATA pattern B mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (pattern_b, rb_data_b & 0x00FF, st_b))

            if do_toggle:
                reactor = expander._printer.get_reactor()
                off_value = old_data & (~bit & 0x00FF)
                on_value = old_data | bit
                self._write_readback(expander, ch, REG_DATA, off_value)
                reactor.pause(reactor.monotonic() + 0.25)
                self._write_readback(expander, ch, REG_DATA, on_value)
                reactor.pause(reactor.monotonic() + 0.25)
                self._write_readback(expander, ch, REG_DATA, old_data)
        except Exception as e:
            failures.append("SPI transfer exception: %s" % (e,))
        finally:
            try:
                expander.set_register((ch, REG_DATA), old_data)
                expander.send_register_now((ch, REG_DATA))
                expander.set_register((ch, REG_PULLUP), old_pullup)
                expander.send_register_now((ch, REG_PULLUP))
                expander.set_register((ch, REG_DIR), old_dir)
                expander.send_register_now((ch, REG_DIR))
            except Exception as e:
                failures.append("restore P0 registers failed: %s" % (e,))

        if failures:
            raise gcmd.error(
                "spi_stc_io '%s' SPI TEST FAIL on P0.%d: %s"
                % (expander_name, pin, "; ".join(failures)))
        gcmd.respond_info(
            "spi_stc_io '%s' SPI TEST PASS: Klipper MCU <-> STC32G "
            "read/write OK via P0.%d (old DIR=0x%02X DATA=0x%02X PULLUP=0x%02X)"
            % (expander_name, pin, old_dir, old_data, old_pullup))

    cmd_STC_IO_PERF_help = (
        "读取 STC32G 主循环性能: maxLoopTime(单次最大循环间隔us, 读后清零) 与 "
        "loopCount(累计循环数), 并据两次调用差值算主循环频率")

    def cmd_STC_IO_PERF(self, gcmd):
        """用法: STC_IO_PERF [EXPANDER=<名称>]

        读固件 maxLoopTime / loopCount (各一次 32-bit 读, LO+HI 原子取值, 经 SPI 诊断 reg 0x20/0x22).
        读 maxLoopTime 即触发固件清零 (max-reset) -> 下次报清零后重新累积的峰值.
        loopCount 累计不清零, 据两次调用差值算主循环频率 (Hz / 周期us).

        用裸 spi_transfer 单次 32-bit 读 (不走 _read_with_retry_32): 读 MAXLOOP 即清零,
        重读会把清零后的值当高16位拼错. ch=LOCAL_CH 本地节点, 不触发远端小板通信."""
        expander_name, expander = self._get_expander(gcmd)
        ch = LOCAL_CH

        def _read_diag_32(reg):
            # 32-bit 原子读: [ch, 0xC0|reg, 0,0,0,0,0,0] -> [d,d,STATUS,LO_H,LO_L,HI_H,HI_L,filler]
            params = expander.spi_xfer([ch, reg | CMD_READ_BIT | CMD_SIZE32_BIT,
                                        0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = bytearray(params['response'])
            lo = (resp[3] << 8) | resp[4]
            hi = (resp[5] << 8) | resp[6]
            return (hi << 16) | lo

        maxloop = _read_diag_32(REG_DIAG_MAXLOOP_LO)
        loopcnt = _read_diag_32(REG_DIAG_LOOPCNT_LO)

        reactor = expander._printer.get_reactor()
        now = reactor.monotonic()
        freq_str = ""
        if self._last_perf_mono is not None:
            dt = now - self._last_perf_mono
            dloop = (loopcnt - self._last_perf_loopcnt) & 0xFFFFFFFF
            if dt > 0 and dloop > 0:
                freq = dloop / dt
                freq_str = "\n  loop freq ~ %.1f kHz (%.1f us/loop) over last %.2fs" % (
                    freq / 1000.0, 1e6 / freq, dt)
        self._last_perf_loopcnt = loopcnt
        self._last_perf_mono = now

        gcmd.respond_info(
            "spi_stc_io '%s' PERF: maxLoopTime=%d us  loopCount=%d%s"
            % (expander_name, maxloop, loopcnt, freq_str))


# ============================================================================
# 卫星模块: 无独立 .py 文件, 由 load_config_prefix 统一扫描创建 (klippy 对无对应
# 模块文件的配置节静默跳过, 参见 display.py 读 [display_data] 的同一机制).
# 配置节写法与独立文件时期完全相同: [spi_stc_io_led x] / [spi_stc_io_button x] /
# [spi_stc_io_filament_sensor x]. 注意: 卫星节须放在对应 [spi_stc_io <名称>] 节之后
# (按钮/断料传感器在配置期解析引脚, 引用的扩展器须已创建; LED 在 connect 期解析无此限制).
# ============================================================================

# ---- WS2812 LED ([spi_stc_io_led] + Klipper 通用 SET_LED) ----

class SPIStcIOLed:
    """每个远端 STC8H 小板通道一条 WS2812. 包装成 Klipper 标准 LED
    对象, 用通用 SET_LED / SET_LED_TEMPLATE 控制 (与 [neopixel] 同接口), 颜色值为
    0.~1. 浮点 (内部转 0..255 字节下发):

      [spi_stc_io_led my_led]
      pin: spi_stc_io_exp:P10.9  # 扩展器名:通道.数据槽位
                                  # 实际驱动哪个物理引脚由小板固件决定
      #initial_RED: 0.
      #initial_GREEN: 0.
      #initial_BLUE: 0.

    之后即可: SET_LED LED=my_led RED=0.047 GREEN=0.161 BLUE=0.8"""

    def __init__(self, config):
        self.printer = printer = config.get_printer()
        ppins = printer.lookup_object('pins')
        pin_params = ppins.lookup_pin(config.get('pin'))
        chip = pin_params['chip']
        if not hasattr(chip, 'enable_ws2812'):
            raise config.error(
                "spi_stc_io_led '%s': pin must be on a spi_stc_io expander, "
                "got chip '%s'"
                % (config.get_name(), pin_params.get('chip_name')))
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        if ch == LOCAL_CH:
            raise config.error(
                "spi_stc_io_led '%s': pin must use a remote channel "
                "P1..P%d (P0 本地节点无 WS2812)"
                % (config.get_name(), NUM_CHANNELS - 1))
        if pin_num >= PINS_PER_CHANNEL:
            raise config.error(
                "spi_stc_io_led '%s': pin slot must be 0..%d"
                % (config.get_name(), PINS_PER_CHANNEL - 1))
        self._ch = ch
        self._expander = chip
        # WS2812 借用的数据槽位 (0..11): 主机往 F0[n]=R/G / F1[n]=B / PWM_EN bit<n>
        # 写颜色, 槽位只是数据载体; 实际物理引脚由小板固件决定 .
        self._pin = pin_num
        # LEDHelper 注册 SET_LED / SET_LED_TEMPLATE (LED=<本节名>), 颜色 0.~1. 浮点,
        # led_state 每灯 4 元组 (R,G,B,W); W 本硬件无对应, 忽略.
        self.led_helper = led.LEDHelper(config, self.update_color_data, 1)
        printer.register_event_handler("klippy:connect", self._handle_connect)

    def _handle_connect(self):
        # 注册 WS2812 (标记通道已使用 + 预置黑帧). 若扩展器的 handle_connect 已跑过
        # (先注册先执行), 下方 update_color_data 立即补发, 黑帧照常落地; 反之黑帧随
        # 扩展器全量下发. 之后 STC32G 重启重推也含 F0[n]/F1[n] (已在 reg_dict).
        self._expander.enable_ws2812(self._ch, self._pin)
        # 推送初始颜色 (initial_RED/GREEN/BLUE, 默认全 0 = 黑帧熄灭; 预置黑帧后此处
        # 重发同值, 从机不置脏不触发额外 bit-bang)
        self.update_color_data(self.led_helper.get_status()['color_data'], None)

    def update_color_data(self, led_state, print_time):
        """LEDHelper 回调 (SET_LED / SET_LED_TEMPLATE / 启动): 浮点 0.~1. -> 0..255
        字节, 经扩展器 32-bit 写 F0[n](R/G)+F1[n](B) 下发小板 bit-bang.
        print_time 忽略 (非实时 LED, 立即下发)."""
        red, green, blue = led_state[0][:3]
        self._expander.set_ws2812_rgb(
            self._ch,
            int(red * 255. + 0.5), int(green * 255. + 0.5),
            int(blue * 255. + 0.5), self._pin)

    def get_status(self, eventtime=None):
        return self.led_helper.get_status(eventtime)


# ---- 按钮 ([spi_stc_io_button], 触发 gcode) ----

class SPIStcIOButton:
    """轮询数字输入按钮 (触发 gcode), 语义与 [gcode_button] 一致.

    为什么需要本类: Klipper 的 [gcode_button] 走 buttons.py, 后者把引脚的 chip
    当成真 MCU, 调 register_config_callback 并下发 config_buttons 固件 oid (2ms 硬件
    边沿中断查 GPIO). spi_stc_io 是轮询型 SPI 扩展 (50ms 经 _input_poll_event 读
    INPUT), 既无 register_config_callback 也无 GPIO 边沿, 故 [gcode_button] 配扩展板
    引脚必报 AttributeError. 本类复用扩展板已有的 register_input_callback + 50ms 轮询
    做电平变化检测, 用 buttons.DebounceButton 去抖 (press_gcode / release_gcode /
    QUERY_BUTTON).

    用法:
      [spi_stc_io_button stc_P1_2]
      pin: spi_stc_io_exp:P1.2       # 扩展板引脚, 支持 ! 反相 / ^ 上拉
      press_gcode: ...
      release_gcode: ...             # 可选
      debounce_delay: 0.05           # 可选, 默认 0 (靠轮询周期自然去抖)

    延迟 <= poll_period (默认 50ms); 不可用于 endstop (无 MCU 实时通道)."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.gcode = self.printer.lookup_object('gcode')
        # 解析引脚 (支持 chip 限定 + ! / ^ 前缀)
        ppins = self.printer.lookup_object('pins')
        pin_params = ppins.lookup_pin(config.get('pin'),
                                      can_invert=True, can_pullup=True)
        chip = pin_params['chip']
        # 必须是 spi_stc_io 扩展板 (有 register_input_callback 的轮询输入机制)
        if not hasattr(chip, 'register_input_callback'):
            raise config.error(
                "spi_stc_io_button '%s': pin 必须在 spi_stc_io 扩展板上, "
                "got chip '%s'" % (self.name, pin_params.get('chip_name')))
        self._expander = chip
        # setup_pin('digital_in') 配置该脚 DIR=输入/PULLUP/关PWM/关ADC
        # (复用 SPIStcIO_digital_in 的引脚配置逻辑), 返回的 digital_in 对象自带
        # 一个存 last_value 的回调; 我们再注册一个去抖回调用于触发 gcode.
        self._din = chip.setup_pin('digital_in', pin_params)
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        bitmask = 1 << pin_num
        invert = pin_params['invert']
        # DebounceButton 与 [gcode_button] 同款: 电平稳定 debounce_delay 后才触发,
        # 期间更新的电平覆盖旧的 (defer + supersede). 读 config 的 debounce_delay.
        self._debounce = buttons.DebounceButton(config, self.button_callback)
        self._expander.register_input_callback(
            ch, bitmask, invert, self._debounce.button_handler)
        # gcode 模板
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.press_template = gcode_macro.load_template(config, 'press_gcode')
        self.release_template = gcode_macro.load_template(
            config, 'release_gcode', '')
        self.last_state = 0
        # QUERY_BUTTON BUTTON=<name> (mux 命令, 与 [gcode_button] 的并存)
        self.gcode.register_mux_command(
            "QUERY_BUTTON", "BUTTON", self.name, self.cmd_QUERY_BUTTON,
            desc=self.cmd_QUERY_BUTTON_help)

    cmd_QUERY_BUTTON_help = "Report on the state of a spi_stc_io button"

    def cmd_QUERY_BUTTON(self, gcmd):
        gcmd.respond_info(self.name + ": " + self.get_status()['state'])

    def button_callback(self, eventtime, state):
        self.last_state = 1 if state else 0
        template = self.press_template if state else self.release_template
        try:
            commands = template.render()
            if not commands.strip():
                return
            self.gcode.run_script(commands)
        except:
            logging.exception(
                "spi_stc_io_button '%s' script running error" % self.name)

    def get_status(self, eventtime=None):
        return {'state': "PRESSED" if self.last_state else "RELEASED"}


# ---- 断料检测 ([spi_stc_io_filament_sensor]) ----

class SPIStcIOFilamentSensor:
    """耗材断料/插入检测 (runout/insert), 语义与 [filament_switch_sensor] 一致,
    复用 Klipper 原生 filament_switch_sensor.RunoutHelper (runout 暂停 / insert_gcode /
    event_delay / "仅打印中触发 runout" 状态判断 / QUERY_FILAMENT_SENSOR /
    SET_FILAMENT_SENSOR 全继承).

    为什么需要本类: Klipper 的 [filament_switch_sensor] (SwitchSensor) 走 buttons.py
    的 register_debounce_button -> register_buttons -> MCU_buttons, 后者把引脚的 chip
    当成真 MCU, 调 register_config_callback 并下发 config_buttons 固件 oid (2ms 硬件
    边沿中断查 GPIO). spi_stc_io 是轮询型 SPI 扩展 (50ms 经 _input_poll_event 读
    INPUT), 既无 register_config_callback 也无 GPIO 边沿, 故 [filament_switch_sensor]
    配扩展板引脚必报 AttributeError -- 与 [gcode_button] 数字路径同根因 (见上文
    SPIStcIOButton).

    为什么不能像 [gcode_button] 那样用 ADC 绕过: [gcode_button] 有 analog_range 分支
    走 setup_pin('adc') (原生可用, 时基已修正), 但 [filament_switch_sensor] 是纯数字的
    (SwitchSensor 硬编码 register_debounce_button, 无 ADC 模式), 没有这条 ADC 逃生路.
    SPIStcIOButton 又只是 [gcode_button] 的轮询版 (press/release gcode + QUERY_BUTTON),
    不含 RunoutHelper, 没有 runout 暂停 / 打印态感知. 故断料检测须用本类: RunoutHelper
    (全语义) + 扩展板输入机制 + 去抖.

    两种输入 (二选一):

    1. 数字电平型 (机械/光电开关), INPUT 位图 50ms 轮询:
      [spi_stc_io_filament_sensor my_sensor]
      switch_pin: spi_stc_io_exp:P1.2    # 扩展板引脚, 支持 ! 反相 / ^ 上拉
      debounce_delay: 0.05                # 可选, 默认 0 (靠 50ms 轮询周期自然去抖)

    2. ADC 型 (小板集成霍尔传感器): 基线+偏差判定. 启动预热 (ADC_RANGE_WARMUP, 避开
       从机上电竞态) 后首个采样为基线 (假定有料); |值-基线| > delta 连续 confirm_samples
       次判缺料, 回到基线±delta 内连续 confirm_samples 次判有料并重新锚定基线 (容忍
       有料电平缓漂). 双向偏差判定, 无需关心霍尔极性. 值域 0..1 (12-bit raw/4095,
       校准用 STC_IO_ADC 读原始值). 冷启动时未插料会学到缺料电平为基线, 插料后须
       STC_IO_FILAMENT_LEARN SENSOR=my_sensor 以当前采样重学基线:
      [spi_stc_io_filament_sensor my_sensor]
      adc_pin: spi_stc_io_exp:P1.5
      delta: 0.10                          # 偏差阈值 (0..1 归一化), 默认 0.10 (~410 raw)
      confirm_samples: 3                   # 可选, 确认采样数, 默认 3 (50ms 周期 -> 150ms)
      poll_period: 0.05                    # 可选, ADC 轮询周期, 默认 0.05

    公共选项 (RunoutHelper): pause_on_runout (默认 True) / runout_gcode / insert_gcode /
    event_delay (默认 3) / pause_delay (默认 0.5).

    延迟 <= poll_period (默认 50ms); 不可用于 [filament_motion_sensor] 的编码器测速
    (那是 register_buttons 数字边沿计数, 同样断, 且需要边沿时序, 轮询型不适合)."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        ppins = self.printer.lookup_object('pins')
        switch_pin = config.get('switch_pin', None)
        adc_pin = config.get('adc_pin', None)
        self._adc = None
        if switch_pin is not None and adc_pin is not None:
            raise config.error(
                "spi_stc_io_filament_sensor '%s': switch_pin 与 adc_pin "
                "二选一" % self.name)
        if adc_pin is not None:
            self._init_adc_mode(config, ppins, adc_pin)
        else:
            self._init_digital_mode(config, ppins, switch_pin)
        # 复用原生 RunoutHelper: 注册 QUERY_FILAMENT_SENSOR / SET_FILAMENT_SENSOR
        # (mux key=SENSOR, name=section 后缀), runout 暂停 / insert_gcode / event_delay /
        # 打印态感知全在这里. get_status 委托它 (ADC 型附加基线信息).
        self.runout_helper = filament_switch_sensor.RunoutHelper(config)

    def _init_digital_mode(self, config, ppins, switch_pin):
        if switch_pin is None:
            raise config.error(
                "spi_stc_io_filament_sensor '%s': 须配 switch_pin (数字) 或 "
                "adc_pin (模拟) 之一" % self.name)
        # 解析 switch_pin (支持 chip 限定 + ! / ^ 前缀), 语义对齐 [filament_switch_sensor]
        pin_params = ppins.lookup_pin(switch_pin,
                                     can_invert=True, can_pullup=True)
        chip = pin_params['chip']
        # 必须是 spi_stc_io 扩展板 (有 register_input_callback 的轮询输入机制)
        if not hasattr(chip, 'register_input_callback'):
            raise config.error(
                "spi_stc_io_filament_sensor '%s': switch_pin 必须在 "
                "spi_stc_io 扩展板上, got chip '%s'"
                % (self.name, pin_params.get('chip_name')))
        self._expander = chip
        # setup_pin('digital_in') 配置该脚 DIR=输入/PULLUP/关PWM/关ADC (复用
        # SPIStcIO_digital_in 的引脚配置逻辑). state 语义: True=有耗材.
        self._din = chip.setup_pin('digital_in', pin_params)
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        bitmask = 1 << pin_num
        invert = pin_params['invert']
        # DebounceButton 与 [gcode_button]/[filament_switch_sensor] 同款去抖:
        # 电平稳定 debounce_delay 后才触发, 期间更新的电平覆盖旧的 (defer + supersede).
        self._debounce = buttons.DebounceButton(config, self._button_handler)
        self._expander.register_input_callback(
            ch, bitmask, invert, self._debounce.button_handler)

    def _init_adc_mode(self, config, ppins, adc_pin):
        # 霍尔传感器 ADC 型: 基线+偏差判定 (见类 docstring). 走 SPIStcIO_adc 轮询采样
        # (时基/批量读/异常宽限全复用), 主机侧把连续值折算成有料/缺料布尔喂 RunoutHelper.
        pin_params = ppins.lookup_pin(adc_pin)
        chip = pin_params['chip']
        if not hasattr(chip, 'register_adc_channel'):
            raise config.error(
                "spi_stc_io_filament_sensor '%s': adc_pin 必须在 "
                "spi_stc_io 扩展板上, got chip '%s'"
                % (self.name, pin_params.get('chip_name')))
        self._delta = config.getfloat('delta', 0.10, minval=1e-4, maxval=1.0)
        self._confirm = config.getint('confirm_samples', 3, minval=1)
        poll_period = config.getfloat('poll_period', 0.05,
                                      minval=ADC_POLL_MIN)
        self._baseline = None     # 有料参考值 (归一化 0..1); None=未学习
        self._last_value = None   # 末次采样值 (LEARN/get_status 用)
        self._state = True        # 当前判定: True=有料 (假定, 与基线语义一致)
        self._out_count = 0       # 连续超偏差采样数
        self._in_count = 0        # 连续回带内采样数
        self._warmup_end = None   # 启动预热截止 (reactor monotonic); 首个采样锚定
        # range_check_count=0 (非加热器): raw==0 是合法电平不告警;
        # minval/maxval 全量程: 值域天然 0..1, 不触发越界日志.
        self._adc = chip.setup_pin('adc', pin_params)
        self._adc_max = chip._adc_max  # LEARN 应答里折算 raw 显示用
        self._adc.setup_adc_sample(poll_period, minval=0., maxval=1.,
                                   range_check_count=0)
        self._adc.setup_adc_callback(self._adc_callback)
        # 手动重学基线 (换霍尔/换料/冷启动未插料后纠正)
        self.printer.lookup_object('gcode').register_mux_command(
            'STC_IO_FILAMENT_LEARN', 'SENSOR', self.name, self.cmd_LEARN,
            desc=self.cmd_LEARN_help)

    def get_status(self, eventtime=None):
        # 数字模式与 SwitchSensor 一致; ADC 型附加基线/末次值 (调 delta 用)
        status = self.runout_helper.get_status(eventtime)
        if self._adc is not None:
            status.update(baseline=self._baseline,
                          last_value=self._last_value,
                          delta=self._delta)
        return status

    def _button_handler(self, eventtime, state):
        # state 已由扩展板 _input_poll_event 按 invert 异或过 (逻辑电平):
        # True=有耗材, False=缺料. 直接喂给 RunoutHelper 做断料/插入判定
        # (note_filament_present 内部去重 + 打印态判定 + gcode 执行的异常捕获).
        self.runout_helper.note_filament_present(eventtime, state)

    def _learn_baseline(self, value):
        self._baseline = value
        self._out_count = 0
        self._in_count = 0
        self._state = True
        logging.info(
            "spi_stc_io_filament_sensor '%s': 基线学习为 %.3f "
            "(delta=%.3f, confirm=%d)", self.name, value,
            self._delta, self._confirm)
        self.runout_helper.note_filament_present(
            self.printer.get_reactor().monotonic(), True)

    def _adc_callback(self, samples):
        # samples: [(print_time, value 0..1)], SPIStcIO_adc 喂. 时域注意: ADC 采样时间
        # 在 print_time 域, 而 RunoutHelper 的 min_event_systime/event_delay 都在
        # reactor monotonic 域 (note_filament_present 只拿它比大小), 故喂它前取当前
        # monotonic -- 轮询周期 <= poll_period, 两者差 < 采样间隔, 语义无损.
        if not samples:
            return
        mono = self.printer.get_reactor().monotonic()
        for _pt, value in samples:
            self._last_value = value
            if self._baseline is None:
                # 启动预热: 从机刚上电 adc_val 可能尚 0 (启动竞态), 与加热器
                # ADC_RANGE_WARMUP 同思路 -- 首个采样锚定, 期满才学基线.
                if self._warmup_end is None:
                    self._warmup_end = mono + ADC_RANGE_WARMUP
                elif mono >= self._warmup_end:
                    self._learn_baseline(value)
                continue
            if abs(value - self._baseline) > self._delta:
                self._out_count += 1
                self._in_count = 0
                if self._out_count >= self._confirm and self._state:
                    self._state = False
                    self.runout_helper.note_filament_present(mono, False)
            else:
                self._in_count += 1
                self._out_count = 0
                if self._in_count >= self._confirm and not self._state:
                    # 缺料 -> 回带内: 以当前值重新锚定基线 (容忍有料电平缓漂)
                    # 并报有料 (insert 事件由 RunoutHelper 按打印态决定)
                    self._learn_baseline(value)

    cmd_LEARN_help = ("重学 ADC 型断料传感器基线: 以当前霍尔读数为有料参考 "
                      "(换霍尔/换料/冷启动未插料后用)")

    def cmd_LEARN(self, gcmd):
        if self._adc is None:
            raise gcmd.error("传感器 '%s' 不是 ADC 型, 无基线可学" % self.name)
        if self._last_value is None:
            raise gcmd.error("尚无 ADC 采样, 稍后再试")
        self._learn_baseline(self._last_value)
        gcmd.respond_info(
            "spi_stc_io_filament_sensor '%s': 基线已重学为 %.3f "
            "(raw≈%d, delta=%.3f, confirm=%d)"
            % (self.name, self._last_value,
               round(self._last_value * self._adc_max),
               self._delta, self._confirm))


def _load_satellite_sections(config):
    """扫描并创建本模块的卫星配置节 (无独立 .py 文件, 见上文说明)."""
    printer = config.get_printer()
    for section_prefix, klass in (
            ('spi_stc_io_led ', SPIStcIOLed),
            ('spi_stc_io_button ', SPIStcIOButton),
            ('spi_stc_io_filament_sensor ', SPIStcIOFilamentSensor)):
        for sec in config.get_prefix_sections(section_prefix):
            printer.add_object(sec.get_name(), klass(sec))


def load_config_prefix(config):
    expander = SPIStcIO(config)
    printer = config.get_printer()
    if printer.lookup_object('spi_stc_io_query', None) is None:
        printer.add_object('spi_stc_io_query',
                           SPIStcIOQuery(printer))
        # 卫星节只扫描一次 (多扩展器实例共用; 节须排在对应 [spi_stc_io] 之后)
        _load_satellite_sections(config)
    return expander
