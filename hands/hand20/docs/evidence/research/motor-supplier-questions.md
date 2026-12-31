# Mosrac J1506 — Unsent Supplier Technical Questionnaire

> [!CAUTION]
> **UNSENT DRAFT — for human engineering and procurement review only.** Do not send automatically. Confirm exact shipping part number, revision, and answers in writing before ordering production quantities, machining metal roots, or fabricating electronics.

Companion reference: [motor.md](motor.md) | [sources/motor.csv](sources/motor.csv)

---

## 1. Model, Revision & Internal Lineage (型号、版本与内部配置)

1. **Exact shipping revision:** Your J1506 outline drawing is `J01506-00000 V1.0 (2026/11/28)`, while the downloadable STEP (`2026-12-02`) is named `DQ1508电机带减速器外形图` with motor parts `A17015000QDG-Y2613` / `A170150000ZZ-Y2613` / `A170150000HG-Y2620` and reducer `CD-1606-100-2`. What exact part number and hardware/firmware revision ships when ordering **J1506**, and is the mechanical outline identical to `J01506-00000 V1.0`?
   - 请确认订购 **J1506** 实际出货的完整型号及硬件/固件版本。外形图 `J01506-00000 V1.0` 与 3D 模型内部名称（`DQ1508电机带减速器外形图`、减速器 `CD-1606-100-2`）是否存在差异？实际尺寸是否完全以 `J01506-00000 V1.0` 为准？

## 2. Protocol, Integrated Driver, Control Modes & Encoder (通讯协议、驱动器、控制模式与编码器)

2. **Protocol & manual:** Please provide the official **RS485 communication protocol manual** for J1506 (frame format, baud rates, default address, multi-drop addressing range, checksum/CRC, turnaround time, and whether an integrated FOC/servo driver is inside the `Ø16 × 19.1 mm` body).
   - 请提供 J1506 官方 **RS485 通讯协议手册**（帧格式、支持波特率、默认地址/多机地址范围、校验方式、应答时间），并确认 Ø16×19.1 mm 模组内部是否已集成驱动器。
3. **Control modes, telemetry & safety:** Which control modes are supported (position, velocity, current/torque, MIT/impedance, adjustable torque/current limit)? What telemetry is returned (position, velocity, signed current/torque, temperature, fault flags), at what max update rate per axis (with 4 motors on one RS485 bus), and what are power-on default state, communication-loss watchdog interval, and fault recovery behaviors?
   - 支持哪些控制模式（位置/速度/电流或力矩/可调限流）？可回传哪些状态（位置、速度、电流/力矩、温度、故障码）？单总线挂 4 台时最高控制频率是多少？上电默认状态与通讯超时保护机制如何？
4. **Closed-loop position control & built-in sensing:** Does J1506 support closed-loop angle commands and measured position readback over RS485 without any external encoder? Please confirm the sensing type, where it is located (motor-side, output-side, or dual), whether it recovers absolute joint position across full power-off or requires homing, and its resolution and position update rate.
   - J1506 是否无需任何外接编码器即可通过 RS485 支持闭环角度指令与实测位置回读？请确认内置传感器的类型、安装位置（电机端、输出端或双端）、完全断电重启后能否恢复绝对关节位置（还是需要回零），以及分辨率和位置更新频率。

## 3. Electrical Ratings, Wiring & Thermal Limits (电气参数、出线与热限制)

5. **Supply voltage & current meaning:** What is the allowed DC supply range (min/nominal/max, plus regeneration/over-voltage clamp limit)? Is the listed **1.5 A** rating DC bus current or motor phase current (RMS/peak)? What are idle power draw (disabled and enabled), peak/stall DC current, and continuous torque vs. duty cycle / ambient temperature in an enclosed or unventilated finger (and max allowed winding/case temperature)?
   - 供电电压允许范围及反电动势/过压上限是多少？规格书标注的 **1.5 A** 是直流母线电流还是电机相电流？使能/失能待机功耗、峰值/堵转母线电流、密闭空间下的持续输出力矩与允许最高壳温/绕组温度是多少？
6. **Rear termination, photographed factory pigtail/plug & unpowered check procedure:** Drawing `J01506-00000` shows two rows of four labeled contacts (`485-`, `485+`, `Power-`, `Power+` in reversed order), whereas the J15 product page shows a closed smooth circular rear cap with an off-center rim grommet, a single 4-wire pigtail (red/black/yellow/green), and a white 4-position inline plug. Does a standard J1506 ship with this pre-attached 4-wire pigtail and plug, or bare pads/pins? Please provide a rear photo and dimensioned drawing showing the exact grommet/exit location and axial projection, usable lead length, wire gauge, jacket OD, minimum dynamic bend radius, exact plug and mating connector part numbers, pin order, whether any internal daisy-chain pass-through (and max pass-through current) or RS485 termination/bias resistor exists, and the permitted unpowered contact-identification / ESD procedure (we will not probe contacts until written instructions are provided).
   - 图纸 `J01506-00000` 尾部标注了两排反向排列的 4 路接口，而贵司 J15 产品页实拍图显示尾部为封闭平滑端盖，偏心靠边位置带有黑色出线护套、4 芯引线（红/黑/黄/绿）及白色 4 芯插头。请问标准出货的 J1506 是预装该 4 芯引线与插头，还是裸焊盘/插针？请提供尾部实拍图及带尺寸图纸（标明出线护套位置与轴向凸出高度）、有效引线长度、线规、外径、最小动态弯曲半径、预装插头及对配连接器型号与引脚线序，并说明内部是否含直通并联（若是，最大过流能力）或 RS485 终端/偏置电阻，以及允许的断电引脚识别与 ESD 保护方法（收到书面说明前不会进行任何表笔探测）。

## 4. Mechanical Capacities, Threads, Tolerances & Backdrive (机械承载、螺纹深度、公差与反驱)

7. **Output bearing loads:** What are the allowable **radial force**, **axial force**, and **overturning/tilting moment** (with reference plane) at the output flange? (Our finger spread joint sees `~0.32–0.54 N·m` tipping moment under 2–3 N fingertip load.)
   - 请提供输出法兰允许的**径向载荷、轴向载荷及倾覆力矩**（并注明参考平面）。我们的灵巧手侧摆关节在 2–3 N 指尖载荷下约承受 0.32–0.54 N·m 倾覆力矩。
8. **Torque/speed simultaneity & backdrive:** Are rated torque (`0.35 N·m`) and rated speed (`150 rpm`) achievable simultaneously, and what is the duration limit for `0.9 N·m` instantaneous torque? What is the typical unpowered / torque-disabled **backdrive torque** (and is manual backdriving permitted without damaging the cycloidal reducer)?
   - 额定扭矩 0.35 N·m 与额定转速 150 rpm 能否同时达到？0.9 N·m 峰值扭矩允许持续多久？断电/失能状态下的典型**反驱阻力矩**是多少，是否允许手动反驱？
9. **Threads, bore floor, gauge procedure, tolerances & clocking:** For the five `M1.6 × 0.35` output holes (`2.2 MAX` depth), are these blind holes or through-holes, what is the actual hole floor (if blind) or rear clearance behind the flange (if through), what is the **minimum guaranteed usable full-thread depth**, the **maximum allowable screw engagement limit (`2.2 MAX`)**, the max fastener tightening torque (housing material `SUS304`), and the approved non-damaging unpowered gauge/inspection procedure (if permitted) before inserting screws? What are the tolerances on overall length `(19.10)`, ear seating location (`7.20`), ear thickness (`1.50`), and output-flange zero clocking relative to the mounting ears?
   - 输出端 5 个 `M1.6×0.35` 螺纹孔（标注 `2.2 MAX`）是盲孔还是通孔？如为盲孔，实际孔底深度是多少；如为通孔，法兰后方间隙是多少？请明确**最小保证有效完整螺纹深度**、**最大允许螺钉旋入深度（`2.2 MAX`）**、`SUS304` 壳体最大锁紧力矩，以及如允许检测时的官方无损断电塞规/螺纹检查方法（在收到书面说明前我们不会插入任何量针或螺钉）。总长 `(19.10)`、安装耳位置 `7.20` 与厚度 `1.50` 的公差范围，以及输出法兰零位与安装耳的相对角度公差是多少？

## 5. Commercial & Sample Availability (样品与商务)

10. **Sample evaluation & custom lead option:** Price, lead time, and MOQ for 1 evaluation sample (technical evaluation only; no purchase authorization implied), whether custom factory lead lengths (with or without the inline plug) are available on request, and whether a USB-RS485 debug adapter / PC test tool is available.
    - 请告知 1 台评估样品的价格、交期及最小起订量（仅限单台技术评估咨询，不含采购承诺），是否支持按需定制原厂引线长度（带或不带插头），以及是否提供配套 USB-RS485 调试工具或上位机软件。
