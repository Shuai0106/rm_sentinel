# rm_sentinel

RoboMaster 哨兵机器人电控固件 —— STM32F407IGHx + FreeRTOS + CMake。

> **当前状态**：协议层、状态机、控制算法已完成并在 PC 上通过 96074 项单元测试；
> 硬件相关部分（CAN、IMU、RTOS 调度、电机）尚未接入。

---

## 这个工程想解决什么

哨兵是全自动机器人，没有操作手兜底。代码框架的核心矛盾不在控制算法，而在**三条边界**：

| 边界 | 做法 |
| --- | --- |
| 上下位机 | 一条串口协议作为唯一合同，两侧各自能失效、各自降级 |
| 安全 / 决策 | 安全守卫独立于决策层，有权直接拉断输出 |
| 行为 / 执行 | 决策只写命令快照，控制只读快照，两层之间无函数调用 |

---

## 目录结构

```
firmware/                自写代码（CubeMX 重新生成不会触碰）
├── app/                 应用与决策
│   ├── state_machine/   表驱动状态机（引擎 + 哨兵迁移表）
│   ├── diagnostics/     HardFault 现场捕获
│   ├── main_app.c       入口，只在 CubeMX 的 main.c 留两个钩子
│   ├── modes/           （待写）行为态实现
│   ├── plan/            （待写）路径规划
│   └── trade/           （待写）兑换与复活请求
├── modules/             功能模块（全部可离板测试）
│   ├── common/          CRC8/CRC16、统一错误码
│   ├── protocol/referee 裁判系统：切帧、解码、快照、看门狗
│   ├── control/         PID
│   ├── filter/          斜坡、一阶低通
│   ├── power/           底盘功率模型与限幅
│   ├── gimbal/          串联双 YAW 分配、弹道解算
│   └── log/             分级日志
├── drivers/             外设驱动（串口已写，CAN 待写）
├── bsp/                 板级：引脚表、DWT 计时
├── config/              构建信息模板
└── tests/               主机端单元测试（独立 CMake 工程）

Core/  Drivers/          STM32CubeMX 生成，基本不动
cmake/                   工具链文件与 CubeMX 生成的构建片段
```

**依赖方向**：`app → modules → drivers → hal`，只允许向下。`modules/` 下禁止 include HAL —— 一旦违反，它就编不进测试工程，构建会直接失败。

---

## 构建

### 固件（交叉编译）

```bash
cmake -S . -B cmake-build-debug -G Ninja \
      -DCMAKE_BUILD_TYPE=Debug \
      -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build cmake-build-debug
```

产物：`cmake-build-debug/rm_sentinel.elf`

工具链：Arm GNU Toolchain（`arm-none-eabi-gcc`）。当前验证版本 13.3.1。

### 主机端测试（本机编译，不需要硬件）

```bash
cmake -S firmware/tests -B build_host -G Ninja
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```

| 测试 | 检查数 | 验证什么 |
| --- | --- | --- |
| `test_crc` | 30 | 与官方 CRC 表逐项相等 |
| `test_frame` | 44 | 数据含 `0xA5`、CRC 错、半帧、假长度 |
| `test_decode` | 63 | 协议偏移量 |
| `test_sm` | 215 | 状态迁移穷举 + 超时路径 |
| `test_state` | 39 | 边沿触发、看门狗 |
| `test_control` | 447 | 斜坡、低通、PID |
| `test_power` | 89 | 正反算还原电流 |
| `test_gimbal` | 95147 | 两万次随机扫描验证合成角 |

---

## 设计取舍

**为什么 `modules/` 里一行 HAL 都不能有**

因为测试工程只收不含 HAL 的源文件。耦合了硬件，它在 PC 上就编不过 —— 这条纪律由构建系统强制，不靠自觉。

**为什么用 OBJECT 库**

编译选项只能挂在目标上。自写代码要 `-Wextra -Werror`，而 CubeMX/HAL 的生成物不能动。分成两个目标就能隔离。

**为什么版本号由构建注入**

现场拿到一块板子，串口第一行就打出 `[INFO] app: boot: v0.1.0 <git-hash> STM32F407IGHx`。
`.elf` + hash 能反查到确切源码，不需要猜「这是哪天那版」。

---

## 协议依据

代码里的协议实现依据 RoboMaster 2027 赛季官方文档：

- 《机甲大师超级对抗赛比赛规则手册》
- 《高校系列赛机器人制作规范手册》
- 《高校系列赛通信协议》

CRC 多项式、命令码长度、字段偏移均由官方附录反推并逐项验证，关键结论写在各头文件的注释里。

---

## 已知限制

- 日志是阻塞发送，接入 RTOS 后必须改为环形缓冲 + 低优先级任务搬运
- CAN、IMU、USB、RTOS 任务骨架尚未实现（需要硬件）
- 弹道只做重力补偿，未建模空气阻力，实际使用需用测速数据标定修正
- 工具链版本未在构建脚本中硬性校验

---

## License

MIT，见 [LICENSE](LICENSE)。
