# intel-hda

**简体中文** | [English](#english)

BORUIX 的 **Intel HD Audio（ICH6）用户态声卡驱动**。

它在用户态接管 Intel HDA 音频控制器，完成控制器初始化、codec 枚举与配置，然后把 PCM 数据经由
DMA 送出。

---

## 背景

Intel HD Audio 是 Intel 定义的一套音频接口标准。控制器与音频编解码器（codec）分离：控制器负责
总线通讯与 DMA 传输，codec 负责实际的数模转换。控制器上可以挂多个 codec，每个 codec 内部又是一
棵由各种功能节点（widget）组成的树——输入输出转换器、混音器、引脚等等。

驱动要做的就是**遍历这棵树、找到通往扬声器的路径、把路径上的每个节点配置好、然后开始送数据**。

## 它做什么

启动流程大致是：

1. **认领控制器**并映射其寄存器窗口，读取全局能力与状态寄存器，确认设备在线
2. **复位控制器**，取出状态寄存器中挂接的 codec 列表
3. **向 codec 发送命令并读回响应**——枚举 codec 的能力，弄清它有哪些节点、支持什么格式
4. **求解音频路径**——从输出引脚反推，找到通往转换器的连接链
5. **配置路径**——沿链路设置连接选择、节点电源、静音与增益
6. **启动 DMA 传输**——设置流格式、填充缓冲区描述符、启动流

## 编程顺序是语义的一部分

这个驱动历史上多次出现"寄存器回读全部正确、设备行为却不对"的情况，根因都是**操作次序**——
某些寄存器必须在其他寄存器之前编程，顺序错了回读值仍然正常，但硬件不会按预期工作。

因此代码中的每个步骤都按规范次序编号，并且在关键步骤后都有**回读校验**：写完再读回来，确认
值真的落到了硬件上。这不是冗余——没有回读的写入只是"我以为我设置了"，而 codec 对越界或不支持
的参数常常**静默忽略**，不读回就无从发现。

## 用两条独立路径验证命令链路

向 codec 发命令有两条硬件路径：

| 路径 | 机制 |
| --- | --- |
| **立即命令** | CPU 直接写命令寄存器并读回响应 |
| **环形缓冲** | 命令放在内存中，由设备通过 DMA 自行读取 |

驱动**同时使用两条路径交叉验证**同一条命令。这样做的价值在于：立即命令不经过 DMA，环形缓冲必经
DMA——两者结果一致，才能同时证明"命令链路正确"和"设备 DMA 读工作正常"。只走一条路径，两者中
任何一处有问题都会表现为相同症状，无法区分。

## 代码组织

| 文件 | 内容 |
| --- | --- |
| `src/main.rs` | 程序入口与设备侧流程（寄存器访问、DMA 设置） |
| `src/lib.rs` | **纯逻辑层**：codec 能力位图的解码 |
| `src/codec_route.rs` | 音频路径求解的设备侧执行 |
| `src/codec_amp.rs` | 引脚、电源与增益的设备侧执行 |

**为什么把逻辑单独拆成一个库**：能力位图的解码是**纯函数**——输入是一个寄存器响应，输出是结构化
的能力描述。把它与设备访问分开，就能在**没有设备的情况下**穷举验证解码是否正确。

如果混在设备代码里，唯一的验证手段就是"在虚拟机上跑一遍看打印对不对"——既慢，又无法覆盖设备
根本不会返回的边界值。拆开之后，解码逻辑有 **106 个单元测试**，逐位验证每个位域。

## 可观测性

驱动在串口输出心跳与诊断信息。为了让日志不至于淹没交互终端，心跳采用**指数衰减**——启动阶段
密集，稳定后稀疏。出错信息不受此门控，故障证据始终会打印出来。

## 诚实边界

寄存器访问或资源获取失败会**如实报错**。判断"是否真的在出声"的依据是 codec 响应与播放位置寄存器的
推进，而不是假设——驱动不会在证据不足时声称已成功。

## 构建

```bash
cargo build --release
cargo test --lib    # 运行纯逻辑层的单元测试
```

## 相关项目

- [`libsys`](https://github.com/BRX-Boruix/libsys) —— 用户态系统调用封装
- [`audiod`](https://github.com/BRX-Boruix/audiod) —— 音频混音守护进程
- [`driverd`](https://github.com/BRX-Boruix/driverd) —— 驱动自动装载

## 许可

MIT License，版权归 Yang Borui 所有。详见 [LICENSE](LICENSE)。

---

# English

[简体中文](#intel-hda) | **English**

BORUIX's **Intel HD Audio (ICH6) user-space sound card driver**.

It takes over the Intel HDA audio controller from user space, initialises the controller, enumerates
and configures codecs, and then sends PCM data out over DMA.

---

## Background

Intel HD Audio is an audio interface standard defined by Intel. The controller and the audio codec
are separate: the controller handles bus communication and DMA transfer, while the codec performs the
actual digital-to-analog conversion. A controller may host several codecs, and each codec contains a
tree of functional nodes (widgets) — input and output converters, mixers, pins, and so on.

The driver's job is to **walk that tree, find the path to the speakers, configure every node along
it, and start feeding data**.

## What it does

The startup flow is roughly:

1. **Claim the controller** and map its register window; read the global capability and status
   registers to confirm the device is alive
2. **Reset the controller** and read the list of attached codecs from the status register
3. **Send commands to a codec and read back responses** — enumerate its capabilities, learning which
   nodes it has and what formats it supports
4. **Solve the audio path** — working back from an output pin, find the chain of connections leading
   to a converter
5. **Configure the path** — set connection selection, node power, mute, and gain along the chain
6. **Start DMA transfer** — set the stream format, fill in buffer descriptors, and start the stream

## Programming order is part of the semantics

This driver has repeatedly seen cases where "every register reads back correctly but the device
behaves wrongly", and the root cause was always **ordering** — some registers must be programmed
before others, and getting the order wrong leaves the read-back values correct while the hardware
does not do what was intended.

Each step in the code is therefore numbered in specification order, and critical steps are followed
by a **read-back check**: write, then read back to confirm the value really landed in hardware. This
is not redundancy — a write without a read-back is only "I believe I set it", and codecs frequently
**silently ignore** out-of-range or unsupported parameters, leaving no way to notice without reading
back.

## Verifying the command path two independent ways

There are two hardware paths for sending a command to a codec:

| Path | Mechanism |
| --- | --- |
| **Immediate command** | The CPU writes the command register directly and reads the response back |
| **Ring buffer** | The command sits in memory and the device fetches it itself over DMA |

The driver **uses both paths to cross-check the same command**. The value of this is that the
immediate path does not go through DMA while the ring buffer necessarily does — only when both agree
is the command path proven correct *and* the device's DMA reads proven working. Taking just one path
would make either problem produce the same symptom, with no way to tell them apart.

## Code organisation

| File | Contents |
| --- | --- |
| `src/main.rs` | Program entry and the device-side flow (register access, DMA setup) |
| `src/lib.rs` | The **pure logic layer**: decoding codec capability bitmaps |
| `src/codec_route.rs` | Device-side execution of audio path resolution |
| `src/codec_amp.rs` | Device-side execution of pin, power, and gain configuration |

**Why the logic lives in a separate library**: decoding a capability bitmap is a **pure function** —
a register response in, a structured capability description out. Separating it from device access
makes it possible to verify the decoding exhaustively **without any device**.

Were it mixed into the device code, the only means of verification would be "run it on a VM and see
whether the printout looks right" — slow, and unable to cover boundary values a real device would
never return. Split out, the decoding logic carries **106 unit tests**, verifying every bit field.

## Observability

The driver writes heartbeats and diagnostics to the serial port. So that logging does not swamp an
interactive terminal, heartbeats **decay exponentially** — dense during startup, sparse once stable.
Error messages are not subject to that gating; failure evidence always gets printed.

## Honest boundaries

Failures to access a register or acquire a resource are **reported honestly**. Whether sound is
actually being produced is judged from codec responses and the advance of the playback position
register, not assumed — the driver does not claim success on insufficient evidence.

## Building

```bash
cargo build --release
cargo test --lib    # runs the pure logic layer's unit tests
```

## Related projects

- [`libsys`](https://github.com/BRX-Boruix/libsys) — the user-space syscall wrapper
- [`audiod`](https://github.com/BRX-Boruix/audiod) — the audio mixing daemon
- [`driverd`](https://github.com/BRX-Boruix/driverd) — driver auto-loading

## License

MIT License, copyright Yang Borui. See [LICENSE](LICENSE).
