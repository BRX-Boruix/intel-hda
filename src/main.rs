//! BORUIX `intel-hda`：Intel HD Audio (ICH6) 用户态驱动（UIO）。
//!
//! 目标（阶段三，承接阶段一 IRQ + 阶段二 DMA 两块地基）：以**用户态驱动**接管
//! QEMU 的 ICH6 HDA 控制器，真正播放声音——
//!   - `driver_register/driver_claim` 认领 HDA 设备（取得其 MMIO 寄存器窗口 +
//!     设备 IRQ 归属，阶段一 driver_irq_wait 收"缓冲播完"中断）；
//!   - `driver_dma_alloc` 分配 DMA 一致性缓冲装 PCM 音频（阶段二），把其物理地址
//!     写进声卡的 Buffer Descriptor List (BDL)；
//!   - 经 MMIO 窗口编程 CORB/RIRB、Stream Descriptor 启动播放，中断驱动而非轮询。
//!
//! 诚实契约：真实认领 /devices/list 中存在的 HDA 设备、真实分配 DMA 缓冲、真实写
//! 声卡寄存器、以真实可观测的播放状态/进度收尾；绝不伪报"已出声"。
//!
//! 当前状态：可编译的用户态裸机驱动骨架（与 driverd 同制：`#![no_std]`、导出
//! `user_main`、经 libsys 调 syscall）。完整的 HDA 控制器初始化 + BDL 播放逻辑
//! 为阶段三实装，分步在 QEMU ICH6 上验证。

#![no_std]
#![no_main]
extern crate alloc;

use libsys::*;

/// intel-hda 主流程（UIO 用户态驱动入口，init/driverd 经 exec 拉起）。
///
/// 骨架阶段：验证程序可装载、可运行即返回 0（受控空转退出）。阶段三在此
/// 展开认领 → DMA → BDL 播放的实际驱动循环。
#[unsafe(no_mangle)]
pub extern "C" fn user_main(_argc: isize, _argv: *const *const u8) -> i32 {
    let _ = write(STDOUT, b"[intel-hda] starting (stage-3 HDA user driver skeleton; audio logic lands next)\n");
    let _ = write(STDOUT, b"[intel-hda] built & running OK (no_std user driver entry)\n");
    0
}