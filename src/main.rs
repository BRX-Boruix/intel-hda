//! BORUIX `intel-hda`：Intel HD Audio (ICH6) 用户态声卡驱动（UIO，阶段三）。
//!
//! 以真实 UIO 驱动接管 QEMU `-device intel-hda` 的 ICH6 控制器（PCI 8086:2668,
//! class 04:03, 内核识别为 `pci-hda-*`）：
//!   1. 认领控制器并映射其 MMIO 窗口（driver_claim，不可缓存），读 GCTL/GCAP 确认 alive；
//!   2. 控制器复位（GCTL.CRST 置位→等待自清），取 STATESTS 得挂接 codec；
//!   3. 经**立即命令** IC/IR/IRS（0x60/0x64/0x68）向 codec 送 Verb（RESET/GET_PARAM
//!      等），读回真实响应；并以**CORB/RIRB 环形缓冲**复验同一条 Verb——IC 不经 DMA，
//!      CORB 必经 DMA 取命令，两条独立路径一致才算命令链路证实。
//!   4. 出音路径：枚举 codec 子树找音频输出转换器 → SET_STREAM_FORMAT / SET_CHANNEL_STREAMID
//!      → 填 440Hz PCM → BDL → 流描述符（CBL/LVI/FMT/BDLPL）→ RUN 起 DMA。
//!
//! 【编程顺序是语义的一部分】本驱动历史上多次出现"寄存器回读全对、设备行为却不对"，
//! 根因都是次序：基址必须在指针复位前落定；RINTCNT 必须非 0 才轮到取命令；
//! DPLBASE 必须在起流前编程。故下方各步骤按 HDA 规范次序编号，且每步都有回读护栏。
//!
//! 诚实：寄存器/资源失败如实报错；codec 响应与 DPIB/LPIB 推进是判据，绝不编造"已出声"。

#![no_std]
#![no_main]
extern crate alloc;

// 批次六 R2：路由求解的设备侧（读拓扑 + 下发连接选择）。
// 独立成模块而非塞进本文件：见 codec_route.rs 文件头说明。
mod codec_route;
// 批次六 R3：引脚/电源/增益的设备侧执行。
mod codec_amp;

use libsys::*;

// ---------- 控制器 MMIO 寄存器偏移（ICH6，源自 QEMU intel-hda-defs.h）----------
pub const REG_GCAP: u64 = 0x00;
pub const REG_GCTL: u64 = 0x08;
pub const GCTL_RESET: u32 = 1 << 0;
pub const REG_WAKEEN: u64 = 0x0c;
pub const REG_STATESTS: u64 = 0x0e;
pub const REG_GSTS: u64 = 0x10;
pub const REG_INTCTL: u64 = 0x20;
/// 【本仓修订】CIE（Controller Interrupt Enable，bit 31）：控制器级中断总闸。
/// 不置位则任何流的 BCIS 都不会推上 IRQ 线（与各流 SDCTL.IOCE 两级串联）。
pub const INTCTL_CIE: u32 = 1 << 31;
pub const REG_INTSTS: u64 = 0x24;
// 立即命令（IC/IR/IRS）。
pub const REG_IC: u64 = 0x60;   // Immediate Command Write
pub const REG_IR: u64 = 0x64;   // Immediate Response Read
pub const REG_IRS: u64 = 0x68;  // Immediate Command Status
pub const IRS_BUSY: u16 = 1 << 0;
pub const IRS_VALID: u16 = 1 << 1;
// CORB/RIRB（环形命令/响应缓冲，**设备 DMA 读 guest 内存**的独立路径）。
// 与立即命令 IC 不同：CORB 走 pci_dma_read，是验证设备 DMA 读是否工作的正交探针。
pub const REG_CORBLBASE: u64 = 0x40;
pub const REG_CORBUBASE: u64 = 0x44;
pub const REG_CORBWP: u64 = 0x48;
pub const REG_CORBRP: u64 = 0x4a;
pub const REG_CORBCTL: u64 = 0x4c;
pub const REG_CORBSTS: u64 = 0x4d;
pub const REG_CORBSIZE: u64 = 0x4e;
pub const REG_RIRBLBASE: u64 = 0x50;
pub const REG_RIRBUBASE: u64 = 0x54;
pub const REG_RIRBWP: u64 = 0x58;
// 【根因】RINTCNT（0x5a）：控制器"每处理 N 个响应产生一次中断"的计数阈值。
// QEMU 把它同时用作 **CORB 取命令的预算闸门**（intel-hda.c:intel_hda_corb_run）：
//     if (d->rirb_count == d->rirb_cnt) {           // 预算耗尽 -> 直接 return
//         dprint(d, 2, "%s: rirb count reached", __func__);
//         return;
//     }
//     ... 之后才真正 ldl_le_pci_dma(CORB[rp]) 并分派 ...
// 两个计数器初值都是 0，且 RINTCNT 的 regtab 条目**没有 .reset 值**（保持 0），
// 于是 0 == 0 恒真 —— corb_run **每次都在这道闸门上直接返回，从不读取 CORB**。
// 这就是长久以来"命令就在内存里、WP/RP 都对、设备却始终不取命令、RIRBSTS.OIS=0"
// 的唯一原因；也是 trace 里那句 rirb count reached 的真实含义
// （不是"应答已交付"，而是"预算已耗尽"）。
// 修法：把 RINTCNT 设为非 0（取环容量 256，使其在整个会话内远不会被耗尽）。
pub const REG_RINTCNT: u64 = 0x5a;
pub const REG_RIRBCTL: u64 = 0x5c;
pub const REG_RIRBSTS: u64 = 0x5d;
pub const REG_RIRBSIZE: u64 = 0x5e;
// 【实测校正】QEMU intel-hda 的 CORBCTL.RUN 是 **bit 1**（不是 bit 0）：
//   CORBCTL=0x1 → `intel_hda_corb_run: !run`；CORBCTL=0x2 → 进入 `corb ring empty`（真正运行）。
// 该位定义来自 QEMU intel-hda-defs.h 的 CORBCTL_RUN=(1<<1)；ACK 中断使能为 bit0。
pub const CORBCTL_RUN: u8 = 1 << 1;
pub const CORBCTL_IRQ: u8 = 1 << 0;
// RIRBCTL 同构：RUN 为 bit 1，bit 0 为 RIRBOIC（响应中断使能）。
pub const RIRBCTL_RUN: u8 = 1 << 1;
pub const RIRBCTL_IRQ: u8 = 1 << 0;

// ---------- codec 协议（源自同一 header）----------
// codec 命令 32-bit：(cad<<28)|(nid<<20)|(verb<<8)|payload
pub const AC_VERB_PARAMETERS: u32 = 0x0f00;
pub const AC_VERB_SET_CODEC_RESET: u32 = 0x7ff;
pub const AC_PAR_VENDOR_ID: u32 = 0x00;
pub const AC_PAR_NODE_COUNT: u32 = 0x04;   // 根节点子节点数（= FUNCTION_TYPE 之前的计数）
pub const AC_PAR_FUNCTION_TYPE: u32 = 0x05;
pub const AC_PAR_AUDIO_WIDGET_CAP: u32 = 0x09;
pub const AC_PAR_STREAM: u32 = 0x0b;
pub const AC_PAR_PCM: u32 = 0x0a;
pub const AC_PAR_CONNLIST_LEN: u32 = 0x0e;
// 连接列表读多字（AC_VERB_GET_CONNECT_LIST，每次回 8 个连接 + 尾字含长度）。
pub const AC_VERB_GET_CONNECT_LIST: u32 = 0x0f02;
pub const AC_PAR_PIN_CAP: u32 = 0x0c;
pub const AC_PAR_AMP_OUT_CAP: u32 = 0x12;

/// **MMIO 访问计数器**（第 9 项判别实验的直接证据）。
///
/// 为什么必须有它：把「空闲基线烧核」归因到「HDA 驱动轮询 MMIO」还是「QEMU 设备模型
/// 代价」，唯一的直接证据是**驱动自己发起**的 MMIO 次数。同文件里的 `rotations` 计的是
/// **BCIS 事件**（在 bcis 分支内累加），**不能**代表循环次数，故它无法排除「循环空转但
/// 收不到 BCIS」这一形态。本计数器在 6 个访问器里各加一次，配合 `stream_loop` 的 30 秒
/// 定时打印得到 `mmio/s`；与同一行的 `iters/s` 一比即可二选一。
pub static MMIO_OPS: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

#[inline]
fn mmio_tick() {
    MMIO_OPS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
}

// MMIO 访问：窗口映射为不可缓存 device_memory，须 volatile。
#[derive(Clone, Copy)]
pub struct HdaMmio { base: *mut u8, len: u64 }
unsafe impl Send for HdaMmio {}
impl HdaMmio {
    pub fn new(base: u64, len: u64) -> Self { HdaMmio { base: base as *mut u8, len } }
    #[inline]
    fn addr(&self, off: u64) -> *mut u8 { unsafe { self.base.add(off as usize) } }
    pub fn read32(&self, off: u64) -> Option<u32> {
        if off + 4 > self.len { return None; }
        mmio_tick();
        Some(unsafe { core::ptr::read_volatile(self.addr(off) as *const u32) })
    }
    pub fn read16(&self, off: u64) -> Option<u16> {
        if off + 2 > self.len { return None; }
        mmio_tick();
        Some(unsafe { core::ptr::read_volatile(self.addr(off) as *const u16) })
    }
    pub fn read8(&self, off: u64) -> Option<u8> {
        if off + 1 > self.len { return None; }
        mmio_tick();
        Some(unsafe { core::ptr::read_volatile(self.addr(off) as *const u8) })
    }
    pub fn write32(&self, off: u64, v: u32) { mmio_tick(); unsafe { core::ptr::write_volatile(self.addr(off) as *mut u32, v) } }
    pub fn write16(&self, off: u64, v: u16) { mmio_tick(); unsafe { core::ptr::write_volatile(self.addr(off) as *mut u16, v) } }
    pub fn write8(&self, off: u64, v: u8) { mmio_tick(); unsafe { core::ptr::write_volatile(self.addr(off) as *mut u8, v) } }
}

/// 详细诊断输出开关（bring-up 期默认开启，`--quiet` 关闭）。
///
/// 本驱动的价值在于**硬件 bring-up 的逐步取证**（CORB/RIRB 轮询、codec 枚举、
/// 放大器路由），故这些痕迹默认保留；但它在 init 的启动链里自动拉起，
/// 150 行输出会淹没 shell 提示符。带上 `--quiet`（或 init 传参）即可只留
/// 关键结论行。
static mut QUIET: bool = false;

/// 无条件输出（错误/结论行必须可见，不受 `--quiet` 影响）。
fn logln(msg: &[u8]) { let _ = write(STDOUT, msg); let _ = write(STDOUT, b"\n"); }

/// 详细诊断输出：**默认整体受 `QUIET` 门控**。
///
/// 本驱动的价值在于硬件 bring-up 的逐步取证（CORB/RIRB 轮询、codec 枚举、
/// 放大器路由），故痕迹默认保留；但它在 init 启动链里被自动拉起，百余行
/// 输出会淹没 shell 提示符。init 以 `--quiet` 拉起时只留结论行。
fn logf(args: core::fmt::Arguments) {
    // SAFETY: 单线程用户态驱动；QUIET 仅在启动解析参数时写一次。
    if unsafe { QUIET } {
        return;
    }
    let s = alloc::format!("{}", args);
    logln(s.as_bytes());
}

/// 控制器复位（ICH6/QEMU 握手）：先置 GCTL.CRST=1（assert），稍候再清 0
/// （deassert）。QEMU intel-hda 在 CRST 被清 0 时做 device_cold_reset（intel-hda.c
/// intel_hda_set_g_ctl）。返回复位后的 GCTL。
fn controller_reset(m: &HdaMmio) -> Result<u32, Error> {
    m.write32(REG_GCTL, GCTL_RESET);
    let _ = yield_now();
    let _ = yield_now();
    m.write32(REG_GCTL, 0);
    // 等复位落地（寄存器稳定）：轮询几次后读回。
    for _ in 0..10 { let _ = yield_now(); }
    m.read32(REG_GCTL).ok_or(Error::Io)
}

/// 经立即命令发一条 codec verb，返回 codec 响应（轮询 IRS.VALID，带界）。
fn codec_verb_ic(m: &HdaMmio, cad: u32, nid: u32, verb: u32, payload: u32) -> Result<u32, Error> {
    let cmd = ((cad & 0xf) << 28) | ((nid & 0x7f) << 20) | ((verb & 0xfff) << 8) | (payload & 0xff);
    // 就绪：IRS 非 BUSY（上一次响应已取走）。
    for _ in 0..100000 {
        let ics = m.read16(REG_IRS).ok_or(Error::OutOfRange)?;
        if ics & IRS_BUSY == 0 { break; }
        let _ = yield_now();
    }
    m.write32(REG_IC, cmd);
    m.write16(REG_IRS, IRS_BUSY); // 置 BUSY → QEMU 处理 ICW
    for _ in 0..1000000 {
        let ics = m.read16(REG_IRS).ok_or(Error::OutOfRange)?;
        if ics & IRS_VALID != 0 {
            return m.read32(REG_IR).ok_or(Error::OutOfRange);
        }
        let _ = yield_now();
    }
    Err(Error::Io)
}

/// CORB/RIRB 环形缓冲建立 + 一条经 CORB 发出的 codec verb。
///
/// **这是与 IC 正交的"设备 DMA 读 guest 内存"探针**：命令字由控制器经
/// pci_dma_read 从 CORB 取出（与 BDL 解析同一条 DMA 读路径）。若 CORB 也不响，
/// 说明设备 DMA 读整体不通；若 CORB 正常，则 BDL 侧问题在别处。
///
/// 返回 (corb_phys, rirb_phys, response_or_none)。
fn codec_verb_corb(
    m: &HdaMmio,
    cad: u32, nid: u32, verb: u32, payload: u32,
) -> Result<(u64, u64, Option<u32>), Error> {
    // 1. 分配 CORB(1KB) + RIRB(2KB) 一致性缓冲。
    let corb_v = driver_dma_alloc(4096)?;
    let corb_p = driver_dma_phys(corb_v)?;
    let rirb_v = driver_dma_alloc(4096)?;
    let rirb_p = driver_dma_phys(rirb_v)?;

    // 清零两块。
    unsafe {
        core::ptr::write_bytes(corb_v as *mut u8, 0, 4096);
        core::ptr::write_bytes(rirb_v as *mut u8, 0, 4096);
    }
    logf(format_args!("[intel-hda] CORB phys={corb_p:#x} RIRB phys={rirb_p:#x}\n"));

    // ---- 编程顺序（HDA 规范要求的次序，逐条对应下方步骤）----
    //   1) 停止取命令/应答：CORBCTL=0、RIRBCTL=0
    //   2) 设定环容量与 RINTCNT 预算
    //   3) 落定基址（在任何指针复位与使能之前）
    //   4) 指针复位：CORB RPST 序列、RIRB WPRST 序列
    //   5) 清状态位
    //   6) 使能 CORBCTL / RIRBCTL
    // 次序本身是语义的一部分：基址必须在复位前落定，RINTCNT 必须在使能前非 0，
    // 否则会出现"寄存器回读全对、设备行为却不对"的假象（本项目历史缺陷）。

    // 1. 先停 CORB/RIRB，避免复位过程与取命令并发。
    m.write8(REG_CORBCTL, 0);
    m.write8(REG_RIRBCTL, 0);

    // 2. 尺寸 256 项（CORBSIZE=2 → 256；RIRBSIZE=2 → 256）。
    m.write8(REG_CORBSIZE, 0x02);
    m.write8(REG_RIRBSIZE, 0x02);

    // 2b. 【根因修复】RINTCNT（0x5a）必须设为非 0。
    //     QEMU 的 intel_hda_corb_run() 在**读取任何 CORB 条目之前**有一道闸门：
    //         if (d->rirb_count == d->rirb_cnt) { "rirb count reached"; return; }
    //     rirb_count 与 rirb_cnt 初值均为 0（RINTCNT 的 regtab 条目无 .reset），
    //     故 0==0 恒真 —— 控制器每次都从这道闸门直接返回，**从不取 CORB 命令**。
    //     这与实测完全吻合：CORBWP=1/CORBRP=0/命令确在内存中，但设备不消费、
    //     RIRBSTS.OIS=0、trace 只有 "rirb count reached" 没有任何取命令行为。
    //     设为 256（= 环容量）后，闸门在整个会话内不会被误触发。
    //     注意：QEMU 的 RINTCNT regtab 条目 wmask=0xff（仅低 8 位可写），
    //     故必须写入 1..=255。写 256 会被掩码成 0，等于没写（实测踩过此坑）。
    //     取 255：远大于本驱动任何一次会话中的应答条数。
    m.write16(REG_RINTCNT, 255);
    let rintcnt_rb = m.read16(REG_RINTCNT).unwrap_or(0);
    logf(format_args!("[intel-hda] RINTCNT={rintcnt_rb} (must be non-zero; 0 会使控制器永不取 CORB)\n"));

    // 3. 基址（必须在任何指针复位与使能之前落定）。
    m.write32(REG_CORBLBASE, (corb_p & 0xffff_ffff) as u32);
    m.write32(REG_CORBUBASE, (corb_p >> 32) as u32);
    m.write32(REG_RIRBLBASE, (rirb_p & 0xffff_ffff) as u32);
    m.write32(REG_RIRBUBASE, (rirb_p >> 32) as u32);

    // 4a. CORB 指针复位：RPST=1 → WP=0 → RPST=0。
    m.write16(REG_CORBRP, 0x8000); // RPST=1
    for _ in 0..1000 { let _ = m.read16(REG_CORBRP); }
    m.write16(REG_CORBWP, 0x0000); // WP 归零（关键步骤）
    let _ = m.read16(REG_CORBWP);
    m.write16(REG_CORBRP, 0x0000); // RPST=0, RP=0
    let _ = m.read16(REG_CORBRP);
    // 4b. RIRB 指针复位：WPRST=1 → WP=0 → WPRST 清。
    m.write16(REG_RIRBWP, 0x8000);
    m.write16(REG_RIRBWP, 0x0000);
    let _ = m.read16(REG_RIRBWP);

    // 5. 清两个环的中断状态位（W1C）。
    m.write8(REG_CORBSTS, 0x1); // CORBSTS.CMEIE 清除位
    m.write8(REG_RIRBSTS, 0x5); // RIRBSTS.OIS|OVERRUN 清除位
    // 6. 使能：CORBCTL.RUN 启动取命令；RIRBCTL 启动应答写回。
    m.write8(REG_CORBCTL, CORBCTL_RUN);
    m.write8(REG_RIRBCTL, RIRBCTL_RUN | RIRBCTL_IRQ);
    // 回读基址/容量寄存器，确认控制器真的锁存了（而非被 wmask 静默截断）。
    // 这一步是"寄存器回读全对但行为不对"类缺陷的常规护栏。
    let rb_corbl = m.read32(REG_CORBLBASE).unwrap_or(0);
    let rb_rirbl = m.read32(REG_RIRBLBASE).unwrap_or(0);
    let rb_corbsz = m.read8(REG_CORBSIZE).unwrap_or(0);
    let rb_rirbsz = m.read8(REG_RIRBSIZE).unwrap_or(0);
    logf(format_args!(
        "[intel-hda] CORB/RIRB armed: CORBLBASE={:#x} RIRBLBASE={:#x} CORBCTL={:#x} RIRBCTL={:#x}\n",
        (corb_p & 0xffff_ffff) as u32,
        (rirb_p & 0xffff_ffff) as u32,
        m.read8(REG_CORBCTL).unwrap_or(0),
        m.read8(REG_RIRBCTL).unwrap_or(0)
    ));
    logf(format_args!(
        "[intel-hda] base readback: CORBLBASE={rb_corbl:#010x} (want {:#010x}) RIRBLBASE={rb_rirbl:#010x} (want {:#010x}) | CORBSIZE={rb_corbsz} RIRBSIZE={rb_rirbsz}\n",
        (corb_p & 0xffff_ffff) as u32,
        (rirb_p & 0xffff_ffff) as u32
    ));

    // 7. 写入命令到 CORB[1] 并推进 CORBWP 0→1。
    //    规范语义：CORBWP 指向**最后一条有效条目**；提交新命令须先写到 CORB[WP+1]，
    //    再把 WP 推进到该下标，控制器据此感知"有新命令"。
    let cmd = ((cad & 0xf) << 28) | ((nid & 0x7f) << 20) | ((verb & 0xfff) << 8) | (payload & 0xff);
    unsafe { core::ptr::write_volatile((corb_v as *mut u32).add(1), cmd) };
    // 确保 CORB 内容在推进 WP 之前对设备 DMA 可见（页表映射与内存序）。
    unsafe { core::arch::x86_64::_mm_sfence() };
    m.write16(REG_CORBWP, 1);

    // 8. 等 RIRB 应答。
    //    设备把应答写到 RIRB[(rirb_wp+1) & 0xff]，首个应答落在 slot 1。
    //    此处扫描全部 256 个 slot（不假设槽位），并给足 TCG 下 DMA 往返的时间。
    let mut resp = None;
    let mut resp_slot = usize::MAX;
    for round in 0..40u32 {
        for slot in 0..256usize {
            let lo = unsafe { core::ptr::read_volatile((rirb_v as *const u32).add(slot * 2)) };
            if lo != 0 {
                resp = Some(lo);
                resp_slot = slot;
                break;
            }
        }
        if resp.is_some() {
            logf(format_args!("[intel-hda] RIRB responded at round {round}\n"));
            break;
        }
        // 真实睡眠：让 QEMU 主循环推进并完成设备侧 DMA 写回。
        let _ = sleep(1_000_000);
    }
    logf(format_args!("[intel-hda] RIRB scan result slot={resp_slot} resp={resp:?}\n"));
    // 汇总诊断值。
    let corbrp = m.read16(REG_CORBRP).unwrap_or(0);
    let corbctl = m.read8(REG_CORBCTL).unwrap_or(0);
    let rirbwp = m.read16(REG_RIRBWP).unwrap_or(0);
    let rirbsts = m.read8(REG_RIRBSTS).unwrap_or(0);
    let corbsts = m.read8(REG_CORBSTS).unwrap_or(0);
    let rirbctl = m.read8(REG_RIRBCTL).unwrap_or(0);
    logf(format_args!(
        "[intel-hda] CORB phys={corb_p:#x} RIRB phys={rirb_p:#x} | CORBCTL={corbctl:#x} CORBRP={corbrp:#x} RIRBWP={rirbwp:#x} resp={:?}\n",
        resp
    ));
    // 【判据】RIRBSTS.OIS(bit0)=应答被覆盖未读；bit2=InInt。
    // 若 OIS 置位，说明控制器**确实交付过应答**（只是没落到我们读的页）；
    // 若全 0，说明控制器根本没走 RIRB 交付路径。
    logf(format_args!(
        "[intel-hda] status: RIRBSTS={rirbsts:#04x} (OIS={}) CORBSTS={corbsts:#04x} RIRBCTL={rirbctl:#04x}\n",
        (rirbsts & 1) != 0
    ));
    // 应答所在 slot 的原始 8 字节条目（QEMU 写 lo=response、hi=ex 两个字）。
    // 仅在确有应答时打印，避免无应答时输出误导性的全 0 行。
    if resp.is_some() {
        let s = resp_slot;
        let lo = unsafe { core::ptr::read_volatile((rirb_v as *const u32).add(s * 2)) };
        let hi = unsafe { core::ptr::read_volatile((rirb_v as *const u32).add(s * 2 + 1)) };
        logf(format_args!("[intel-hda] RIRB[{s}] lo={lo:#010x} hi={hi:#010x}\n"));
    }
    // corb_v / rirb_v 的所有权保留到进程存活期：CORB/RIRB 必须在整个会话
    //（含后续 codec 枚举）中持续有效，故此处**不释放**。一旦释放，内核会回收这些帧
    // 并在其上重建页表，控制器 DMA 将读到无关数据（本项目历史缺陷）。
    // 进程退出时由内核统一回收。
    let _ = (corb_v, rirb_v);
    Ok((corb_p, rirb_p, resp))
}

/// 从 /devices/list 找出 HDA 控制器设备名（name 以 "pci-hda" 开头）。
/// 返回找到的名字；无则 None（如实：控制器不在总线上）。
fn find_hda_device() -> Option<alloc::string::String> {
    let bytes = read_to_end("/devices/list").ok()?;
    let text = core::str::from_utf8(&bytes).ok()?;
    let mut parser = libsys::json::JsonParser::new(text);
    let val = parser.parse().ok()?;
    if let libsys::json::JsonValue::Array(items) = val {
        for it in items {
            if let libsys::json::JsonValue::Object(fields) = it {
                let mut name = None;
                for (k, v) in fields {
                    if k == "name" { if let libsys::json::JsonValue::String(s) = v { name = Some(s); } }
                }
                if let Some(n) = name {
                    if n.as_bytes().starts_with(b"pci-hda") { return Some(n); }
                }
            }
        }
    }
    None
}

/// GCAP 解码：输出流数 OSS = 高 4 位区。
fn gcap_summary(gcap: u16) -> alloc::string::String {
    let oss = ((gcap >> 12) & 0xf) + 1;
    let iss = ((gcap >> 8) & 0xf) + 1;
    let bss = ((gcap >> 3) & 0x1f) + 1;
    let nsdo = ((gcap >> 1) & 0x3) + 1;
    alloc::format!("OSS={oss} ISS={iss} BSS={bss} SDO={nsdo}")
}

/// 解码 AC_WCAP_TYPE -> 简短名。
fn widget_type_name(t: u32) -> &'static str {
    match t { 0x00 => "AudioOut", 0x01 => "AudioIn", 0x02 => "AudioMix", 0x03 => "AudioSel", 0x04 => "PinComplex", 0x05 => "Power", 0x06 => "VolumeKnob", 0x07 => "Beep", 0x0f => "Vendor", _ => "?" }
}


// ---------- 播放用流描述符 ----------
// ST_REG(i,off) = 0x80 + i*0x20 + off。i 是**全局流索引**，不是"第几个输出流"。
//
// 【关键】HDA 规范的双向控制器索引分配：当 GCAP 同时报告 ISS>0 与 OSS>0 时，
// **输出流的起始索引 = ISS + 1**（输入流独占 0..=ISS）。QEMU intel-hda 正是按此
// 计算 first_oustream = iss + 1。
// 实测本控制器 GCAP=0x4401 → OSS 字段=1（2 条输出流）、ISS 字段=4（5 条输入流），
// 故首个输出流索引 = 5，描述符基址 = 0x80 + 5*0x20 = 0x120。
// （历史上曾硬编码索引 4 → 0x100，那实际是**输入流**描述符：CBL/BDLPL 等通用寄存器
//   照样锁存回读正确，但该流不做输出搬运，故 LPIB 恒 0、BDL 永不被消费。）
// 输出流描述符基址**不在此硬编码**：由 `hda_out_stream_location()` 依 GCAP 实测推导
// （见该函数）。历史上此处曾硬编码索引 4/6，二者都错，且导致 LPIB 位置缓冲读到
// 别的流的槽位。索引一律以 GCAP 推导值为准。
pub const SD_REG_CTL: u64 = 0x00;
pub const SD_CTL_STREAM_RESET: u32 = 1 << 0;
pub const SD_CTL_DMA_START: u32 = 1 << 1;
/// 【本仓修订】IOCE（Interrupt On Completion Enable，SDCTL bit 2）：BCIS 交付
/// 给 host 的唯一开关（HDA 规范 §3.3.9）。旧版缺此位——DMA 在跑、LPIB 在动，
/// 但每个 BDL 条目播完都不产生中断，stream_loop 永远等不到完成通知，ring 永不
/// commit → 写者 EAGAIN stall（所有者实测"audio device stalled"的根因）。
pub const SD_CTL_IOCE: u32 = 1 << 2;
pub const SD_CTL_TAG_SHIFT: u32 = 20;
pub const SD_CTL_TAG_MASK: u32 = 0xf << 20;
// 流状态字节（SD_STS，字节寄存器，偏移 +3）。规范 §3.3.3：
//   bit0-1 : FIFO 错误 / FIFO 就绪（FIFORDY）
//   bit2   : BCIS —— 缓冲完成中断状态（**A3 中断驱动的主判据**）
//   bit3   : FIFOE —— FIFO 错误
//   bit4   : DESE —— 描述符错误
//
// 【修正】此前写作 `SD_STS_FIFO_READY = 1 << 5`，与规范不符（FIFORDY 在 bit1）。
// 该常量从未被使用，故一直没暴露——A3 起要真正读 SD_STS，必须先改正，
// 否则等中断时会等一个永远不置位的位。
pub const SD_REG_STS: u64 = 0x03;
/// FIFO 就绪（规范 bit1）。
pub const SD_STS_FIFORDY: u32 = 1 << 1;
/// 缓冲完成中断状态：**A3 双缓冲轮转的驱动事件**。
pub const SD_STS_BCIS: u32 = 1 << 2;
/// FIFO 错误。
pub const SD_STS_FIFOE: u32 = 1 << 3;
/// 描述符错误（BDL 条目非法）。起流后若置位，说明描述符编程有误。
pub const SD_STS_DESE: u32 = 1 << 4;
// 【本仓修订·勘误】旧版此处的 "SD_REG_ICS(偏移+2) / SD_ICS_IE(bit0) 中断使能"
// 是**不存在的寄存器语义**：偏移 +2 落在 SDCTL 的 bits 16-23（保留区），向它
// 写 "IE" 对中断交付毫无作用。BCIS 的使能位是 **SDCTL.IOCE（bit 2）**，已随
// 起流写入。此错误正是"DMA 在跑但永远等不到 BCIS"stall 的根因。
// 流位置缓冲（SD_LPIB，偏移 +4）：控制器写入的当前 DMA 字节位置。
// 规范建议优先读 DPIB（下方 DPLBASE 指向的控制器级位置缓冲），此处保留偏移定义。
pub const SD_REG_LPIB: u64 = 0x04;
pub const SD_REG_CBL: u64 = 0x08;
pub const SD_REG_LVI: u64 = 0x0c;
pub const SD_REG_FMT: u64 = 0x12;
pub const SD_REG_BDLPL: u64 = 0x18;
pub const SD_REG_BDLPU: u64 = 0x1c;

// 控制器级 DMA 位置缓冲基址（DPLBASE/DPUBASE）。规范要求**流未运行**时编程：
// 起流后再写会打断引擎状态机（此前把这段放在 RUN 之后，是顺序缺陷）。
pub const REG_DPLBASE: u64 = 0x70;
pub const REG_DPUBASE: u64 = 0x74;

/// 由 GCAP 推出**首个输出流**的描述符基址（HDA 规范索引分配）。
///
/// GCAP: bit0-7 = OSS(输出流数-1)，bit8-11 = ISS(输入流数-1)，bit12 = BSS。
/// 规范：双向控制器（ISS>0 且 OSS>0）下，输入流占用索引 0..=ISS，输出流自 ISS+1 起。
/// 单向控制器（ISS==0）则输出流自索引 0 起。
/// 返回 (首个输出流索引, 描述符基址)，基址 = 0x80 + index*0x20。
///
/// 索引同时用于经 DPIB 读 LPIB 时的槽位偏移（QEMU 写 dp_lbase + 8*index），
/// 故必须与基址**同源**推导，避免两处各自硬编码而彼此不一致（历史缺陷）。
fn hda_out_stream_location(m: &HdaMmio) -> Result<(u64, u64), Error> {
    let gcap = m.read16(REG_GCAP).ok_or(Error::OutOfRange)?;
    let oss = gcap & 0x0f;              // 输出流条数 - 1（字段 0 表示 1 条）
    let iss = (gcap >> 8) & 0x0f;       // 输入流条数 - 1（字段 0 表示 1 条）
    let n_in = iss as u64 + 1;          // 输入流条数
    // 规范索引分配：存在输入流时输入占索引 0..n_in，输出自 n_in 起；否则输出自 0 起。
    let first_out = if n_in > 0 { n_in } else { 0 };
    logln(
        alloc::format!(
            "[intel-hda] GCAP={gcap:#06x} OSS={oss} ISS={iss} -> first OUT index={first_out} base={:#x}",
            0x80 + first_out * 0x20
        )
        .as_bytes(),
    );
    Ok((first_out, 0x80 + first_out * 0x20))
}

// ---------- R1：音频格式字的**各字段**与其**断言值**（S13 零魔法值）----------
//
// 此前这里是一个裸的 `0x11`，注释写着"2ch/16bit/48k"——但没有任何东西**验证**
// 它确实等于该含义，也没有任何东西验证**设备支持**它。两个问题都存在：
//   * 编码错一位 -> 设备按错误格式解码 -> 噪声（不是报错，极难定位）；
//   * 设备不支持该格式 -> 静音（同样不报错）。
//
// 修法：把格式字按 AC_FMT 规范拆成命名字段，由字段**算出** STREAM_FMT；
// 再用 `query_and_gate_format` 向 codec 求证它确实支持这组参数。
//
// AC_FMT 布局（规范 §3.7.1，16 位）：
//   bit0..3  ：通道数 - 1
//   bit4..6  ：位宽编码（0=8,1=16,2=20,3=24,4=32）
//   bit7     ：保留（0）
//   bit8..10 ：采样率编码（0=48k,1=44.1k,2=32k,3=22.05k,4=16k,5=11.025k,6=8k）
//   bit11..13：倍数（x1=0, x2=1, x4=2）
//   bit14    ：保留（0）
//   bit15    ：流类型（0=PCM, 1=非PCM）
// 各字段的**唯一定义在 lib.rs**（S15）：那里是纯逻辑，可被宿主测试穷举验证
// 位打包是否正确。此处只做别名，不重复定义数值。
pub use intel_hda::{
    FMT_BITS_CODE_16, FMT_MULT_X1, FMT_RATE_CODE_32K, FMT_RATE_CODE_44K1, FMT_RATE_CODE_48K,
    make_format_word, parse_format_word, WIDGET_AUDIO_OUTPUT, WIDGET_PIN_COMPLEX,
};

/// 本驱动声明要用的音频参数（**断言值**，与能力位图比对）。
pub const FMT_CHANNELS: u32 = 2;      // 立体声
pub const FMT_BITS: u32 = 16;         // 16 位样本

/// 采样率：**48000 Hz**。
///
/// **为何是 48000 而非 44100**（实测裁决，非偏好）：曾尝试改为 44100 以匹配
/// QEMU wav 后端落盘的 WAV 速率，但**codec 拒绝了**——下发 `0x0111`（44.1k）
/// 后回读得到 `0x0011`（48k），说明 QEMU 的 hda-output codec 内部固定 48kHz。
/// R1 的门禁据回读如实**拒绝起流**（而非按错误格式硬跑），这正是它存在的意义。
///
/// 结论（诚实记录，见 unittodo9 批次三）：QEMU 在 codec(48k) 与 wav 后端(44.1k)
/// 之间**内部重采样**，故"落盘 WAV 与写入逐字节一致"这一最强判据在 QEMU 上
/// **无法达成**。这不是驱动缺陷，而是 QEMU 的模型限制。
pub const STREAM_RATE_HZ: u32 = FMT_RATE_HZ;
pub const FMT_RATE_HZ: u32 = 48000;   // 48kHz（codec 实际接受的速率）

/// AC_FMT 采样率编码（供 `make_format_word` 使用，随 `FMT_RATE_HZ` 而变）。
///
/// 这个映射**不是** 0/1/2 顺序对应 48k/44.1k/32k 的猜测——它取自规范
/// §3.7.1.2 的 `AC_FMT_BASE_*` 定义。若改了 `FMT_RATE_HZ` 却忘了改这里，
/// 下面的 `const _: () = assert!(...)` 会在**编译期**报错。
pub const FMT_RATE_CODE: u32 = FMT_RATE_CODE_48K;

// 编译期一致性护栏：采样率与其编码必须对应，否则格式字会指向另一个速率
// （设备按错误速率解码 -> 音调不对，且不报错）。S13/S19。
const _: () = assert!(
    (FMT_RATE_HZ == 48000 && FMT_RATE_CODE == FMT_RATE_CODE_48K)
        || (FMT_RATE_HZ == 44100 && FMT_RATE_CODE == FMT_RATE_CODE_44K1)
        || (FMT_RATE_HZ == 32000 && FMT_RATE_CODE == FMT_RATE_CODE_32K),
    "FMT_RATE_HZ 与 FMT_RATE_CODE 必须一一对应（规范 §3.7.1.2）"
);

/// 音频格式字：2ch/16bit/48k。由命名字段**算出**，不再是裸字面量。
///
/// 等价性由宿主测试 `fmt_word_matches_the_historically_hardcoded_value` 保证：
/// 它断言此为 `0x11`——即改造前后逐位一致。
pub const STREAM_FMT: u32 = make_format_word(FMT_CHANNELS, FMT_BITS_CODE_16, FMT_RATE_CODE, FMT_MULT_X1);
pub const STREAM_TAG: u32 = 1;

/// R1 求证用的断言值（供 `query_and_gate_format` 使用，S15 单点定义）。
/// `STREAM_RATE_HZ` 已在上方随 `FMT_RATE_HZ` 定义，此处不重复（避免两个事实源）。
pub const STREAM_BITS: u32 = FMT_BITS;
pub const STREAM_CHANNELS: u32 = FMT_CHANNELS;

// codec verb 扩展常量。
pub const AC_VERB_SET_STREAM_FORMAT: u32 = 0x200;
pub const AC_VERB_SET_CHANNEL_STREAMID: u32 = 0x706;
pub const AC_VERB_GET_STREAM_FORMAT: u32 = 0x0a00;
pub const AC_VERB_GET_CONV: u32 = 0x0f06;

// 【A3 已移除】旧的一次性播放路径（fill_sine / make_sine_table / start_playback）。
//
// 保留此注记而非静默删除，是为了让"这里为什么少了东西"可被追溯。旧路径用
// fill_sine() **凭空生成**正弦——它不是任何真实数据源，因此无法证明"写进去的
// 字节被设备播出来了"。A3 的流式路径数据全部来自 ring（AUDIO_FETCH），这才
// 让逐字节比对成为可能（QEMU -audiodev wav 落盘 vs 写入内容）。
//
// 删除而非 #[allow(dead_code)] 保留：留着会让人以为系统里还有两条播放路径。

/// R1：读 codec 能力位图并**用它们裁决格式**（plan §11.2 步骤 2）。
///
/// **S16（能力协商）**：本函数的存在意义是消灭硬编码。此前驱动直接写死
/// `STREAM_FMT = 0x11`（48kHz/16bit/2ch）并假设设备支持——从没问过硬件。
/// 在 QEMU 上恰好成立，换个 codec 就是静音或噪声。
///
/// 返回 `(能否起流, 理由)`：理由字符串用于日志，使"为什么拒绝"可诊断，
/// 而不是只有一句笼统的失败。
fn query_and_gate_format(mmio: &HdaMmio, cad: u32, conv: u32) -> (bool, alloc::string::String) {
    use intel_hda::*;

    // 1. AC_PAR_PCM：支持的采样率位图 / 位宽位图。
    let pcm_raw = codec_verb_ic(mmio, cad, conv, AC_VERB_PARAMETERS, AC_PAR_PCM).unwrap_or(0);
    let pcm = decode_pcm_caps(pcm_raw);
    logf(format_args!(
        "[intel-hda] R1 {} caps: AC_PAR_PCM=0x{pcm_raw:08x} rate_mask=0x{:04x} bits_mask=0x{:02x}\n",
        fmt_widget_kind(conv),
        pcm.rate_mask,
        pcm.bits_mask
    ));
    // 逐条列出声明支持的位宽（如实打印，不筛选）。
    for (i, d) in PCM_BITS_BITMAP.iter().enumerate() {
        if pcm.bits_mask & (1 << i) != 0 {
            logf(format_args!("[intel-hda] R1   supported depth: {d} bit\n"));
        }
    }
    // 逐条列出声明支持的采样率（**如实打印，不筛选**）。
    for (i, r) in PCM_BASE_RATES.iter().enumerate() {
        if pcm.rate_mask & (1 << i) != 0 {
            logf(format_args!("[intel-hda] R1   supported rate: {r} Hz\n"));
        }
    }
    for (i, r) in PCM_HIGH_RATES.iter().enumerate() {
        if *r != 0 && pcm.rate_mask & (1 << (8 + i)) != 0 {
            logf(format_args!("[intel-hda] R1   supported rate: {r} Hz\n"));
        }
    }

    // 2. AC_PAR_STREAM：支持的流格式（PCM=bit0）。
    let st_raw = codec_verb_ic(mmio, cad, conv, AC_VERB_PARAMETERS, AC_PAR_STREAM).unwrap_or(0);
    let st = decode_stream_caps(st_raw);
    logf(format_args!(
        "[intel-hda] R1 AC_PAR_STREAM=0x{st_raw:08x} pcm={} ac3={} float32={} bidir={} rate_min={}k rate_max={}k\n",
        st.pcm, st.ac3, st.float32, st.bidir,
        st.rate_min_mult * 8, st.rate_max_mult * 8
    ));

    // 3. AC_PAR_CONNLIST_LEN：连接项条数（路由求解用；此处如实报告）。
    let cl_raw = codec_verb_ic(mmio, cad, conv, AC_VERB_PARAMETERS, AC_PAR_CONNLIST_LEN).unwrap_or(0);
    let (cl_len, cl_short) = decode_connlist_len(cl_raw);
    logf(format_args!(
        "[intel-hda] R1 AC_PAR_CONNLIST_LEN=0x{cl_raw:08x} -> {cl_len} entries (short_form={cl_short})\n"
    ));

    // 4. **用能力位图裁决**，而不是硬编码假设。
    let mut reasons: alloc::vec::Vec<&str> = alloc::vec::Vec::new();
    if !st.pcm {
        reasons.push("codec did not declare PCM support (AC_PAR_STREAM bit0)");
    }
    if !pcm_supports_rate(&pcm, STREAM_RATE_HZ) {
        reasons.push("codec did not declare 48000 Hz in AC_PAR_PCM rate mask");
    }
    if !pcm_supports_depth(&pcm, STREAM_BITS) {
        reasons.push("codec did not declare 16-bit in AC_PAR_PCM bits bitmap");
    }
    // 声道数**不在** AC_PAR_PCM 里（见 lib.rs 的修正注记）。此处显式说明为何
    // 不做声道门禁：声道能力由 widget 的 AC_PAR_AUDIO_WIDGET_CAP bit0 声明，
    // 而 `run()` 已用 `stereo == 1` 筛过转换器。再加一道基于**错误位域**的
    // 第二判据，比不检查更危险——它会以一个看似更严的理由拒绝正确的配置。
    let _ = STREAM_CHANNELS;
    if reasons.is_empty() {
        (true, alloc::string::String::from("all format gates passed"))
    } else {
        let mut s = alloc::string::String::new();
        for (i, r) in reasons.iter().enumerate() {
            if i > 0 { s.push_str("; "); }
            s.push_str(r);
        }
        (false, s)
    }
}

/// 把 widget 类型码转成短标签（仅用于日志对齐）。
fn fmt_widget_kind(nid: u32) -> alloc::string::String {
    alloc::format!("node{nid}")
}

/// R1：报告引脚能力（`AC_PAR_PIN_CAP`），为批次四的路由求解提供事实基础。
///
/// 本批次**只读不写**：把能力如实记录，不据此改变行为。理由是路由求解
/// （plan §11.2 步骤 3）是独立的、更大的工作项，混在 R1 里会让"能力查询"
/// 这个已经做对的东西无法单独验收（S24 单组件专注）。

// ---------- A3：流式播放引擎 ----------

/// 双缓冲每半块的字节数：16 KiB。
///
/// 为何选 16 KiB：48kHz/16bit/立体声 = 192000 B/s，16 KiB ≈ 85ms 音频。
/// 这个深度足以吸收调度抖动（中断迟到几十毫秒也不至于欠载），又不至于
/// 让"停流"后还要等太久才静音。
pub const STREAM_CHUNK_BYTES: usize = 16 * 1024;

/// 流式播放的运行时状态。
struct StreamState {
    /// 双缓冲轮转状态机（纯逻辑，已单测）。
    db: intel_hda::DoubleBuffer,
    /// 每半块的 DMA 缓冲用户 VA（2 条）。
    buf_va: [u64; intel_hda::BDL_ENTRIES],
    /// BDL 页的用户 VA（CPU 侧可读回，用于运行期核对描述符是否仍如我们所写）。
    ///
    /// **为何带进来**（S15）：`stream_loop` 的心跳需要读回 BDL 首条以证明
    /// "IOC 位仍在设备可见内存里"。此前该地址只存在于 `start_streaming_playback`
    /// 的局部作用域，运行期无法核对——而"描述符的 IOC 丢了"恰恰是最难
    /// 定位的一类故障（DMA 照跑、不报错、只是没有完成中断）。
    bdl_va: u64,
    // 注：物理地址**不进** StreamState。BDL 在起流前已按物理地址编程完毕，
    // 运行期轮转只需虚拟地址（CPU 侧填数据）。曾把 buf_phys 存进来，编译期
    // 警告指出它**从未被读取**——那是无效状态，已删除。需要时由 buf_va 重新
    // `driver_dma_phys` 取得，那才是单一事实源（S15）。
    /// 每块**真实**取到的字节数（补静音部分不计）。
    ///
    /// **为何必须逐块记账**：`commit(n)` 的 `n` 只能是"该块真实从 ring 取走的
    /// 字节数"。若按块容量（16384）提交，而实际只取到 256，内核会**正确拒绝**
    /// （InvalidParam）——因为提交量不能超过"已取未提交"水位（S19）。
    /// 用真实值记账，提交量永远与取走量一致。
    chunk_filled: [usize; intel_hda::BDL_ENTRIES],
    /// 已成功 fetch 并写入缓冲的总字节数（证据用）。
    fetched_total: u64,
    /// 已 commit 的总字节数（证据用）。
    committed_total: u64,
    /// 已处理的 BCIS 次数（活性校验用，见 `stream_loop`）。
    rotations: u64,
    /// **真中断**轮数：`driver_irq_wait` 以"有中断"返回的次数（无上限累计）。
    ///
    /// **为何必须无上限**（TODO §6.12.1 的教训）：先前只用 `rotations <= 4`
    /// 打印前四次轮转，于是"第 5 次以后没打印"与"第 5 次以后没发生"**无法
    /// 区分**——这恰好掩盖了本部件的核心故障（BCIS 到底交付了几次）。
    /// 计数不设上限，且随心跳一并披露，使"没打印"不再等于"没发生"。
    irq_hits: u64,
    /// **超时**轮数：`driver_irq_wait` 以"无中断"返回的次数（无上限累计）。
    /// 与 `irq_hits` 一起构成"中断交付率"，是 half-drop 协议是否闭合的直接证据。
    irq_timeouts: u64,
    /// 首次 BCIS 时的 LPIB（作为"是否前进"的基线）。
    first_lpib: usize,
    /// LPIB 是否已证实前进过（**DMA 在消费**的直接证据）。
    lpib_advanced: bool,
    /// **自上次心跳打印以来是否收到过 BCIS**（跨轮聚合，非单轮结果）。
    ///
    /// **为何要聚合**：心跳指纹需要的是"形态"，而单轮的 `got_irq`/`bcis` 是
    /// **瞬时结果**——中断到达那一轮为真、其余轮为假，于是在真/假间高频交替。
    /// 实测把它放进指纹会让档位被反复重置（50 秒 994 行里有 289 行落在最密档，
    /// 两类取值各占约一半）。聚合后它只在"从断供转为供数"这类真实事件上翻转。
    ///
    /// 由 `stream_loop` 在打印时清空。
    bcis_since_print: bool,
}

/// 把 PCM 写入指定的 DMA 缓冲（可能不足一整块，余下补静音）。
///
/// 返回实际写入的**真实数据**字节数。补静音的部分不计入——它是"没数据"
/// 的填充，统计时必须与之区分，否则欠载会被伪装成"数据充足"。

/// 把 DMA 缓冲的前 `n` 字节打印成 hex（诊断用，便于与写端逐字节比对）。
///
/// **为何需要**：A3 的最终判据是"写进去的字节被设备播出来了"。当外部抓取
/// （QEMU -audiodev wav）拿到的内容与预期不符时，必须能**定位断层在哪一段**：
///   ring 里对不对？→ DMA 缓冲里对不对？→ 设备播出来对不对？
/// 只在驱动侧读回 DMA 缓冲，才能把"驱动搬错了"与"设备/后端播错了"分开。
/// 否则只能猜，那等于没有诊断。
/// How many BCIS rotations between steady-state PCM samples.
///
/// Each rotation is one buffer period (CBL = 0x8000 bytes = 32768 frames, about
/// 0.68s at 48kHz). Sampling every 4 rotations therefore gives a reading roughly
/// every 2.7s: frequent enough to see a volume change take effect, sparse enough
/// not to flood the log over a long run.
const SAMPLE_EVERY_ROTATIONS: usize = 4;

/// Dump the first `n` signed 16-bit samples of a DMA buffer, in decimal.
///
/// Decimal rather than hex here on purpose: these are read to judge AMPLITUDE, and
/// amplitude is far easier to compare as `8191 -> 4095 -> 2047` than as `1fff ->
/// 0fff -> 07ff`. The hex dumps elsewhere exist for byte-level pattern matching,
/// which is a different job.
fn dump_dma_samples(tag: &str, va: u64, n: usize) {
    logf(format_args!("[intel-hda] {tag}: "));
    let mut i = 0usize;
    while i < n {
        let lo = unsafe { core::ptr::read_volatile((va as *const u8).add(i * 2)) } as u16;
        let hi = unsafe { core::ptr::read_volatile((va as *const u8).add(i * 2 + 1)) } as u16;
        let s = (lo | (hi << 8)) as i16;
        logf(format_args!("{s} "));
        i += 1;
    }
    logln(b"| s16 x8");
}

fn dump_dma_head(tag: &str, va: u64, n: usize) {
    let p = va as *const u8;
    logf(format_args!("[intel-hda] A3 dump {tag} first {n} bytes:\n"));
    let mut i = 0usize;
    while i < n {
        let mut line = alloc::string::String::new();
        let chunk = core::cmp::min(16, n - i);
        for k in 0..chunk {
            let b = unsafe { core::ptr::read_volatile(p.add(i + k)) };
            line.push_str(&alloc::format!("{b:02x} "));
        }
        logf(format_args!("[intel-hda] A3 dump   +{i:04x}: {line}\n"));
        i += chunk;
    }
}

/// A3 数据通路自证：DMA 缓冲里的内容 **必须** 与 ring 里的内容逐字节一致。
///
/// 做法：取一份**影子副本**——填写前先把要写入的字节留一份，填写后读回 DMA
/// 缓冲，逐字节比对。比对失败即如实报告（说明 memcpy/DMA 地址/长度有误）。
///
/// 这不是"自测通过就算完"：它只证明**驱动搬得对**，不证明设备播得对。
/// 设备侧仍必须有独立证据（WAV 抓取 / 示波器）。二者缺一不可。
fn verify_chunk_matches_ring(dst_va: u64, want: usize) -> bool {
    // 影子副本：从用户视角"应该"出现在 DMA 缓冲里的字节。
    let mut shadow = alloc::vec::Vec::new();
    if shadow.try_reserve_exact(want).is_err() {
        return false;
    }
    shadow.resize(want, 0u8);
    // 从 ring peek 一份（不消费、不推进读指针，故不影响真实数据流）。
    match libsys::audio::fetch(&mut shadow) {
        Ok(_) => {}
        Err(_) => return false,
    }
    // 读回 DMA 缓冲，逐字节比对。
    let p = dst_va as *const u8;
    for i in 0..want {
        let got = unsafe { core::ptr::read_volatile(p.add(i)) };
        if got != shadow[i] {
            logf(format_args!(
                "[intel-hda] A3 verify MISMATCH at +{i}: dma={got:02x} ring={:02x}\n",
                shadow[i]
            ));
            return false;
        }
    }
    true
}


/// ring 当前是否**确有**可消费数据（读 `status` 的 `used` 字段，S15 单一事实源）。
///
/// 只用于**起流前预填**的"要不要现在打扰内核"判定：无数据时提前返回，
/// 避免进入 `fetch` 的阻塞分支而睡在起流之前。
///
/// **失败即报 false**（宁可当作无数据补静音先起流）：`status` 读不到说明
/// 音频节点这一层出了问题，此时**不该**在预填阶段阻塞——起流后 `stream_loop`
/// 会以 BCIS 为节拍继续尝试，真实故障会由那里的欠载计数与日志如实暴露。
/// 绝不在读不到状态时假装"有数据"然后把 0 字节当数据交付。
fn ring_has_data() -> bool {
    const STATUS_PATH: &str = "/devices/audio/dsp/status";
    // **不用 `read_to_end`**：它内部 `Vec::new` + 逐块 extend，依赖调用方堆
    // 已就绪；驱动在 bring-up 早期调用本函数时，堆未必可用（且无谓地分配）。
    // 这里用固定栈缓冲，与 `libsys::read_dir` 同手法（S31 最小足迹）。
    let Ok(fd) = libsys::open(STATUS_PATH, libsys::OpenFlags::READ_ONLY, libsys::Permissions::readonly()) else {
        return false;
    };
    let mut buf = [0u8; 512];
    let n = match libsys::read(fd, &mut buf) {
        Ok(n) => n,
        Err(_) => {
            let _ = libsys::close(fd);
            return false;
        }
    };
    let _ = libsys::close(fd);
    let v = &buf[..n];
    // 朴素子串匹配：找 \"used\":N，N != 0 即认为有数据。
    // 与 init 判 `\"attached\":true` 同一手法（不引入 JSON 解析依赖）。
    let needle = b"\"used\":";
    let mut i = 0usize;
    while i + needle.len() < v.len() {
        if &v[i..i + needle.len()] == needle {
            let mut j = i + needle.len();
            let mut any = false;
            let mut nz = false;
            while j < v.len() && v[j].is_ascii_digit() {
                any = true;
                if v[j] != b'0' {
                    nz = true;
                }
                j += 1;
            }
            return any && nz;
        }
        i += 1;
    }
    false
}

/// 从 ring 取至多 `want` 字节填入 DMA 缓冲，不足部分补静音；返回**真实**取到的字节数。
///
/// **本函数永不阻塞**，两个调用点（起流前预填、运行期 `stream_loop`）都是如此。
/// 这是本轮根治的结论，理由分两条、指向同一个判断：
///
/// ## 一、起流前的预填不能等（启动期缺陷）
///
/// 驱动在 `attach()` 之后、起流之前就要预填两块，而此刻生产者（如 `audiofile`）
/// **还没写出任何数据**。阻塞式 fetch 会让驱动**睡在起流之前**——实测日志顺序：
/// ```text
/// [audio] pid=4 fetch blocking on empty ring
/// [audio] pid=4 switched out (asleep)
/// [dma] alloc pid=4 ...        <- 之后才开始起流
/// ```
/// 起流因此被推迟到生产者之后，其间 ring 被灌满并持续背压，播放从第一个块起
/// 就落在欠载边缘。
///
/// ## 二、运行期的 `stream_loop` 同样不能等（本轮根治）
///
/// 初版只修了预填，`stream_loop` 仍用阻塞式 fetch，于是**开机后无人播放时**
/// 每 500ms 稳定打印上面那两行、**永不停止**。当时把它当成"日志太吵"，
/// 但它是**语义错误**：
///
/// `stream_loop` 的职责是"让 DMA 不断粮"，它是**时钟源**，不是"等数据"的
/// 消费者。拿不到数据时的正确行为是**立刻补静音续播**；阻塞会让 BDL 的填充
/// 整整推迟一个超时周期（500ms ≈ 6 个硬件周期），硬件在这段时间播的是
/// **上一轮的陈旧缓冲**——"卡顿/电流声"与"日志刷屏"是同一根因的两种表现。
///
/// 那"我确实在放音、只是暂时没跟上"要不要等？在 `stream_loop` 里**判不出**：
/// 它从**开机起就在跑**（bring-up 即起流，这是对的——DMA 必须始终有 BDL 可
/// 消费），此刻根本没有任何生产者，没有任何信号能区分"无人播放"与"播放中
/// 短暂欠载"。既然判不出，就不该赌——宁可补静音并**如实计欠载**，也不让
/// 供粮停摆。若将来确有"该等"的判据，应当是显式传入开关，而不是回到默认阻塞。
///
/// 修好这条后，内核侧那两行日志自然不再刷屏，且**不牺牲可观测性**：
/// 它们仍会在"确有生产者却真的拿不到数据"时如实出现。
fn fill_chunk_from_ring(dst_va: u64, want: usize) -> usize {
    let dst = dst_va as *mut u8;
    // **必须只调一次 fetch**（S26 实现期自查发现的关键错误）。
    //
    // `AUDIO_FETCH` 是 **peek 语义**：把数据拷出来但**不推进读指针**——推进要
    // 由 `AUDIO_COMMIT` 在"硬件确实播完"之后完成（两阶段语义，plan §3.2）。
    //
    // 初版这里写成了 `while got < want { fetch(...) }` 的循环，期望每次 fetch
    // 都往前推进。但 peek 不推进，于是**每一轮都重读同样的开头字节**，把缓冲
    // 填成"同一小段数据的重复"。实测症状：ring 里其实只有 256 字节，却报告
    // "fetched 16384"，随后 `commit(16384)` 被内核**正确拒绝**（InvalidParam）
    // ——内核的拒绝是对的，错的是这个循环。
    //
    // 正确做法：一次 fetch 取走"当前可用的至多 want 字节"，返回**真实**取到的
    // 数量；剩余部分补静音。调用方按真实数量记账并在播完后 commit。
    let slice = unsafe { core::slice::from_raw_parts_mut(dst, want) };
    // **无数据就不进 `fetch` 的阻塞分支**：直接按"取到 0 字节"处理并补静音。
    // 理由见本函数上方的两条论证（起流前不能等、运行期也不能等）。
    //
    // 判定读 `/devices/audio/dsp/status` 的 `used` 字段（A1 已如实披露的
    // 单一事实源，S15）——而不是自己臆测一个 "try_fetch"：内核提供的 fetch
    // 语义就是"无数据即阻塞"，此处只是在**确有数据**时才调用它。
    if !ring_has_data() {
        unsafe { core::ptr::write_bytes(dst, 0, want) };
        return 0;
    }
    let got = match libsys::audio::fetch(slice) {
        Ok(n) => n,
        // EAGAIN = 暂时无数据（或超时）。如实返回 0，由调用方按欠载处理。
        Err(_) => 0,
    };
    if got < want {
        // 补静音，让硬件有完整的块可播。不补的话缓冲区尾部是**上一轮的陈旧
        // 数据**，表现为"重复的爆音"——比静音难诊断得多。
        unsafe {
            core::ptr::write_bytes(dst.add(got), 0, want - got);
        }
    }
    got
}

/// A3：中断驱动的流式播放主循环。**永不返回**（驱动常驻）。
///
/// 流程（plan §4.2）：
///   1. 预填两个缓冲块；
///   2. 起流；
///   3. 循环等 BCIS 中断：COMMIT 已播完的块 → FETCH 填下一块。
///
/// **诚实性**：欠载如实计数并周期披露；中断等不到时如实超时报告，
/// 绝不"看起来在跑"就当作正常。
fn stream_loop(uio_id: u64, mmio: &HdaMmio, sd_base: u64, mut st: StreamState) -> ! {
    // 未供数时的行为：如实记录并静音续播，而不是停流（停流会让调用方
    // 的后续写入永远没人消费）。
    let mut idle_rounds: u32 = 0;
    // **心跳节流**（策略与动机见 `intel_hda::HeartbeatPolicy`）。
    //
    // 原实现"每 30 轮一行、恒定、无上限"，实测 50 秒打出 2851 行（占串口 93%），
    // 使所有验收测试的串口被淹没——真正的故障信息反而看不见。现改为指数衰减，
    // 且状态一有变化立即恢复密集并打印。
    //
    // 初值用全 1 之外的"空指纹"，使**首次观察必然判定为变化**而立刻打印，
    // 保证启动期的第一条状态一定可见（不节流吃掉）。
    let mut hb = intel_hda::HeartbeatPolicy::new(
        intel_hda::heartbeat_fingerprint(false, true, true, true, false, false, false),
    );
    // 进入循环前先观察一次，确保首行必打（`!0` 与任何真实指纹都不同，
    // 故必然判定为"变化"）。
    let _ = hb.observe(!0);
    // **第 9 项判别实验：循环次数与 MMIO 次数的时间序列。**
    //
    // `iters` 计的是**循环次数**（`rotations` 计的是 BCIS 事件，两者不是一回事）。
    // 每 30 秒打一行，使「iters/s 高」与「mmio/s 高」可以分别读出：
    //   iters 高 ⇒ 驱动在空转（`driver_irq_wait` 立即返回）⇒ 修驱动；
    //   iters 低而 mmio 高 ⇒ 设备模型代价 ⇒ 改 QEMU 侧或让无人播放时停流。
    let mut iters: u64 = 0;
    let mut next_mark: u64 = 1;
    loop {
        iters += 1;
        // **每跨过一个 10 的幂打一行**（不依赖时钟）。
        //
        // 为什么按次数而不按时间：① 本驱动被 init 以 `--quiet` 拉起，而 `logf` 整体
        // 受 `QUIET` 门控——第一版用 `logf` 打点，**一条都没出来**，极易被误读成
        // "循环没在跑"或"时钟不走"（我第一版注释里就误写了后者，已更正）；
        // ② 按次数打点只需 7 行输出，却能把循环速率**定量夹住**：日志里看得到
        // `iters=10^k` 就说明速率 ≥ 10^k / 观测窗秒数。
        //
        // **必须用 `logln`（无条件）而不是 `logf`**：这是结论/证据行，按本文件既有
        // 约定（见 `logln` 的注释）不受 `--quiet` 影响。
        if iters >= next_mark {
            let s = alloc::format!(
                "[intel-hda] stats: iters={iters} mmio={} irq_hits={} timeouts={} rotations={}\n",
                MMIO_OPS.load(core::sync::atomic::Ordering::Relaxed),
                st.irq_hits,
                st.irq_timeouts,
                st.rotations
            );
            logln(s.as_bytes());
            next_mark = next_mark.saturating_mul(10);
        }
        // 等待 BCIS。超时用作"心跳"：即使没有中断也定期复查状态。
        let got_irq = match driver_irq_wait(uio_id, 100_000_000) {
            Ok(b) => b,
            Err(e) => {
                logf(format_args!("[intel-hda] stream: irq_wait error {e:?}; stopping stream\n"));
                st.db.stop();
                // 如实停流：清 RUN 位。
                let ctl = mmio.read32(sd_base + SD_REG_CTL).unwrap_or(0);
                mmio.write32(sd_base + SD_REG_CTL, ctl & !SD_CTL_DMA_START);
                loop { let _ = libsys::yield_now(); }
            }
        };

        // **中断交付计数（无上限）**：`got_irq` 是内核 `driver_irq_wait` 的
        // 返回值——true 表示"确有中断待服务"，false 表示"超时"。两者分别
        // 累计，使"中断交付率"成为可观测事实而非推断。
        //
        // 这一对计数是裁定 half-drop 协议（交付端 mask / 等待端 unmask）是否
        // 真正闭合的**唯一直接证据**：若 `irq_hits` 长期为 0 而 `rotations`
        // 在涨，说明 BCIS 事件在设备侧产生、却从未交付到用户态。
        if got_irq { st.irq_hits += 1; } else { st.irq_timeouts += 1; }

        // 读 SD_STS：确认是不是 BCIS，并**清位**（写 1 清除）。
        let sts = mmio.read8(sd_base + SD_REG_STS).unwrap_or(0);
        if sts & (SD_STS_DESE as u8) != 0 {
            logln(b"[intel-hda] stream: DESE set (descriptor error) - BDL programming is wrong");
        }
        if sts & (SD_STS_FIFOE as u8) != 0 {
            logln(b"[intel-hda] stream: FIFOE set (FIFO error)");
        }
        let bcis = sts & (SD_STS_BCIS as u8) != 0;
        if bcis {
            mmio.write8(sd_base + SD_REG_STS, SD_STS_BCIS as u8); // 写 1 清
        }

        if !bcis {
            // 超时或非 BCIS 中断。若长时间没有任何 BCIS，说明流没在跑。
            // 【本仓修订】心跳计数只统计 **超时轮**（!got_irq）：got_irq=true
            // 的非 BCIS 交付（闩锁残留在下一次 wait 立即返回）是流水线的正常
            // 形态，不该推进"断供"计数，否则每轮都触发心跳刷屏（实测 24MB）。
            // 但计数阈值内的形态照常可见：阈值到达时无论 got_irq 真伪都打印，
            // 覆盖"闩锁黏滞"这种最诡异的形态。
            if !got_irq {
                idle_rounds += 1;
            }
            // **先取齐指纹所需的量，再问策略是否该打印**（S17：一次决定）。
            //
            // 顺序关键：这些量同时用于"是否打印"的判定与打印内容，故必须
            // 在判定**之前**读好。若先判定再读，则判定所依据的就不是被打印的
            // 那份状态，二者可能不一致——那样的日志无法自证。
            let ctl_now = mmio.read32(sd_base + SD_REG_CTL).unwrap_or(0);
            let mut raw0 = [0u8; intel_hda::BDL_ENTRY_BYTES];
            for (k, b) in raw0.iter_mut().enumerate() {
                *b = unsafe { core::ptr::read_volatile((st.bdl_va as *const u8).add(k)) };
            }
            let e0 = intel_hda::BdlEntry::decode(&raw0);
            // 指纹只含**形态位**——不含进度量（`irq_hits`/`rotations`/`underruns`/
            // `LPIB`），也不含**瞬时结果**（单轮的 `got_irq`）。两类错路都实测
            // 走过，理由见 `heartbeat_fingerprint` 的文档。
            //
            // 此处传的是跨轮形态量 `got_bcis_since_print`：**是否曾经收到过 BCIS**。
            //
            // 它是**粘性**的（一旦为真即保持为真），刻意不按次清空：
            // 若在打印后清空，指纹就会在下一次 BCIS 时翻回真、紧接着又翻回假，
            // 形成**振荡**——每轮都被判定为"变化"，节流再次失效。
            //
            // 实测证据（清空版的档位分布）：275 次落在 tier=0，全部是
            // "no BCIS for 0/1 rounds"，即刚收到中断及其下一轮。
            //
            // 粘性语义下它只表示一次**单向**的形态转换（"从未供数" -> "已在供数"），
            // 那正是值得立刻看见的事件，且只发生一次。
            let got_bcis_since_print = bcis || st.bcis_since_print;
            st.bcis_since_print = got_bcis_since_print;
            let fp = intel_hda::heartbeat_fingerprint(
                got_bcis_since_print,
                (ctl_now & SD_CTL_DMA_START) != 0,
                e0.has_ioc(),
                e0.len > 0,
                sts & (SD_STS_DESE as u8) != 0,
                sts & (SD_STS_FIFOE as u8) != 0,
                // `stalled` 位**刻意传 false（常量）**，而不是 `!got_irq && !bcis`。
                //
                // 原因是它属于**瞬时结果**：超时轮为真、中断轮为假，逐轮交替。
                // 放进指纹会让档位每轮被重置——与单轮 `got_irq` 是同一个错误。
                // 实测：传入该表达式时仍有 255 行落在 tier=0。
                //
                // 参数本身保留而不删：它表达了一个未来可能需要的形态量
                // （"持续断供"），但必须是**跨轮聚合**的（例如"连续 N 轮无 BCIS"
                // 的布尔化），而不是单轮结果。在确有需要之前传常量，
                // 不引入会振荡的输入。
                false,
            );
            if hb.observe(fp) {
                let lpib = mmio.read32(sd_base + SD_REG_LPIB).unwrap_or(0);
                // **心跳必须自证"流本身还活着"**（S15/S39）：只报 LPIB 会漏掉
                // 一个关键区分——"DMA 在跑但一次完成中断都没有"（描述符的 IOC
                // 没生效 / 中断交付没走通）与"DMA 根本没在跑"（描述符非法、
                // 流未真正启动）是完全不同的两类故障，修法相反。故一并报回
                // SD_CTL（RUN/IOCE 是否还在）与 BDL 页首条的 flags（IOC 是否还在
                // 设备可见内存里），使心跳单行即可裁定归属。
                //
                // 这些量已在判定之前读好（见上），此处只做格式化。
                //
                // `tier`/`interval` 一并披露：它们使"这一行是密档还是稀档"成为
                // 可观测事实。否则读者无法区分"系统安静"与"日志被节流"——
                // 那正是本次要消灭的混淆。
                //
                // 【分类修正】此处由 `logln` 改为 `logf`，即**纳入 `--quiet` 门控**。
                //
                // 旧实现把它当"结论行"用 `logln` 无条件输出。那是**分类错误**：
                // `logln` 的既定语义是"错误/结论行必须可见"（见其文档），
                // 而周期心跳是**例行巡检**，不是错误、也不是结论——稳态下它
                // 的输出恒为"无事发生"，信息量为零。
                //
                // 后果实测（用户反馈）：init 以 `--quiet` 拉起本驱动，但心跳不受
                // 该门控，于是它作为一个**后台**进程持续往串口写，而 `--serial`
                // 直连 stdio —— 每一行都**直接插进交互终端**，落在 `username:`
                // 提示符与用户输入之间：
                //
                //     username: [intel-hda] stream heartbeat: no BCIS for 270 rounds ...
                //     login: authentication failed
                //
                // 即使用户**没有在操作**，它也会周期性打断会话。这不是"频率"
                // 能解决的问题：只要它无条件周期输出，就永远会与交互争同一行。
                //
                // 归入 `--quiet` 后：正常运行完全静默，需要排查时不带 `--quiet`
                // 手动拉起即可拿到全部巡检信息；而**真正的故障**仍走 `logln`
                // （BCIS 首次到达、LPIB 未前进、描述符错误等），不受影响。
                logf(
                    format_args!(
                        "[intel-hda] stream heartbeat: no BCIS for {idle_rounds} rounds (got_irq={got_irq}) STS={:#04x} LPIB={lpib} fetched={} committed={} underruns={} | CTL={ctl_now:#010x} run={} ioce={} | bdl[0] len={} ioc={} | irq_hits={} irq_timeouts={} bcis_total={} | hb_tier={} hb_every={}",
                        sts, st.fetched_total, st.committed_total, st.db.underruns(),
                        (ctl_now & SD_CTL_DMA_START) != 0,
                        (ctl_now & SD_CTL_IOCE) != 0,
                        e0.len, e0.has_ioc(),
                        st.irq_hits, st.irq_timeouts, st.rotations,
                        hb.tier(), hb.interval()
                    ),
                );
            }
            let _ = libsys::yield_now();
            continue;
        }
        idle_rounds = 0;

        // ---- 活性校验：LPIB **必须持续前进**（这是"设备真的在消费"的硬证据）----
        //
        // **这里刻意只做能证伪的检查**（S20/S39）。演进过程值得留档：
        //
        // 1) 初版：每次 BCIS 用 `LPIB/16384 % 2` 反推"刚播完的条目"，与状态机
        //    `playing` 比对，不等即报 `desync`。结果**每轮 100% 误报**；
        //    两轮实测更是互相矛盾（一轮 10/10 相符、另一轮 12/12 相反），
        //    证明它测的是**竞态**而非正确性：LPIB 是自由计数，而 `playing`
        //    每轮只推进一格，驱动一旦迟到两者就相差一个随机偏移。
        //    100% 误报的检查比没有检查更糟——它会训练人忽略日志。
        //
        // 2) 二版：改为累计量 `(rotations-1)*CBL + lpib` 与 `rotations*chunk`
        //    比对"漂移"。但该式**建立在一个无法验证的假设上**：它假定硬件
        //    恰好完成了 `rotations-1` 整圈 CBL，而这从 LPIB 根本推不出来。
        //    基于未验证假设的指标不能作为证据，故放弃。
        //
        // 3) 现版：只断言**不依赖任何假设**的事实——起流后 LPIB 必须变化。
        //    DMA 在消费 <=> LPIB 在动。这是充分且可证伪的活性证据；
        //    至于"播得对不对"，交给数据通路逐字节校验与外部抓取，
        //    不在这里用一个不可验证的公式去"证明"。
        let lpib = mmio.read32(sd_base + SD_REG_LPIB).unwrap_or(0) as usize;
        st.rotations += 1;
        if st.rotations == 1 {
            st.first_lpib = lpib;
            // **不受 --quiet 门控**：这是"BCIS 到底来过没有"的第一条直接证据，
            // 此前它是 logf，被 --quiet 静默——于是日志上"第一次 BCIS 没打印"
            // 与"第一次 BCIS 没发生"无法区分（TODO §6.12.1 同类错误）。
            logln(
                alloc::format!("[intel-hda] stream: first BCIS, LPIB={lpib} (DMA started)")
                    .as_bytes(),
            );
        } else if lpib != st.first_lpib && !st.lpib_advanced {
            st.lpib_advanced = true;
            logln(
                alloc::format!(
                    "[intel-hda] stream: LPIB advanced {first} -> {lpib} after {} BCIS (DMA is consuming)",
                    st.rotations,
                    first = st.first_lpib
                )
                .as_bytes(),
            );
        }
        if !st.lpib_advanced && st.rotations > 8 {
            logln(b"[intel-hda] stream: LPIB has NOT changed after 8 BCIS - DMA is not consuming (real fault)");
        }

        // ---- 周期性采样正在播放的 PCM（M4 新增）----
        //
        // **为何需要它**：原实现只在启动时 dump 一次 DMA 缓冲，那时生产者
        // 往往还没来得及供数，看到的多是静音或首块——**无法观测稳态行为**。
        // 而 M4 要验证"音量改变是平滑斜坡而非阶跃"，这个现象只存在于稳态。
        // 没有稳态观测手段，M4 就只能靠"代码看起来对"来声称完成，那是伪证据。
        //
        // 采样的是**当前正在播放**的那块（`db_playing` 对应的缓冲），
        // 即此刻真正送往 codec 的数据。
        if st.rotations % SAMPLE_EVERY_ROTATIONS as u64 == 0 {
            let playing = st.db.playing();
            let va = st.buf_va[playing];
            let filled = st.chunk_filled[playing];
            if filled >= 4 && !unsafe { QUIET } {
                // 只取前 8 个 s16 样本（4 帧立体声），足以读出当前幅度；
                // 采样多了会刷屏，而 M4 关心的是**幅度随时间的变化**，
                // 不是每一帧的内容。
                //
                // 受 QUIET 门控（修复）：原实现漏了这层——`--quiet` 只静音了
                // logf 的逐步取证，这个周期性 dump 仍照打。48kHz 下每 ~2.7s 一条
                // `| s16 x8`，插进 shell 提示符与其它进程输出的中间（串口行锁只保
                // 单次写原子，不保整行），实测把启动横幅切成碎片。诊断价值只在
                // bring-up 期，静音与 --quiet 语义保持一致。
                dump_dma_samples(&alloc::format!("M4 rot{}", st.rotations), va, 8);
            }
        }
        let db_playing = st.db.playing();

        // ---- 按状态机推进：刚播完的就是它认为"正在播"的那一块 ----
        match st.db.on_complete(db_playing) {
            Some(intel_hda::RotateAction::Rotate { completed, to_fill, bytes_consumed }) => {
                let _ = bytes_consumed;
                // 1. COMMIT：确认**刚播完的那一块**的真实取走量，腾出 ring 空间。
                //
                // 提交的是 `chunk_filled[completed]`（该块**真实**从 ring 取到的
                // 字节数），**不是**块容量——补静音的部分并未取自 ring，提交它
                // 会超过"已取未提交"水位，内核会正确拒绝（S19）。
                //
                // **commit 失败必须阻断本轮的 FETCH**（step 2 依赖它）。
                // 仅"打日志然后照常 fetch"是不够的：commit 被拒意味着读指针
                // **没有推进**，而 fetch 是 peek —— 再取一次只会拿到与上一轮
                // 完全相同的字节，硬件于是重复播放同一段。初版正是这样把一次
                // 记账错位放大成持续重复+周期性爆音的。
                let real = st.chunk_filled[completed];
                let mut commit_ok = true;
                // **轮转诊断：前 4 次逐条打印，之后改由心跳披露累计值。**
                //
                // 【缺陷修正】原实现只在前 4 次打印，且**不打印累计值**。
                // 于是"第 5 次之后没打印"与"第 5 次之后没发生"在日志上
                // **完全无法区分**——这正是 TODO §6.12.1 记录过的可观测性
                // 错误，而它恰好掩盖了本部件最核心的问题（BCIS 究竟交付了几
                // 次）。
                //
                // 【现状修正】本行末尾原先写"totals are in the heartbeat"，
                // 但心跳已归入 `--quiet` 门控（见心跳处的分类修正说明），
                // 正常运行下**不会打印**——那句指引因此是**误导的**（S09：
                // 不含会把人引向不存在之物的信息）。改为如实说明累计值的
                // 获取方式：不带 `--quiet` 拉起即可看到心跳携带的全量计数。
                if st.rotations <= 4 {
                    let rot = st.rotations;
                    logln(
                        alloc::format!(
                            "[intel-hda] rotate#{rot}: completed={completed} to_fill={to_fill} real={real} (first 4 only; cumulative totals are in the periodic heartbeat, which needs --quiet off)",
                        )
                        .as_bytes(),
                    );
                }
                if real > 0 {
                    match libsys::audio::commit(real) {
                        Ok(()) => {
                            st.committed_total += real as u64;
                            st.chunk_filled[completed] = 0;
                        }
                        // 如实记录，不掩盖、不伪造计数；并置位以阻断本轮 FETCH。
                        Err(e) => {
                            commit_ok = false;
                            logf(format_args!(
                                "[intel-hda] stream: commit({real}) for chunk {completed} refused: {e:?}; skipping fetch this round (read pointer stalled)\n"
                            ));
                        }
                    }
                }
                // 2. FETCH 填入**接下来要播**的那一块，并记录真实取走量。
                //
                // **commit 被拒时不得继续填充**（见上方 commit 分支的说明）：
                // 读指针没推进，此时 fetch 只会把**同一段数据**再取一遍，
                // 填进待播块 —— 硬件于是重复播放同一段，且每轮都重复。
                // 这与"预填两块未 commit"是同一个根因（peek 不推进读指针）
                // 的两种触发路径。既然已经知道水位错位，就如实停流，
                // 而不是让错误以"听起来只是有点卡"的形式无限延续。
                if commit_ok {
                    let w = fill_chunk_from_ring(st.buf_va[to_fill], STREAM_CHUNK_BYTES);
                    st.chunk_filled[to_fill] = w;
                    st.fetched_total += w as u64;
                    if w < STREAM_CHUNK_BYTES {
                        // 欠载：真实数据没跟上（余下已补静音）。如实计数。
                        st.db.note_underrun();
                    }
                } else {
                    // 读指针停滞：本块保持原样（会被硬件重播一次），但不引入
                    // 新的错位。如实计数欠载，让 status 能反映真实状态。
                    st.db.note_underrun();
                }
            }
            None => {
                // 未运行或认知错位：状态机拒绝推进。如实记录，绝不猜测续跑。
                logf(format_args!(
                    "[intel-hda] stream: rotation refused (LPIB={lpib} db_playing={db_playing}); not advancing\n"
                ));
                st.db.note_underrun();
            }
        }
    }
}
fn report_pin_caps(mmio: &HdaMmio, cad: u32, nid: u32) {
    use intel_hda::*;
    let raw = codec_verb_ic(mmio, cad, nid, AC_VERB_PARAMETERS, AC_PAR_PIN_CAP).unwrap_or(0);
    let pin = decode_pin_caps(raw);
    logf(format_args!(
        "[intel-hda] R1 pin {nid} PIN_CAP=0x{raw:08x} out={} in={} hp={} eapd={} presence={}\n",
        pin.out_capable, pin.in_capable, pin.headphone, pin.eapd_capable, pin.presence_detect
    ));
}

/// R1：报告输出放大器能力（`AC_PAR_AMP_OUT_CAP`）。
///
/// **S16 关键**：若返回"未声明"（全零，QEMU 非 mixer 版即如此），则后续
/// **不得**执行 `SET_AMP_GAIN_MUTE`——对未声明的能力下命令是无意义且可能
/// 有害的。此处只如实报告，并明确记录"是否需要配 AMP"这一事实。
fn report_amp_caps(mmio: &HdaMmio, cad: u32, nid: u32) {
    use intel_hda::*;
    let raw = codec_verb_ic(mmio, cad, nid, AC_VERB_PARAMETERS, AC_PAR_AMP_OUT_CAP).unwrap_or(0);
    let amp = decode_amp_out_caps(raw);
    if amp_caps_undeclared(&amp) {
        logf(format_args!(
            "[intel-hda] R1 amp {nid} AMP_OUT_CAP=0x{raw:08x} -> UNDECLARED (skip SET_AMP_GAIN_MUTE; do not command an undeclared capability)\n"
        ));
        return;
    }
    // 不再打印 step_code：AMP_OUT_CAP 规范里没有这个字段（批次六实测修正）。
    // 增益字段的换算由 OFFSET 与 NUM_STEPS 共同决定，无需单独的步长编码。
    logf(format_args!(
        "[intel-hda] R1 amp {nid} AMP_OUT_CAP=0x{raw:08x} offset={} (value={}) steps={} mute={}\n",
        amp.has_offset, amp.offset, amp.num_steps, amp.mute_capable
    ));
    // 原始字段逐段打印：**不靠推理决定位域**，靠设备实测。
    // 增益字段是 7 位，故把 CAP 的每个候选字段都摊开，供交叉核对。
    logf(format_args!(
        "[intel-hda] R1 amp {nid} CAP fields: b0..6=0x{:02x} b7={} b8..11=0x{:x} b12..14=0x{:x} b15={}\n",
        raw & 0x7f,
        (raw >> 7) & 1,
        (raw >> 8) & 0xf,
        (raw >> 12) & 0x7,
        (raw >> 15) & 1
    ));
    // 读回当前增益/静音：这是设备**此刻**的实际状态，用于校准增益字段语义。
    // 分左/右声道与 index 0/1 各读一次，看设备如何响应不同 index。
    for idx in 0..2u32 {
        for right in [false, true] {
            let q = intel_hda::amp_payload(false, right, idx, false, 0);
            match codec_verb_ic(mmio, cad, nid, AC_VERB_GET_AMP_GAIN_MUTE, q) {
                Ok(v) => logf(format_args!(
                    "[intel-hda] R1 amp {nid} GET idx={idx} ch={} -> 0x{v:08x} gain=0x{:02x} mute={}\n",
                    if right { "R" } else { "L" },
                    intel_hda::amp_get_gain_field(v),
                    intel_hda::amp_get_mute(v)
                )),
                Err(_) => logf(format_args!(
                    "[intel-hda] R1 amp {nid} GET idx={idx} ch={} -> ERR\n",
                    if right { "R" } else { "L" }
                )),
            }
        }
    }
}


/// A3：起流并进入中断驱动的双缓冲播放循环（**不返回**）。
///
/// 与旧 `start_playback` 的差别：
///   * 数据来自 ring（`AUDIO_FETCH`），不再是 `fill_sine()` 凭空生成；
///   * BDL 双缓冲**轮转**，不再是两条覆盖整块、写一次；
///   * 等 BCIS **中断**，不再是轮询 LPIB；
///   * 播放中持续 COMMIT，把已播数据从 ring 释放，使写者不被背压卡死。
///
/// 返回值类型是 `Result<(), Error>` 而非 `Result<!, Error>`：后者在稳定版
/// Rust 里 `!` 型参数仍属实验特性。函数**实际**不返回（末尾调 `stream_loop`），
/// 语义上等价——这一点由 `stream_loop` 的 `-> !` 返回值保证。
fn start_streaming_playback(
    uio_id: u64,
    cad: u32,
    conv: u32,
    mmio: &HdaMmio,
) -> Result<(), Error> {
    // 1. 声明本进程为 ring 的**消费者**。
    //
    // 失败即如实返回：没有消费者就不能 fetch，硬播静音是没有意义的"成功"。
    libsys::audio::attach()?;
    logln(b"[intel-hda] A3: attached as PCM consumer (ring -> DMA streaming)");

    // 2. 两块独立的 DMA 缓冲 + 一块 BDL 页。
    let bdl_va = driver_dma_alloc(4096)?;
    let bdl_phys = driver_dma_phys(bdl_va)?;
    let mut buf_va = [0u64; intel_hda::BDL_ENTRIES];
    let mut buf_phys = [0u64; intel_hda::BDL_ENTRIES];
    for i in 0..intel_hda::BDL_ENTRIES {
        buf_va[i] = driver_dma_alloc(STREAM_CHUNK_BYTES as u64)?;
        buf_phys[i] = driver_dma_phys(buf_va[i])?;
    }
    logln(
        alloc::format!(
            "[intel-hda] A3: bdl va={bdl_va:#x} phys={bdl_phys:#x}; buffers {:#x}/{:#x} ({STREAM_CHUNK_BYTES}B each)",
            buf_phys[0], buf_phys[1]
        )
        .as_bytes(),
    );

    // 3. 写 BDL 两条描述符（各指向一个缓冲，**每条都置 IOC** 以产生 BCIS）。
    //
    // 布局与 IOC 位的**唯一事实源在 lib.rs**（S15）：`intel_hda::BdlEntry`
    // 负责编码，此处只做"把编码后的字节搬进 BDL 页"这一件事。旧版把布局
    // （off+0 / off+8 / off+12 三段裸写）内联在这里，导致两个后果：
    //   * 宿主单测无法覆盖字段落位（只能靠人眼看 hex）；
    //   * 起流前无法回读比对——而"描述符到底写进去了没有"恰恰是本部件
    //     唯一的故障面（见下方第 3b 步的判据说明）。
    let entries: [intel_hda::BdlEntry; intel_hda::BDL_ENTRIES] =
        core::array::from_fn(|i| intel_hda::BdlEntry::with_ioc(buf_phys[i], STREAM_CHUNK_BYTES as u32));
    for (i, e) in entries.iter().enumerate() {
        let off = intel_hda::bdl_entry_offset(i);
        let bytes = e.encode();
        let v = bdl_va as *mut u8;
        for (k, b) in bytes.iter().enumerate() {
            unsafe { core::ptr::write_volatile(v.add(off + k), *b) };
        }
    }
    unsafe { core::arch::x86_64::_mm_sfence() };

    // 3b. **BDL 回读校验**（S09：宁可报错，绝不带病起流）。
    //
    // 为何必须有：BCIS 的产生**完全依赖**描述符里的 `len` 与 `flags.IOC`
    // 被设备正确读到（QEMU `intel_hda_xfer`：`if (bpl[be].len == bp &&
    // (bpl[be].flags & 0x01)) st->ctl |= 1<<26;`）。若这两处有任何一位没
    // 落到设备可见内存，症状是**静默的**：DMA 照跑、LPIB 照前进、DESE/FIFOE
    // 全为 0，只是**一次完成中断都不产生**——驱动永远等不到 BCIS。
    // 实测已观察到这一形态。此处逐条目回读并与编码值比对，不符即拒绝起流，
    // 把"描述符没写对"与"中断交付没走通"这两类故障在**起流之前**分开。
    let mut bdl_ok = true;
    let mut bdl_report = alloc::string::String::new();
    for i in 0..intel_hda::BDL_ENTRIES {
        let off = intel_hda::bdl_entry_offset(i);
        let mut raw = [0u8; intel_hda::BDL_ENTRY_BYTES];
        for (k, b) in raw.iter_mut().enumerate() {
            *b = unsafe { core::ptr::read_volatile((bdl_va as *const u8).add(off + k)) };
        }
        let got = intel_hda::BdlEntry::decode(&raw);
        let want = entries[i];
        let same = got == want;
        if !same {
            bdl_ok = false;
        }
        bdl_report.push_str(&alloc::format!(
            "\n[intel-hda] A3:   bdl[{i}] want addr={:#x} len={} ioc={} | got addr={:#x} len={} ioc={} | {}",
            want.addr, want.len, want.has_ioc(),
            got.addr, got.len, got.has_ioc(),
            if same { "OK" } else { "MISMATCH" }
        ));
    }
    logln(
        alloc::format!(
            "[intel-hda] A3: BDL readback (va={bdl_va:#x} phys={bdl_phys:#x}, {n} entries x {sz}B) ok={bdl_ok}{bdl_report}",
            n = intel_hda::BDL_ENTRIES,
            sz = intel_hda::BDL_ENTRY_BYTES
        )
        .as_bytes(),
    );
    if !bdl_ok {
        logln(b"[intel-hda] A3: BDL readback MISMATCH - refusing to start DMA (descriptors are not what we encoded)");
        return Err(Error::Io);
    }

    // 4. **非阻塞**预填两块（有数据就用，没有就静音），随后起流。
    //
    // 注意顺序修正（本轮）：预填**不再阻塞等待**数据。初版在 `attach()` 之后
    // 就用阻塞式 fetch 填块，而生产者（`audiofile`）此刻通常还没写过一个字节，
    // 于是驱动睡在起流之前，"谁先动"被彻底搞反——起流被推迟到生产者之后，
    // ring 在等待期间被灌满并持续背压，播放从第一个块起就落在欠载边缘。
    // 现在预填只做"有就填、没有就静音"，起流不依赖生产者已就位。
    let mut st = StreamState {
        db: intel_hda::DoubleBuffer::new(STREAM_CHUNK_BYTES),
        buf_va,
        bdl_va,
        chunk_filled: [0; intel_hda::BDL_ENTRIES],
        fetched_total: 0,
        committed_total: 0,
        rotations: 0,
        irq_hits: 0,
        irq_timeouts: 0,
        first_lpib: 0,
        lpib_advanced: false,
        bcis_since_print: false,
    };
    // **预填必须逐块 commit**（与运行期同序：fetch -> commit -> fetch）。
    //
    // 【已修缺陷】初版这里只是连续调两次 `fill_chunk_from_ring`，没有 commit。
    // 但 `AUDIO_FETCH` 是 **peek 语义：拷出数据但不推进读指针**（推进只由
    // `AUDIO_COMMIT` 完成，见 vfs/audio.rs `AudioRing::peek`/commit 的两阶段
    // 约定）。于是第二次 fetch 读到的**还是 ring 开头的同一段 16 KiB**——
    // 块 0 与块 1 内容逐字节相同，硬件把同一段声音**连播两遍**。
    //
    // 后果不止"开头重复"：`chunk_filled[]` 与 ring 水位就此**永久错位**
    // （同一段被记了两次"已取走"），后续每次 `commit(real)` 都超过真实
    // 的"已取未提交"量而被内核**正确拒绝**（InvalidParam），`read_pos` 再也
    // 不推进，运行期每轮 fetch 取回同一段 —— 表现为持续的重复与周期性爆音。
    //
    // 修法：每填一块就把它**立刻 commit**（此刻硬件尚未起流，这一块的数据
    // 确实已被"取走并即将喂给硬件"，提交是诚实的）。这样第二块的 fetch 才能
    // 读到 ring 中接下来的 16 KiB，两块内容互不相同、且记账与实际一致。
    //
    // 注意：这与运行期 "播完才 commit" 的时序**不冲突**——运行期是先 commit
    // 已播完的块、再 fetch 待播的块；预填期没有"已播完"的块，两块都还没
    // 出声，故只能按"取走即提交"处理，否则第二块根本取不到新数据。
    let mut prefill_short = 0;
    for i in 0..intel_hda::BDL_ENTRIES {
        // **非阻塞预填**（`may_block = false`）：此刻生产者可能尚未写出任何
        // 字节，阻塞会让驱动睡在起流之前（实测日志 `fetch blocking` ->
        // `switched out (asleep)` -> 之后才 `[dma] alloc`）。取不到就补静音，
        // 先把 DMA 跑起来——起流后 `stream_loop` 会以 BCIS 为节拍继续取数。
        let w = fill_chunk_from_ring(buf_va[i], STREAM_CHUNK_BYTES);
        st.chunk_filled[i] = w;
        st.fetched_total += w as u64;
        if w < STREAM_CHUNK_BYTES {
            prefill_short += 1;
        }
        // 取走多少就提交多少（补静音的部分未取自 ring，不计入——否则会
        // 超过"已取未提交"水位，内核会如实拒绝）。
        if w > 0 {
            match libsys::audio::commit(w) {
                Ok(()) => st.committed_total += w as u64,
                Err(e) => logf(format_args!(
                    "[intel-hda] A3: prefill commit({w}) for chunk {i} refused: {e:?}\n"
                )),
            }
        }
    }
    // **数据通路自证**：DMA 缓冲内容必须与 ring 中内容逐字节一致。
    //
    // 这只证明"驱动把数据搬对了"——**不**证明"设备把数据播对了"。
    // 设备侧需独立证据（QEMU WAV 抓取）。分开报告是为了让断层可定位：
    // 若此处 OK 而 WAV 不符，问题就在设备/后端，而不在驱动。
    for i in 0..intel_hda::BDL_ENTRIES {
        if st.chunk_filled[i] > 0 {
            let ok = verify_chunk_matches_ring(buf_va[i], st.chunk_filled[i]);
            logf(format_args!(
                "[intel-hda] A3 verify chunk{i}: {} bytes, ring==dma: {ok}\n",
                st.chunk_filled[i]
            ));
            dump_dma_head(&alloc::format!("chunk{i}"), buf_va[i], 32);
        } else {
            logf(format_args!("[intel-hda] A3 verify chunk{i}: 0 bytes (silence)\n"));
        }
    }
    logln(
        alloc::format!(
            "[intel-hda] A3: prefilled {} bytes into 2 chunks ({} short; short chunks are silence-filled)",
            st.fetched_total, prefill_short
        )
        .as_bytes(),
    );

    // 5. codec 侧绑定流号 + 格式（格式已由 R1 能力门禁证实受支持）。
    let _ = codec_verb_ic(mmio, cad, conv, AC_VERB_SET_CHANNEL_STREAMID, STREAM_TAG << 4);
    let _ = codec_verb_ic(mmio, cad, conv, AC_VERB_SET_STREAM_FORMAT, STREAM_FMT);
    let sfmt = codec_verb_ic(mmio, cad, conv, AC_VERB_GET_STREAM_FORMAT, 0).unwrap_or(0);
    let sconv = codec_verb_ic(mmio, cad, conv, AC_VERB_GET_CONV, 0).unwrap_or(0);
    let fmt_ok = sfmt as u32 == STREAM_FMT;
    let conv_ok = (sconv as u32) >> 4 == STREAM_TAG;
    logln(
        alloc::format!(
            "[intel-hda] A3: codec conv {conv} fmt=0x{sfmt:04x} (want {STREAM_FMT:#06x}, ok={fmt_ok}) conv=0x{sconv:04x} (tag ok={conv_ok})"
        )
        .as_bytes(),
    );
    if !fmt_ok || !conv_ok {
        logln(b"[intel-hda] A3: codec did not accept stream binding - refusing to start DMA");
        return Err(Error::NotSupported);
    }

    // 6. 位置缓冲（控制器级，须在起流前编程）。
    let posv = driver_dma_alloc(4096)?;
    let posphys = driver_dma_phys(posv)?;
    for i in 0..4096u64 { unsafe { core::ptr::write_volatile((posv as *mut u8).add(i as usize), 0u8) }; }
    mmio.write32(REG_DPLBASE, (posphys as u32) | 1);
    mmio.write32(REG_DPUBASE, (posphys >> 32) as u32);

    // 7. 流描述符：SRST 握手 -> CBL/LVI/FMT/BDL -> 中断使能 -> RUN。
    let (stream_idx, sd_base) = hda_out_stream_location(mmio)?;
    // **控制器级中断使能**（【本仓修订】第二处缺环）：INTCTL(0x20) 的
    // SIE（Stream Interrupt Enable，输出流 = bits 5:0 对应流 0..5）与
    // CIE（bit 31，控制器全局）必须置位，SDSTS 里锁存的 BCIS 才会被
    // 推上设备中断线。旧版只配了流级使能（且先前连 IOCE 都漏了），
    // 中断在控制器内部就被门掉了——"DMA 在跑、host 永远等不到 IRQ"。
    // 先读改写保留其它使能位（当前无其它消费者，防御性保留）。
    let intctl = mmio.read32(REG_INTCTL).unwrap_or(0);
    mmio.write32(
        REG_INTCTL,
        (intctl & !((1u32 << stream_idx as u32) | INTCTL_CIE))
            | (1u32 << stream_idx as u32)
            | INTCTL_CIE,
    );
    let intctl_rb = mmio.read32(REG_INTCTL).unwrap_or(0);
    logln(
        alloc::format!(
            "[intel-hda] A3: INTCTL={intctl_rb:#010x} (SIE[{stream_idx}]={} CIE={})",
            (intctl_rb >> stream_idx as u32) & 1,
            (intctl_rb >> 31) & 1
        )
        .as_bytes(),
    );
    mmio.write32(sd_base + SD_REG_CTL, SD_CTL_STREAM_RESET);
    let mut srst_ok = false;
    for _ in 0..100_000u32 {
        if mmio.read32(sd_base + SD_REG_CTL).unwrap_or(0) & SD_CTL_STREAM_RESET != 0 {
            srst_ok = true;
            break;
        }
        let _ = yield_now();
    }
    mmio.write32(sd_base + SD_REG_CTL, 0);
    let mut srst_clr = false;
    for _ in 0..100_000u32 {
        if mmio.read32(sd_base + SD_REG_CTL).unwrap_or(1) & SD_CTL_STREAM_RESET == 0 {
            srst_clr = true;
            break;
        }
        let _ = yield_now();
    }
    // 【本仓修订】SRST/RUN 里程碑改 logln：起流成败是用户可见故障的第一分水岭。
    logln(
        alloc::format!(
            "[intel-hda] A3: SRST set_ack={srst_ok} clr_ack={srst_clr} idx={stream_idx} base={sd_base:#x}",
        )
        .as_bytes(),
    );

    mmio.write32(sd_base + SD_REG_BDLPL, (bdl_phys & 0xffff_ffff) as u32);
    mmio.write32(sd_base + SD_REG_BDLPU, (bdl_phys >> 32) as u32);
    mmio.write32(sd_base + SD_REG_CBL, (STREAM_CHUNK_BYTES * intel_hda::BDL_ENTRIES) as u32);
    mmio.write16(sd_base + SD_REG_LVI, (intel_hda::BDL_ENTRIES - 1) as u16);
    mmio.write16(sd_base + SD_REG_FMT, STREAM_FMT as u16);
    // **中断使能**：BCIS 的交付使能位是 **SDCTL.IOCE（bit 2）**，不是任何独立
    // 寄存器。旧实现向偏移 0x02 写了一个自造的 "ICS/IE"——0x02 落在 SDCTL 的
    // bits 16-23（保留区），写无效：BCIS 从未变成设备中断，stream_loop 永远
    // 等不到完成通知，ring 永不 commit → 写者 EAGAIN stall（所有者实测）。
    // IOCE 与 DMA_START 一并在下方起流写入（先于 RUN 编程，符合 HDA 规范次序）。

    // 回读描述符寄存器，确认控制器真的收下了。
    let rdbdlpl = mmio.read32(sd_base + SD_REG_BDLPL).unwrap_or(0);
    let rdcbl = mmio.read32(sd_base + SD_REG_CBL).unwrap_or(0);
    let rdlvi = mmio.read16(sd_base + SD_REG_LVI).unwrap_or(0);
    let rdfmt = mmio.read16(sd_base + SD_REG_FMT).unwrap_or(0);
    let desc_ok = rdbdlpl == (bdl_phys & 0xffff_ffff) as u32
        && rdcbl == (STREAM_CHUNK_BYTES * intel_hda::BDL_ENTRIES) as u32
        && rdlvi == (intel_hda::BDL_ENTRIES - 1) as u16
        && rdfmt == STREAM_FMT as u16;
    logln(
        alloc::format!(
            "[intel-hda] A3: SD rb BDLPL={rdbdlpl:#010x} CBL={rdcbl:#x} LVI={rdlvi} FMT={rdfmt:#06x} desc_ok={desc_ok}"
        )
        .as_bytes(),
    );

    // 8. 起流。**IOCE 与 RUN 同一写**：BCIS 使能必须随 RUN 生效，否则第一个
    // BDL 条目播完也不产生中断（本轮 stall 的根因）。
    mmio.write32(
        sd_base + SD_REG_CTL,
        ((STREAM_TAG << SD_CTL_TAG_SHIFT) & SD_CTL_TAG_MASK)
            | SD_CTL_IOCE
            | SD_CTL_DMA_START,
    );
    st.db.mark_running();
    let ctl_rb = mmio.read32(sd_base + SD_REG_CTL).unwrap_or(0);
    logln(
        alloc::format!(
            "[intel-hda] A3: stream RUN: CTL={ctl_rb:#010x} (tag {} run {}) - entering IRQ-driven loop",
            (ctl_rb & SD_CTL_TAG_MASK) >> SD_CTL_TAG_SHIFT,
            (ctl_rb & SD_CTL_DMA_START) != 0
        )
        .as_bytes(),
    );

    // 9. 进入中断驱动的双缓冲轮转循环（不返回）。
    stream_loop(uio_id, mmio, sd_base, st)
}

fn run() -> Result<(), Error> {
    logln(b"[intel-hda] === ICH6 HDA user driver bring-up ===");

    // 1. 找 HDA 控制器设备。
    let Some(dev) = find_hda_device() else {
        logln(b"[intel-hda] ERROR: no pci-hda device on bus (QEMU needs -device intel-hda)");
        return Err(Error::NotFound);
    };
    logf(format_args!("[intel-hda] found HDA controller device: {dev}\n"));

    // 2. 认领 + 映射 MMIO 窗口。
    let uio_id = driver_register(&dev)?;
    logf(format_args!("[intel-hda] driver_register -> uio_id={uio_id}\n"));
    let vaddr = driver_claim(uio_id)?;
    logf(format_args!("[intel-hda] driver_claim -> MMIO window vaddr={vaddr:#x}\n"));
    let mmio = HdaMmio::new(vaddr, 0x4000);

    // 3. 读控制器能力（GCAP/VMIN/VMAJ）确认 MMIO alive。
    let gcap = mmio.read16(REG_GCAP).ok_or(Error::OutOfRange)?;
    logf(format_args!("[intel-hda] GCAP={gcap:#06x} ({})\n", gcap_summary(gcap)));
    let gctl0 = mmio.read32(REG_GCTL).ok_or(Error::OutOfRange)?;
    logf(format_args!("[intel-hda] GCTL before reset={gctl0:#010x}\n"));

    // 4. 控制器复位（CRST 握手）。
    match controller_reset(&mmio) {
        Ok(gctl) => logf(format_args!("[intel-hda] controller reset OK (GCTL={gctl:#010x})\n")),
        Err(e) => { logf(format_args!("[intel-hda] controller reset timeout: {e:?}\n")); }
    }

    // 5. STATESTS：哪些 codec 在线。
    let sts = mmio.read16(REG_STATESTS).ok_or(Error::OutOfRange)?;
    logf(format_args!("[intel-hda] STATESTS={sts:#06x}\n"));

    // 6. 对每个在线 codec：RESET + 枚举顶层 + 函数组子树（读回真实响应）。
    let mut any_codec = false;
    let mut conv_nid: Option<u32> = None;
    let mut play_cad: u32 = 0;

    // ===== 批次六 R2/R3 状态 =====
    // `r2_route`：求解成功并已下发验证的路由（None 表示未取得路由）。
    let mut r2_route: Option<intel_hda::Route> = None;
    // 求解是否成功。用于日志**明示**走了完整序列还是最小序列（不得静默降级）。
    let mut r2_route_solved = true;
    // 拓扑是否完整（无读取失败且有输出引脚）。
    let mut r2_topology_complete = false;
    for cad in 0..4u32 {
        if sts & (1 << cad) == 0 { continue; }
        any_codec = true;
        logf(format_args!("[intel-hda] codec cad={cad} present\n"));
        // codec RESET（发给根 NID 0）。
        let _ = codec_verb_ic(&mmio, cad, 0x00, AC_VERB_SET_CODEC_RESET, 0x00);
        let _ = sleep(5_000_000);
        // 根节点：VENDOR_ID + 顶层 NODE_COUNT（= 函数组个数/起始）。
        let vendor = codec_verb_ic(&mmio, cad, 0x00, AC_VERB_PARAMETERS, AC_PAR_VENDOR_ID);
        logf(format_args!("[intel-hda] cad={cad} VENDOR_ID=0x{:08x} (via IC, no DMA)\n", vendor.unwrap_or(0)));
        // 【正交探针】同一条 VENDOR_ID 查询改走 CORB（控制器需 pci_dma_read guest 内存取命令）。
        // IC 路径无需 DMA；CORB 路径需要。两者对比即可判定设备 DMA 读是否工作。
        // 判据要诚实：只有当 IC 与 CORB 两条独立路径**都**给出非零且相同的
        // VENDOR_ID 时，才算"设备 DMA 环通路已证实"。若一方缺失/为零则如实报 UNVERIFIED，
        // 绝不因"两边都是 0"而报匹配。
        match codec_verb_corb(&mmio, cad, 0x00, AC_VERB_PARAMETERS, AC_PAR_VENDOR_ID) {
            Ok((cp, rp, resp)) => {
                let via_corb = resp.unwrap_or(0);
                let via_ic = vendor.unwrap_or(0);
                let verdict = if via_corb != 0 && via_corb == via_ic {
                    "MATCH"
                } else if via_corb == 0 {
                    "NO-RESPONSE"
                } else if via_ic == 0 {
                    "IC-MISSING"
                } else {
                    "MISMATCH"
                };
                logf(format_args!(
                    "[intel-hda] cad={cad} VENDOR_ID IC={via_ic:#010x} CORB={via_corb:#010x} -> {verdict} | corb={cp:#x} rirb={rp:#x}\n"
                ));
            }
            Err(e) => logf(format_args!("[intel-hda] CORB path failed: {e:?}\n")),
        }
        // 顶层 NODE_COUNT：返回 (子节点数-1)<<16 | 起始节点。
        let top = codec_verb_ic(&mmio, cad, 0x00, AC_VERB_PARAMETERS, AC_PAR_NODE_COUNT);
        let topv = top.unwrap_or(0);
        logf(format_args!("[intel-hda] cad={cad} root NODE_COUNT=0x{topv:08x}\n"));
        // 每个顶层子节点当函数组处理：FUNCTION_TYPE + 其下 NODE_COUNT + 逐 widget 类型。
        let fg_start = (topv & 0xff) as u32;
        let fg_count = ((topv >> 16) & 0xff) as u32 + 1;
        for fg in fg_start..fg_start + fg_count {
            let ft = codec_verb_ic(&mmio, cad, fg, AC_VERB_PARAMETERS, AC_PAR_FUNCTION_TYPE);
            logf(format_args!("[intel-hda] cad={cad} FG node {fg}: FUNCTION_TYPE=0x{:08x}\n", ft.unwrap_or(0)));
            // 若为音频函数组（低字节 0x01），枚举其 widget 子树。
            let fgtype = ft.unwrap_or(0) & 0xff;
            if fgtype != 0x01 { continue; }
            let wc = codec_verb_ic(&mmio, cad, fg, AC_VERB_PARAMETERS, AC_PAR_NODE_COUNT);
            let wcv = wc.unwrap_or(0);
            let wstart = (wcv & 0xff) as u32;
            let wcount = ((wcv >> 16) & 0xff) as u32 + 1;
            logf(format_args!("[intel-hda] cad={cad} audio FG {fg}: {wcount} widgets start at {wstart}\n"));
            for w in wstart..wstart + wcount {
                let cap = codec_verb_ic(&mmio, cad, w, AC_VERB_PARAMETERS, AC_PAR_AUDIO_WIDGET_CAP);
                let capv = cap.unwrap_or(0);
                let wtype = (capv >> 20) & 0x0f;
                let stereo = capv & 1;
                let conn = (capv >> 8) & 1;
                logf(format_args!("[intel-hda] cad={cad} node {w}: type={} (0x{wtype:x}) stereo={stereo} connlist={conn} cap=0x{capv:08x}\n", widget_type_name(wtype)));
                // R1：对引脚与输出转换器补读**能力位图**。
                //
                // 只读不写（S24 单组件专注）：本批次的目标是"从零引用变为真实
                // 查询"，路由求解与 AMP 配置是后续批次的事。此处如实记录，
                // 供后续批次据以决策，也供本批次的能力门禁使用。
                if wtype == WIDGET_PIN_COMPLEX {
                    report_pin_caps(&mmio, cad, w);
                }
                if wtype == WIDGET_AUDIO_OUTPUT {
                    report_amp_caps(&mmio, cad, w);
                }
                if wtype == 0x00 && stereo == 1 && conv_nid.is_none() {
                    conv_nid = Some(w);
                    play_cad = cad;
                }
            }

            // ===== 批次六 R2：读拓扑并求解路由 =====
            //
            // **在枚举之后、起流之前**做：路由决定音频走哪条物理路径，
            // 必须在绑定流之前确定（R3 的绑定流也要求排在路由之后）。
            //
            // 求解失败**不得**退化到「假设直连」—— 计划硬性要求。
            // 失败时如实登记，由下方据此决定是否走最小序列。
            let topo = codec_route::read_topology(&mmio, cad, fg, wstart, wcount, None);
            logf(format_args!(
                "[intel-hda] R2 topology: {} nodes, {} connection entries, {} read failure(s)",
                topo.nodes.len(),
                topo.conns.len(),
                topo.read_failures
            ));
            if topo.read_failures > 0 {
                logf(format_args!(
                    "[intel-hda] R2 WARN: topology is INCOMPLETE ({} read failures); route solving would be unsound",
                    topo.read_failures
                ));
            }
            if let Some(dac) = conv_nid {
                match codec_route::solve_and_log(&topo.nodes, &topo.conns, dac as u8) {
                    Some(route) => {
                        // 把求解结果落到硬件：逐级 SET_CONNECT_SEL + GET_CONNECT_SEL 读回。
                        match codec_route::apply_route(&mmio, cad, &route, &topo.nodes, &topo.conns) {
                            Ok(n) => logf(format_args!(
                                "[intel-hda] R2 route applied and verified: {n} selection(s)"
                            )),
                            Err(e) => logf(format_args!(
                                "[intel-hda] R2 FAIL: applying route did not verify: {e:?}"
                            )),
                        }
                        r2_route = Some(route);
                    }
                    None => {
                        // 求解失败：如实报告，后续走最小序列（在日志中明示）。
                        r2_route_solved = false;
                    }
                }
            }
            if codec_route::topology_is_complete(&topo) {
                r2_topology_complete = true;
            }

            // ===== 批次六 R3：上电 / 解静音 / 引脚 / EAPD =====
            //
            // **位置很关键**：R3 必须在**绑定流之前**。计划的顺序是
            // 「上电 -> 解静音 -> 接好路由 -> 最后才绑定流并 RUN」。
            // 先起流再配置 codec，会让 DMA 在 codec 尚未就绪时推进，
            // 表现是「寄存器全对但没声音」。
            //
            // 每个 SET 都有对应的 GET 读回；能力未声明的项**跳过并记录原因**。
            let (mut r3_ok, mut r3_skipped, mut r3_bad) = (0usize, 0usize, 0usize);
            for nd in topo.nodes.iter() {
                let is_dac = nd.widget_type == WIDGET_AUDIO_OUTPUT;
                let is_pin = nd.widget_type == WIDGET_PIN_COMPLEX;
                if !is_dac && !is_pin {
                    continue;
                }
                // 读该节点的输出放大器能力与引脚能力（已在 R1 打印过，此处取结构化值）。
                let amp_raw = codec_verb_ic(&mmio, cad, nd.nid as u32, AC_VERB_PARAMETERS, AC_PAR_AMP_OUT_CAP)
                    .unwrap_or(0);
                let out_amp = intel_hda::decode_amp_out_caps(amp_raw);
                let pin_raw = if is_pin {
                    codec_verb_ic(&mmio, cad, nd.nid as u32, AC_VERB_PARAMETERS, AC_PAR_PIN_CAP)
                        .unwrap_or(0)
                } else {
                    0
                };
                let cap = intel_hda::NodeCapability {
                    widget_type: nd.widget_type,
                    has_out_amp: !intel_hda::amp_caps_undeclared(&out_amp),
                    out_amp,
                    pin: intel_hda::decode_pin_caps(pin_raw),
                    // 规范：DAC 与 Pin 均有电源状态控制。
                    has_power: true,
                };
                if is_dac {
                    let steps = intel_hda::plan_dac_actions(&cap);
                    let (a, b, c) = codec_amp::run_steps(&mmio, cad, nd.nid as u32, &steps, "DAC");
                    r3_ok += a; r3_skipped += b; r3_bad += c;
                } else {
                    let steps = intel_hda::plan_pin_actions(&cap);
                    let (a, b, c) = codec_amp::run_steps(&mmio, cad, nd.nid as u32, &steps, "PIN");
                    r3_ok += a; r3_skipped += b; r3_bad += c;
                }
            }
            logf(format_args!(
                "[intel-hda] R3 summary: {r3_ok} confirmed (SET+GET read-back), {r3_skipped} skipped (capability gate), {r3_bad} failed/not-confirmed"
            ));

            // 计划要求：退化必须**在日志中明示**，不得静默降级。
            // 这里把「实际走了哪条路」一次性说清楚，避免读者从一堆 WARN 里猜。
            if r2_route.is_some() && r2_topology_complete {
                logf(format_args!(
                    "[intel-hda] R2/R3 sequence: FULL (topology complete, route solved and applied)"
                ));
            } else {
                logf(format_args!(
                    "[intel-hda] R2/R3 sequence: DEGRADED (route not applied; full sequence cannot run) reason: topology_complete={} route_solved={} route_present={} (see R2 lines above)",
                    r2_topology_complete,
                    r2_route_solved,
                    r2_route.is_some()
                ));
            }
        }
    }
    if !any_codec {
        logln(b"[intel-hda] WARN: no codec present (QEMU needs -device hda-duplex/-device hda-output)");
    }

    // 7. 若找到立体声输出转换器，试播一段真实 PCM（OUT 流 + DMA）。
    if let Some(conv) = conv_nid {
        logf(format_args!("[intel-hda] output converter = node {conv} (cad {play_cad})\n"));

        // R1 能力门禁：**先问硬件支持什么，再决定是否起流**（S16）。
        //
        // 此前驱动直接按硬编码格式起流，从不求证。若 codec 不支持该格式，
        // 结果是静音或噪声——**都不报错**，是本项目历史上最难定位的一类问题。
        //
        // 注：曾用一次性实验确认 `AC_PAR_PCM` 该问 FG 还是转换器——实测两者
        // 返回**完全相同**的值（0x000201fc），故问转换器即可。该实验代码已移除，
        // 结论记于此。
        let (ok, reason) = query_and_gate_format(&mmio, play_cad, conv);
        if !ok {
            logf(format_args!("[intel-hda] format gate REFUSED playback: {reason}\n"));
            logln(b"[intel-hda] not commanding an unsupported format (would yield silence/noise silently)");
        } else {
            logf(format_args!("[intel-hda] format gate passed ({reason})\n"));
            // A3：流式播放（ring -> 双缓冲 DMA -> 中断轮转）。
            //
            // 这是**不返回**的调用：进入后本进程成为常驻音频消费者。
            // 旧的一次性 `start_playback`（fill_sine + 覆盖整块 BDL + 轮询）
            // 已不再使用——它生成的是凭空的正弦，不是真实数据源，
            // 因此无法证明"写进去的字节被设备播出来了"。
            if let Err(e) = start_streaming_playback(uio_id, play_cad, conv, &mmio) {
                logf(format_args!("[intel-hda] streaming playback not started: {e:?}\n"));
                logln(b"[intel-hda] driver stays resident WITHOUT audio (honest: not claiming playback)");
            }
        }
    } else {
        logln(b"[intel-hda] no stereo output converter found; skipping playback");
    }

    logln(b"[intel-hda] bring-up pass (controller claimed + reset; codec responses above are real)");
    Ok(())
}

/// 从 argv 解析 `--quiet`：抑制逐步取证（见 [`logf`] 说明）。
///
/// 逐字节比较，不依赖 libc/std；argv 由内核 exec 路径经栈传递（首个参数为程序名）。
fn parse_quiet(argc: isize, argv: *const *const u8) -> bool {
    const FLAG: &[u8] = b"--quiet";
    if argv.is_null() {
        return false;
    }
    let n = if argc < 0 { 0 } else { argc as usize };
    for i in 0..n {
        // SAFETY: 内核按 argv[0..argc] 传入以 NUL 结尾的 C 字符串数组，
        // 索引 i < argc 恒在界内；逐字节读到 NUL 即止。
        let sp = unsafe { *argv.add(i) };
        if sp.is_null() {
            continue;
        }
        let mut j = 0usize;
        let mut same = true;
        loop {
            // SAFETY: 同上，C 字符串以 NUL 结尾。
            let b = unsafe { *sp.add(j) };
            if b == 0 {
                break;
            }
            if j >= FLAG.len() || b != FLAG[j] {
                same = false;
            }
            j += 1;
        }
        if same && j == FLAG.len() {
            return true;
        }
    }
    false
}

#[unsafe(no_mangle)]
pub extern "C" fn user_main(argc: isize, argv: *const *const u8) -> i32 {
    // ---- J-TOKEN-C（ADR-043 决策 2 / ADR-044 落地第三件）：本进程 stdout 只进诊断通道 ----
    //
    // 本驱动是 init 在启动链里自动拉起的**守护**，它的 stdout 与用户的 shell 共用
    // 同一个 sink ⇒ 周期心跳（LPIB/rotate/stats）会插进用户正在输入的命令行中间。
    // 接上 `/devices/console-log`（dup2 到 fd 1/2）之后：**串口照收（诊断不断链），
    // 屏幕不再被打断**。这正是 ADR-043 把「非 owner 输出如何处置」定为用户态策略的落地：
    // 本系统选「转日志」，不选「丢弃」——丢弃等于丢证据（S09）。
    //
    // 失败**非致命**：接不上就继续跑（驱动功能不依赖 stdout），但必须如实报一行——
    // 此时还没接上，这行会照常上屏，正是我们要的可见性。
    if attach_diagnostic_stdout().is_err() {
        logln(b"[intel-hda] WARN: attach_diagnostic_stdout failed; screen may stay noisy");
    }
    // 详细取证默认开启；init 以 `--quiet` 拉起本驱动以避免淹没 shell。
    // SAFETY: 单线程用户态驱动，此处是 QUIET 的唯一写入点（run() 之后只读）。
    unsafe {
        QUIET = parse_quiet(argc, argv);
    }
    let rc = match run() {
        Ok(()) => { logln(b"[intel-hda] done OK"); 0 }
        Err(e) => { logf(format_args!("[intel-hda] failed: {e:?}\n")); 1 }
    };


    // ---- 初始化失败：如实退出，绝不进入常驻循环 ----
    //
    // 【缺陷与修复】此前本函数**无条件**进入下方常驻循环，`run()` 的成败只决定日志。
    // 于是「无 HDA 控制器」这条失败路径上：驱动打印一行 `no pci-hda device` 之后
    // 照样常驻，用几微秒一轮的 `yield_now()` 空转。实测（2 个独立会话）：
    //   pid 5 的 yield 计数 = 10,098,479；shell (pid 7) = 1,521 —— 比例 **2760:1**。
    // 前台 `spinburn` 启动后，全系统再无任何输出，`^C` 永久静默。
    //
    // 常驻的**理由**是「保护已建成的 DMA 缓冲不被
    // UserAddressSpace::destroy() 回收」（见下方说明）——该理由只在
    // **初始化成功、DMA 缓冲确实存在**时成立。失败路径上没有任何
    // 需要保护的缓冲，常驻不但无意义，还会拖死整机。
    //
    // 退出安全性：失败返回点均早于流建立（`stream_loop` 是 `run()`
    // 内唯一的不返回成功出口）。即便已 `driver_claim` 映射了 MMIO，
    // 退出时回收映射亦属正确——那正是「放弃该设备」应有的语义。
    if rc != 0 {
        return rc;
    }

    // ---- 初始化成功：常驻 ----
    //
    // 【关键】驱动程序绝不能在完成初始化后退出。
    //
    // 退出会让内核回收本进程的 UserAddressSpace，其中 `destroy()` 会遍历 areas 并对
    // 每个 `DmaBuffer` 区逐页 `deallocate_frame` —— 即把 CORB/RIRB/BDL/PCM 的物理帧
    // 交还帧分配器。此后这些帧被重新分配给其它进程，其代码写进我们仍在使用的 DMA 页：
    //   * 设备经 DMA 读到的 CORB 命令变成 x86 机器码 -> 命令"取走了却没有应答"；
    //   * BDL 条目被覆盖 -> QEMU 记 `bdl/0: 0x0 +0x0, 0x0`，LPIB 恒 0；
    //   * RIRB 应答写进已被他人占用的页 -> 驱动永远读不到。
    // 实测序列（修复前）：[A] RIRB帧 -> ... -> [F] [A] [F] [A] ... 持续往返。
    //
    // 真实驱动是常驻的：初始化完成后必须持续持有 DMA 缓冲与 MMIO 映射。
    // 这里进入一个永不返回的等待循环（后续可替换为处理 IRQ / 服务播放请求）。
    logln(b"[intel-hda] entering resident loop (holding DMA buffers)");
    loop {
        // 保持进程存活、DMA 缓冲不被回收。让出 CPU 让其它任务推进。
        let _ = libsys::yield_now();
    }
}






















