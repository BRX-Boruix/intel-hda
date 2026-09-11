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

use libsys::*;

// ---------- 控制器 MMIO 寄存器偏移（ICH6，源自 QEMU intel-hda-defs.h）----------
pub const REG_GCAP: u64 = 0x00;
pub const REG_GCTL: u64 = 0x08;
pub const GCTL_RESET: u32 = 1 << 0;
pub const REG_WAKEEN: u64 = 0x0c;
pub const REG_STATESTS: u64 = 0x0e;
pub const REG_GSTS: u64 = 0x10;
pub const REG_INTCTL: u64 = 0x20;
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
        Some(unsafe { core::ptr::read_volatile(self.addr(off) as *const u32) })
    }
    pub fn read16(&self, off: u64) -> Option<u16> {
        if off + 2 > self.len { return None; }
        Some(unsafe { core::ptr::read_volatile(self.addr(off) as *const u16) })
    }
    pub fn read8(&self, off: u64) -> Option<u8> {
        if off + 1 > self.len { return None; }
        Some(unsafe { core::ptr::read_volatile(self.addr(off) as *const u8) })
    }
    pub fn write32(&self, off: u64, v: u32) { unsafe { core::ptr::write_volatile(self.addr(off) as *mut u32, v) } }
    pub fn write16(&self, off: u64, v: u16) { unsafe { core::ptr::write_volatile(self.addr(off) as *mut u16, v) } }
    pub fn write8(&self, off: u64, v: u8) { unsafe { core::ptr::write_volatile(self.addr(off) as *mut u8, v) } }
}

fn logln(msg: &[u8]) { let _ = write(STDOUT, msg); let _ = write(STDOUT, b"\n"); }
fn logf(args: core::fmt::Arguments) { let s = alloc::format!("{}", args); logln(s.as_bytes()); }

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
pub const SD_CTL_TAG_SHIFT: u32 = 20;
pub const SD_CTL_TAG_MASK: u32 = 0xf << 20;
// 流状态字节（SD_STS，偏移 +3）：FIFO 就绪位。
pub const SD_REG_STS: u64 = 0x03;
pub const SD_STS_FIFO_READY: u32 = 1 << 5;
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
    logf(format_args!(
        "[intel-hda] GCAP={gcap:#06x} OSS={oss} ISS={iss} -> first OUT index={first_out} base={:#x}\n",
        0x80 + first_out * 0x20
    ));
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
    FMT_BITS_CODE_16, FMT_MULT_X1, FMT_RATE_CODE_48K, make_format_word, parse_format_word,
    WIDGET_AUDIO_OUTPUT, WIDGET_PIN_COMPLEX,
};

/// 本驱动声明要用的音频参数（**断言值**，与能力位图比对）。
pub const FMT_CHANNELS: u32 = 2;      // 立体声
pub const FMT_BITS: u32 = 16;         // 16 位样本
pub const FMT_RATE_HZ: u32 = 48000;   // 48kHz

/// 音频格式字：2ch/16bit/48k。由命名字段**算出**，不再是裸字面量。
///
/// 等价性由宿主测试 `fmt_word_matches_the_historically_hardcoded_value` 保证：
/// 它断言此为 `0x11`——即改造前后逐位一致。
pub const STREAM_FMT: u32 = make_format_word(FMT_CHANNELS, FMT_BITS_CODE_16, FMT_RATE_CODE_48K, FMT_MULT_X1);
pub const STREAM_TAG: u32 = 1;

/// R1 求证用的断言值（供 `query_and_gate_format` 使用，S15 单点定义）。
pub const STREAM_RATE_HZ: u32 = FMT_RATE_HZ;
pub const STREAM_BITS: u32 = FMT_BITS;
pub const STREAM_CHANNELS: u32 = FMT_CHANNELS;

// codec verb 扩展常量。
pub const AC_VERB_SET_STREAM_FORMAT: u32 = 0x200;
pub const AC_VERB_SET_CHANNEL_STREAMID: u32 = 0x706;
pub const AC_VERB_GET_STREAM_FORMAT: u32 = 0x0a00;
pub const AC_VERB_GET_CONV: u32 = 0x0f06;

/// 填一块 16bit 立体声 48k 正弦音到 dst（frames 帧数）。
fn fill_sine(dst: *mut u16, frames: usize, freq: u32) {
    // 纯整数相位累加，避免 f32 采样（no_std 无 libm 也能做，用整数查表近似正弦）。
    // 用 16 位有符号采样；简单相位 sin 近似：此处用查表 256 点正弦。
    const LEN: usize = 256;
    static TABLE: [i16; LEN] = make_sine_table();
    let sr = 48000u32;
    let mut ph: u32 = 0;
    // 每帧每周期推进 = freq/sr * LEN 步。
    let step = ((freq) * LEN as u32 / sr) as u32;
    for i in 0..frames {
        let s = TABLE[(ph as usize) & (LEN - 1)] as i16;
        unsafe { core::ptr::write_volatile(dst.add(i * 2), s as u16) };
        unsafe { core::ptr::write_volatile(dst.add(i * 2 + 1), s as u16) };
        ph = ph.wrapping_add(step.max(1));
    }
}

const fn make_sine_table() -> [i16; 256] {
    let mut t = [0i16; 256];
    let mut i = 0;
    while i < 256 {
        // 16 位正弦峰 ~±16384；避免浮点，用 512 点二次近似法过于复杂，
        // 此处用 1/4 正弦对称递推采样：取 sin 表近似=对每一度算 i*2π/256。
        // no_std const fn 无浮点/三角函数，改用分段线性三角波近似正弦（纯整数）。
        // 三角波在音色上是 100% 谐波，听感不同但仍是真实 PCM。为贴近正弦，
        // 用 8 段抛物线近似 x(1-x) 造软失真近正弦——这里取最简：三角波作可听证据。
        let x = (i as i32) % 256;
        let v = if x < 128 { (x * 256) / 128 - 128 } else { 384 - (x * 256) / 128 };
        t[i] = ((v * 127) / 128) as i16;
        i += 1;
    }
    t
}


/// 播一段 PCM：配置 codec 输出转换器绑定流 + 编程 OUT 流描述符 + 起 DMA。
/// 返回缓冲用户 VA（释放时用）与是否有真实 DMA 推进证据（读 SDnLPIB）。
fn start_playback(cad: u32, conv: u32, mmio: &HdaMmio) -> Result<(u64, u64), Error> {
    // 两次**独立**的一致性 DMA 分配：BDL 独占 1 页、PCM 独占 8 页。
    const FRAMES: usize = 8192;                 // 帧数
    const PCM_BYTES: u32 = (FRAMES * 4) as u32; // 帧*2ch*2B = 32768
    const PAGE: u32 = 4096;
    let bdl_va = driver_dma_alloc(PAGE as u64)?;
    let bdl_phys = driver_dma_phys(bdl_va)?;
    let pcm_va = driver_dma_alloc(PCM_BYTES as u64)?;
    let pcm_phys = driver_dma_phys(pcm_va)?;
    let bdl_v = bdl_va as *mut u8;
    let pcm_v = pcm_va as *mut u8;
    logf(format_args!("[intel-hda] bdl vaddr={bdl_va:#x} phys={bdl_phys:#x}\n"));
    logf(format_args!("[intel-hda] pcm vaddr={pcm_va:#x} phys={pcm_phys:#x} len={PCM_BYTES}\n"));

    // 填 BDL：addr=u64 LE | len=u32@+8 | flags=u32@+12。
    // 用**两条**各 0x4000 的描述符（LVI=1，末条置 IOC）覆盖整个 PCM 区，
    // 以检验单条描述符（LVI=0）是否被控制器/设备侧的环形语义拒绝。
    const HALF: u32 = PCM_BYTES / 2;
    // BDL 条目 = 16 字节：addr(u64)@+0 | len(u32)@+8 | flags(u32)@+12。
    // 用**字节偏移**显式寻址，避免指针类型转换带来的步进歧义。
    unsafe {
        let put = |off: usize, bytes: &[u8]| {
            for (i, b) in bytes.iter().enumerate() {
                core::ptr::write_volatile(bdl_v.add(off + i), *b);
            }
        };
        // entry 0 @ byte 0
        put(0, &pcm_phys.to_le_bytes());
        put(8, &HALF.to_le_bytes());
        put(12, &0u32.to_le_bytes());
        // entry 1 @ byte 16（末条，IOC=bit0）
        put(16, &(pcm_phys + HALF as u64).to_le_bytes());
        put(24, &HALF.to_le_bytes());
        put(28, &1u32.to_le_bytes());
        core::arch::x86_64::_mm_sfence();
    }
    let b0 = unsafe { core::ptr::read_volatile(bdl_v as *const u64) };
    let b1 = unsafe { core::ptr::read_volatile((bdl_v as *const u32).add(2)) };
    logf(format_args!("[intel-hda] BDL wrote: addr=0x{b0:x} len={b1}\n"));
    // 【自证】逐字节回读 BDL 页前 16 字节并原样打印：不依赖任何跨 boot 的地址配对，
    // 报告值即本进程此刻在该 VA 看到的内容（页表映射真值）。
    {
        let mut bytes = [0u8; 32];
        for i in 0..32usize {
            bytes[i] = unsafe { core::ptr::read_volatile(bdl_v.add(i)) };
        }
        logf(format_args!(
            "[intel-hda] BDL bytes[{bdl_phys:#x}]: e0={:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}/{}{}{}{}/{}{}{}{} e1={:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}/{}{}{}{}/{}{}{}{}\n",
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
            bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15],
            bytes[16], bytes[17], bytes[18], bytes[19], bytes[20], bytes[21], bytes[22], bytes[23],
            bytes[24], bytes[25], bytes[26], bytes[27], bytes[28], bytes[29], bytes[30], bytes[31]
        ));
        // 同时把解码值打出来，便于与 QEMU 的 bdl/N 日志逐字段对照。
        let e0a = u64::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7]]);
        let e0l = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
        let e1a = u64::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19], bytes[20], bytes[21], bytes[22], bytes[23]]);
        let e1l = u32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]);
        logf(format_args!("[intel-hda] BDL decoded: e0 addr={e0a:#x} len={e0l:#x} | e1 addr={e1a:#x} len={e1l:#x}\n"));
    }
    // 填 PCM（方波/正弦）。
    fill_sine(pcm_v as *mut u16, FRAMES, 440);

    // 1. codec 输出转换器：绑定流号 + 设格式（先于启动，让控制器起流时可匹配）。
    let _ = codec_verb_ic(mmio, cad, conv, AC_VERB_SET_CHANNEL_STREAMID, STREAM_TAG << 4);
    let _ = codec_verb_ic(mmio, cad, conv, AC_VERB_SET_STREAM_FORMAT, STREAM_FMT);
    let sfmt = codec_verb_ic(mmio, cad, conv, AC_VERB_GET_STREAM_FORMAT, 0).unwrap_or(0);
    let sconv = codec_verb_ic(mmio, cad, conv, AC_VERB_GET_CONV, 0).unwrap_or(0);
    logf(format_args!("[intel-hda] codec conv {conv} fmt=0x{sfmt:04x} conv=0x{sconv:04x}\n"));

    // 2. 位置缓冲（DPLBASE，控制器级）**必须在起流之前**编程：HDA 规范要求
    //    DPLBASE 在流未运行时设置；起流后再写会打断引擎状态。
    let posv = driver_dma_alloc(64)?;
    let posphys = driver_dma_phys(posv)?;
    for i in 0..64u64 { unsafe { core::ptr::write_volatile((posv as *mut u8).add(i as usize), 0u8) }; }
    mmio.write32(REG_DPLBASE, (posphys as u32) | 1); // DPEN bit0 + 基址
    mmio.write32(REG_DPUBASE, (posphys >> 32) as u32);
    // 回读确认 DPLBASE 真正锁存（QEMU wmask=0xffffff81，bit0=DPEN 可写）。
    let dp_rb = mmio.read32(REG_DPLBASE).unwrap_or(0);
    logf(format_args!(
        "[intel-hda] DPLBASE write {:#010x} (pos phys {posphys:#x}) read-back {dp_rb:#010x} DPEN={}\n",
        (posphys as u32) | 1,
        (dp_rb & 1) != 0
    ));

    // 3. 流描述符：SRST 置位→清零握手 → CBL/LVI/FMT/BDL → RUN。
    // 基址由 GCAP 的 ISS/OSS 经规范公式推出（输出流起始索引 = ISS+1）。
    let (stream_idx, base) = hda_out_stream_location(&mmio)?;
    mmio.write32(base + SD_REG_CTL, SD_CTL_STREAM_RESET);
    // 真实等待 SRST 生效（读回该位），而不是盲目 yield。
    let mut srst_ok = false;
    for _ in 0..100_000u32 {
        if mmio.read32(base + SD_REG_CTL).unwrap_or(0) & SD_CTL_STREAM_RESET != 0 {
            srst_ok = true;
            break;
        }
        let _ = yield_now();
    }
    logf(format_args!("[intel-hda] stream SRST set ack={srst_ok}
"));
    mmio.write32(base + SD_REG_CTL, 0);
    let mut srst_clr = false;
    for _ in 0..100_000u32 {
        if mmio.read32(base + SD_REG_CTL).unwrap_or(1) & SD_CTL_STREAM_RESET == 0 {
            srst_clr = true;
            break;
        }
        let _ = yield_now();
    }
    logf(format_args!(
        "[intel-hda] stream SRST cleared ack={srst_clr} CTL={:#010x}\n",
        mmio.read32(base + SD_REG_CTL).unwrap_or(0)
    ));
    // CBL/LVI/FMT/BDL 在 SRST 清零后、RUN 之前一次性编程。
    mmio.write32(base + SD_REG_BDLPL, (bdl_phys & 0xffff_ffff) as u32);
    mmio.write32(base + SD_REG_BDLPU, (bdl_phys >> 32) as u32);
    mmio.write32(base + SD_REG_CBL, PCM_BYTES);
    mmio.write16(base + SD_REG_LVI, 1); // 2 条描述符（entry 0/1）。
    mmio.write16(base + SD_REG_FMT, STREAM_FMT as u16);
    // 回读四个描述符寄存器，确认控制器真的收下了（而非被静默丢弃）。
    let rdbdlpl = mmio.read32(base + SD_REG_BDLPL).unwrap_or(0);
    let rdcbl = mmio.read32(base + SD_REG_CBL).unwrap_or(0);
    let rdlvi = mmio.read16(base + SD_REG_LVI).unwrap_or(0);
    let rdfmt = mmio.read16(base + SD_REG_FMT).unwrap_or(0);
    logf(format_args!(
        "[intel-hda] SD regs rb: BDLPL={rdbdlpl:#010x} (want {:#010x}) CBL={rdcbl:#x} (want {PCM_BYTES:#x}) LVI={rdlvi} FMT={rdfmt:#06x} (want {STREAM_FMT:#06x})\n",
        (bdl_phys & 0xffff_ffff) as u32
    ));
    // 4. 起流：stream tag + RUN。
    mmio.write32(base + SD_REG_CTL, ((STREAM_TAG << SD_CTL_TAG_SHIFT) & SD_CTL_TAG_MASK) | SD_CTL_DMA_START);
    logf(format_args!("[intel-hda] OUT stream started (RUN) @ base {base:#x}\n"));

    // 5. 轮询 DPIB 中的 LPIB，判断 DMA 是否真的在推进。
    //
    //    QEMU 写 DPIB 的地址是 dp_lbase + 8 * (st - d->st)，其中 (st - d->st) 是
    //    **数组下标**（= stream_idx），而非流号。故偏移 = 8*stream_idx 字节
    //    = u32 下标 2*stream_idx。此处与描述符基址同源，避免两处硬编码不一致。
    //
    //    用轮询而非固定长睡：一旦观察到推进即可返回，无推进时才耗尽预算。
    //    LPIB 由控制器在每次 DMA 搬运后写回，是"流真的在跑"的直接证据。
    let lpib_slot = (posv as *const u32).wrapping_add((stream_idx as usize) * 2);
    let mut lpib_last = 0u32;
    let mut advanced = false;
    for _ in 0..40u32 {
        let _ = sleep(1_000_000);
        let cur = unsafe { core::ptr::read_volatile(lpib_slot) };
        if cur != lpib_last {
            advanced = true;
            // 已观察到推进；再取一次确认稳定后即可退出，无需跑满 40 轮。
            let _ = sleep(1_000_000);
            lpib_last = unsafe { core::ptr::read_volatile(lpib_slot) };
            break;
        }
        let _ = yield_now();
    }
    logf(format_args!(
        "[intel-hda] DPIB stream_idx={stream_idx} LPIB={lpib_last} advanced={advanced}\n"
    ));
    Ok((bdl_va, if advanced { 1 } else { 0 }))
}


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
    let step_db = amp_step_to_db(amp.step_code);
    logf(format_args!(
        "[intel-hda] R1 amp {nid} AMP_OUT_CAP=0x{raw:08x} offset={} step={:?}dB steps={} mute={}\n",
        amp.has_offset, step_db, amp.num_steps, amp.mute_capable
    ));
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
            logf(format_args!("[intel-hda] format gate passed ({reason}); starting PCM playback\n"));
            match start_playback(play_cad, conv, &mmio) {
                Ok((_va, adv)) => logf(format_args!("[intel-hda] playback started, DMA advanced={adv}\n")),
                Err(e) => logf(format_args!("[intel-hda] playback failed: {e:?}\n")),
            }
        }
    } else {
        logln(b"[intel-hda] no stereo output converter found; skipping playback");
    }

    logln(b"[intel-hda] bring-up pass (controller claimed + reset; codec responses above are real)");
    Ok(())
}

#[unsafe(no_mangle)]
pub extern "C" fn user_main(_argc: isize, _argv: *const *const u8) -> i32 {
    let _rc = match run() {
        Ok(()) => { logln(b"[intel-hda] done OK"); 0 }
        Err(e) => { logf(format_args!("[intel-hda] failed: {e:?}\n")); 1 }
    };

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






















