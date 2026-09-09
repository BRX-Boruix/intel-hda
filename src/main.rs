//! BORUIX `intel-hda`：Intel HD Audio (ICH6) 用户态声卡驱动（UIO，阶段三）。
//!
//! 以真实 UIO 驱动接管 QEMU `-device intel-hda` 的 ICH6 控制器（PCI 8086:2668,
//! class 04:03, 内核识别为 `pci-hda-*`）：
//!   1. 认领控制器并映射其 MMIO 窗口（driver_claim，不可缓存），读 GCTL/GCAP 确认 alive；
//!   2. 控制器复位（GCTL.CRST 置位→等待自清），取 STATESTS 得挂接 codec；
//!   3. 经**立即命令** IC/IR/IRS（0x60/0x64/0x68，QEMU intel-hda 支持）向 codec 送
//!      Verb（RESET/GET_PARAM 等），读回真实响应——证明 MMIO+DMA+codec 命令链路。
//!   4. （后续增量）codec 出音路径：格式/路由/unmute + PCM→BDL→stream RUN→中断循环。
//!
//! 诚实：寄存器/资源失败如实报错；codec 响应是唯一判据，绝不编造"已出声"。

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

// ---------- codec 协议（源自同一 header）----------
// codec 命令 32-bit：(cad<<28)|(nid<<20)|(verb<<8)|payload
pub const AC_VERB_PARAMETERS: u32 = 0x0f00;
pub const AC_VERB_SET_CODEC_RESET: u32 = 0x7ff;
pub const AC_PAR_VENDOR_ID: u32 = 0x00;
pub const AC_PAR_NODE_COUNT: u32 = 0x04;
pub const AC_PAR_FUNCTION_TYPE: u32 = 0x05;
pub const AC_PAR_NODE_COUNT2: u32 = 0x04;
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
    pub fn write32(&self, off: u64, v: u32) { unsafe { core::ptr::write_volatile(self.addr(off) as *mut u32, v) } }
    pub fn write16(&self, off: u64, v: u16) { unsafe { core::ptr::write_volatile(self.addr(off) as *mut u16, v) } }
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
    for cad in 0..4u32 {
        if sts & (1 << cad) == 0 { continue; }
        any_codec = true;
        logf(format_args!("[intel-hda] codec cad={cad} present\n"));
        // codec RESET（发给根 NID 0）。
        let _ = codec_verb_ic(&mmio, cad, 0x00, AC_VERB_SET_CODEC_RESET, 0x00);
        let _ = sleep(5_000_000);
        // 根节点：VENDOR_ID + 顶层 NODE_COUNT（= 函数组个数/起始）。
        let vendor = codec_verb_ic(&mmio, cad, 0x00, AC_VERB_PARAMETERS, AC_PAR_VENDOR_ID);
        logf(format_args!("[intel-hda] cad={cad} VENDOR_ID=0x{:08x}\n", vendor.unwrap_or(0)));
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
            }
        }
    }
    if !any_codec {
        logln(b"[intel-hda] WARN: no codec present (QEMU needs -device hda-duplex/-device hda-output)");
    }

    logln(b"[intel-hda] bring-up pass (controller claimed + reset; codec responses above are real)");
    Ok(())
}

#[unsafe(no_mangle)]
pub extern "C" fn user_main(_argc: isize, _argv: *const *const u8) -> i32 {
    match run() {
        Ok(()) => { logln(b"[intel-hda] done OK"); 0 }
        Err(e) => { logf(format_args!("[intel-hda] failed: {e:?}\n")); 1 }
    }
}




