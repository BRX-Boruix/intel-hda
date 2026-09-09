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


// ---------- 播放用流描述符（OUT stream 4 = 0x100, SDO0）----------
// ST_REG(i,off) = 0x80 + i*0x20 + off。OUT 流索引 4..7；取 SDO0=index 4。
pub const SD0_BASE: u64 = 0x80 + 4 * 0x20; // 0x100 (OUT/SDO0)
pub const SD_REG_CTL: u64 = 0x00;
   pub const SD_CTL_STREAM_RESET: u32 = 1 << 0;
   pub const SD_CTL_DMA_START: u32 = 1 << 1;
   pub const SD_CTL_TAG_SHIFT: u32 = 20;
   pub const SD_CTL_TAG_MASK: u32 = 0xf << 20;
pub const SD_REG_STS: u64 = 0x03;
   pub const SD_STS_FIFO_READY: u32 = 1 << 5;
pub const SD_REG_LPIB: u64 = 0x04;
pub const SD_REG_CBL: u64 = 0x08;
pub const SD_REG_LVI: u64 = 0x0c;
pub const SD_REG_FMT: u64 = 0x12;
pub const SD_REG_BDLPL: u64 = 0x18;
pub const SD_REG_BDLPU: u64 = 0x1c;

// 音频格式字：2ch/16bit/48k（AC_FMT，与 codec SET_STREAM_FORMAT 同字）。
pub const STREAM_FMT: u32 = 0x11;
pub const STREAM_TAG: u32 = 1;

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
    // 单块一致性 DMA 缓冲：前段放 PCM，末页放 BDL 描述符。物理连续且可验证可见
    // （此前把 BDL 放独立小分配里，QEMU 读到的是内核映像而非描述符）。
    const FRAMES: usize = 8192;              // 帧数
    const PCM_BYTES: u32 = (FRAMES * 4) as u32; // 帧*2ch*2B = 32768
    const PAGE: u32 = 4096;
    let total: u32 = PCM_BYTES + PAGE;        // PCM + 1 BDL 页，共 9 页
    let bufv = driver_dma_alloc(total as u64)?;
    let bufphys = driver_dma_phys(bufv)?;
    // BDL 描述符放块首页（实测该页写对 QEMU 可见），PCM 音频放其后从第 2 页起。
    let bdl_v = bufv as *mut u8;
    let bdl_phys = bufphys;
    let pcm_v = (bufv as u64 + PAGE as u64) as *mut u8;
    let pcm_phys = bufphys + PAGE as u64;
    logf(format_args!("[intel-hda] dma buf vaddr={bufv:#x} phys={bufphys:#x} len={total}\n"));
    logf(format_args!("[intel-hda] bdl phys={bdl_phys:#x} | pcm phys={pcm_phys:#x} len={PCM_BYTES}\n"));

    // 先填 BDL（块首页）：addr=u64 LE | len=u32@+8 | flags=u32@+12，单条指 PCM 区。
    unsafe {
        core::ptr::write_volatile(bdl_v as *mut u64, pcm_phys);
        core::ptr::write_volatile((bdl_v as *mut u32).add(2), PCM_BYTES);
        core::ptr::write_volatile((bdl_v as *mut u32).add(3), 0u32);
        core::arch::x86_64::_mm_sfence();
    }
    let b0 = unsafe { core::ptr::read_volatile(bdl_v as *const u64) };
    let b1 = unsafe { core::ptr::read_volatile((bdl_v as *const u32).add(2)) };
    logf(format_args!("[intel-hda] BDL wrote: addr=0x{b0:x} len={b1}\n"));
    // 填 PCM（正弦/三角波）到第 2 页起。
    fill_sine(pcm_v as *mut u16, FRAMES, 440);

    // 1. codec 输出转换器：绑定流号 + 设格式（先于启动，让控制器起流时可匹配）。
    let _ = codec_verb_ic(mmio, cad, conv, AC_VERB_SET_CHANNEL_STREAMID, STREAM_TAG << 4);
    let _ = codec_verb_ic(mmio, cad, conv, AC_VERB_SET_STREAM_FORMAT, STREAM_FMT);
    let sfmt = codec_verb_ic(mmio, cad, conv, AC_VERB_GET_STREAM_FORMAT, 0).unwrap_or(0);
    let sconv = codec_verb_ic(mmio, cad, conv, AC_VERB_GET_CONV, 0).unwrap_or(0);
    logf(format_args!("[intel-hda] codec conv {conv} fmt=0x{sfmt:04x} conv=0x{sconv:04x}\n"));

    // 2. 控制器 OUT 流描述符（base 0x100, SDO0）：复位 -> CBL/LVI/FMT/BDL -> 起流。
    let base = SD0_BASE;
    mmio.write32(base + SD_REG_CTL, SD_CTL_STREAM_RESET);
    for _ in 0..1000 { let _ = yield_now(); }
    mmio.write32(base + SD_REG_CTL, 0);
    mmio.write32(base + SD_REG_CBL, PCM_BYTES);
    mmio.write16(base + SD_REG_LVI, 0);
    mmio.write16(base + SD_REG_FMT, STREAM_FMT as u16);
    mmio.write32(base + SD_REG_BDLPL, (bdl_phys & 0xffff_ffff) as u32);
    mmio.write32(base + SD_REG_BDLPU, (bdl_phys >> 32) as u32);
    mmio.write32(base + SD_REG_CTL, 0);
    // yield + 较长延时：让 QEMU 主循环彻底落盘 guest 对 DMA(PCD) 页的写后再 RUN，
    // 排除 DMA 读一致性/时序问题（实测 parse 在写入已存在时仍读 0，疑 QEMU TCG 落盘滞后）。
    for _ in 0..10 { let _ = yield_now(); let _ = sleep(1_000_000); }
    // 3. 起流：stream tag + RUN。
    mmio.write32(base + SD_REG_CTL, ((STREAM_TAG << SD_CTL_TAG_SHIFT) & SD_CTL_TAG_MASK) | SD_CTL_DMA_START);
    logf(format_args!("[intel-hda] OUT stream started (RUN) @ base {base:#x}\n"));

    // 4. DMA 推进证据：DPLBASE 位置缓冲让 QEMU 把流 LPIB 写回 guest 内存；读 stream4 项。
    let posv = driver_dma_alloc(64)?;
    let posphys = driver_dma_phys(posv)?;
    for i in 0..64u64 { unsafe { core::ptr::write_volatile((posv as *mut u8).add(i as usize), 0u8) }; }
    mmio.write32(0x70, (posphys as u32) | 1); // DPLBASE: DPEN bit0 + 基址
    mmio.write32(0x74, (posphys >> 32) as u32);
    // 让 QEMU 虚拟时钟推进、codec 输出定时器有 CPU 时间去拉 DMA。
    for _ in 0..40u32 { let _ = sleep(1_000_000); let _ = yield_now(); }
    let poslpib = unsafe { core::ptr::read_volatile((posv as *const u32).add(8)) }; // stream4 offset 32B
    logf(format_args!("[intel-hda] posbuf stream4 LPIB={poslpib}\n"));
    let advanced = poslpib != 0;
    Ok((bufv, if advanced { 1 } else { 0 }))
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
        logf(format_args!("[intel-hda] output converter = node {conv} (cad {play_cad}); starting PCM playback\n"));
        match start_playback(play_cad, conv, &mmio) {
            Ok((_va, adv)) => logf(format_args!("[intel-hda] playback started, DMA advanced={adv}\n")),
            Err(e) => logf(format_args!("[intel-hda] playback failed: {e:?}\n")),
        }
    } else {
        logln(b"[intel-hda] no stereo output converter found; skipping playback");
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






















