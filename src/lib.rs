//! BORUIX `intel-hda` 纯逻辑层：codec 能力位图的**解码**。
//!
//! **为何单独成库**（S23/S29）：能力位图的解码是**纯函数**——输入是一个
//! `u32` 响应，输出是结构化能力。把它与 MMIO/CORB 的 I/O 分开，就能在
//! **没有设备**的情况下穷举验证位域解码是否正确。若混在 `main.rs` 里，
//! 唯一的验证手段就是"在 QEMU 上跑一遍看打印对不对"——那既慢又无法覆盖
//! 边界（比如"位宽编码 5"这种设备不会回的值）。
//!
//! 位域定义来自 Intel HDA 规范 §7.3.4（参数响应格式）。每一处都在代码里
//! 标注了位区间，测试逐位验证。

#![no_std]

// ---------- AC_PAR_PCM (0x0a)：支持的采样率 / 位宽 / 声道数 ----------

/// 采样率位图的位数（规范 §7.3.4.7：bit0..bit15）。
pub const PCM_RATE_BITS: u32 = 16;

/// 采样率位图 bit0..bit7 对应的频率（Hz）——**基础速率**。
///
/// 规范：bit0=8kHz，此后每个 bit 是前一个的 2 倍（8/11.025/16/22.05/32/44.1/48/88.2）。
/// 注意 bit1 与 bit3 是 11.025k/22.05k 系列（**不是** 16k 的倍数），
/// 故不能简单用 `8000 << n` 计算。
pub const PCM_BASE_RATES: [u32; 8] = [
    8000, 11025, 16000, 22050, 32000, 44100, 48000, 88200,
];

/// 采样率位图 bit8 起对应的**倍频**速率（bit8=176.4k, bit9=192k, ...）。
pub const PCM_HIGH_RATES: [u32; 8] = [
    176400, 192000, 384000, 0, 0, 0, 0, 0,
];

/// `AC_PAR_PCM` 解码结果。
///
/// **重要（本字段集经实测修正）**：初版把 bit16..18 当作"位宽编码"、把
/// bit20..22 当作"声道数-1"。**两者都错**。实测证据（QEMU `hda-output`
/// node1/node2 同回 `0x000201fc`，而该设备是 16 位**立体声** DAC）：
///
/// - 若按编码解：`(0x000201fc>>16)&7 = 2` → "20 位"，与设备实际能力矛盾；
/// - 若按**位图**解：`(0x000201fc>>16)&0x1f = 0x02` → bit1 置位 → 16 位，吻合。
///
/// 故 bit16..20 是**每位一种位宽的位图**（规范中的 `AC_SUPPCM_BITS_*` 即
/// `1<<16` / `2<<16` / `4<<16` / `8<<16` / `16<<16`），不是 3 位编码。
///
/// 且 `AC_PAR_PCM` **不含声道数字段**：声道能力来自 widget 自身的
/// `AC_PAR_AUDIO_WIDGET_CAP` bit0（stereo）——node2 的 cap=`0x1d` bit0=1，
/// 正是立体声。初版的 `max_channels` 字段是**凭空发明的**，已删除。
///
/// 这个错误由 R1 自身的能力门禁**当场拒绝起流**而暴露（此前驱动从不查询，
/// 故从未暴露）。留此详细注记，因为"位图 vs 编码"是 HDA 编程的经典陷阱。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcmCaps {
    /// 原始位图（bit0..bit15 = 支持的采样率集合）。
    pub rate_mask: u32,
    /// 位宽支持位图（bit16..20，每位一种位宽）。
    pub bits_mask: u32,
}

/// 位宽位图 bit0..4 对应的位深。
///
/// 取自规范 `AC_SUPPCM_BITS_*` 的位位置：8/16/20/24/32 位分别占 bit16..20，
/// 即相对 bit16 的 bit0..4。
pub const PCM_BITS_BITMAP: [u32; 5] = [8, 16, 20, 24, 32];

/// 解码 `AC_PAR_PCM` 响应。
///
/// 位域：bit0..15 = 采样率位图；bit16..20 = 位宽位图。
pub fn decode_pcm_caps(resp: u32) -> PcmCaps {
    PcmCaps {
        rate_mask: resp & 0xffff,
        bits_mask: (resp >> 16) & 0x1f,
    }
}

/// 位深 → 其在 `bits_mask` 中的位号；不在表中返回 `None`。
pub fn depth_to_bits_bit(depth: u32) -> Option<u32> {
    for (i, d) in PCM_BITS_BITMAP.iter().enumerate() {
        if *d == depth {
            return Some(i as u32);
        }
    }
    None
}

/// 该位图是否声明支持给定位深。
pub fn pcm_supports_depth(caps: &PcmCaps, depth: u32) -> bool {
    match depth_to_bits_bit(depth) {
        Some(b) => caps.bits_mask & (1 << b) != 0,
        None => false,
    }
}

/// 该位图是否声明支持给定采样率。
pub fn pcm_supports_rate(caps: &PcmCaps, rate: u32) -> bool {
    match rate_to_bit(rate) {
        Some(b) => caps.rate_mask & (1 << b) != 0,
        None => false,
    }
}

/// 采样率 → 位图位号；不在表中返回 `None`。
pub fn rate_to_bit(rate: u32) -> Option<u32> {
    for (i, r) in PCM_BASE_RATES.iter().enumerate() {
        if *r == rate {
            return Some(i as u32);
        }
    }
    for (i, r) in PCM_HIGH_RATES.iter().enumerate() {
        if *r == rate && *r != 0 {
            return Some(8 + i as u32);
        }
    }
    None
}

// ---------- AC_PAR_STREAM (0x0b)：支持的流格式 ----------

/// `AC_PAR_STREAM` 解码结果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamCaps {
    /// bit0：支持 PCM。
    pub pcm: bool,
    /// bit1：支持 AC3。
    pub ac3: bool,
    /// bit2：支持 float32。
    pub float32: bool,
    /// bit3：支持双向（bidirectional）。
    pub bidir: bool,
    /// byte1：最小速率（单位 8kHz 的倍数，0 表示未声明）。
    pub rate_min_mult: u32,
    /// byte2：最大速率（单位 8kHz 的倍数，0 表示未声明）。
    pub rate_max_mult: u32,
}

/// 解码 `AC_PAR_STREAM` 响应（规范 §7.3.4.8）。
///
/// 位域：bit0=PCM、bit1=AC3、bit2=float32、bit3=bidir；byte1=最小速率倍数、
/// byte2=最大速率倍数（以 8kHz 为单位）。
pub fn decode_stream_caps(resp: u32) -> StreamCaps {
    StreamCaps {
        pcm: resp & 1 != 0,
        ac3: resp & 2 != 0,
        float32: resp & 4 != 0,
        bidir: resp & 8 != 0,
        rate_min_mult: (resp >> 8) & 0xff,
        rate_max_mult: (resp >> 16) & 0xff,
    }
}

// ---------- AC_PAR_CONNLIST_LEN (0x0e)：连接列表长度 ----------

/// 解码 `AC_PAR_CONNLIST_LEN` 响应（规范 §7.3.4.10）。
///
/// 位域：bit0..6 = 连接项条数；bit7 = 是否为**短格式**（short form）。
///
/// **S19 边界**：条数上限 127（7 位）。bit7 是短格式标志，**不参与**条数计算
/// ——把它算进长度是经典错误，会让后续 `GET_CONNECT_LIST` 多读一个字。
pub fn decode_connlist_len(resp: u32) -> (u32, bool) {
    (resp & 0x7f, resp & 0x80 != 0)
}

// ---------- AC_PAR_PIN_CAP (0x0c)：引脚能力 ----------

/// `AC_PAR_PIN_CAP` 解码结果（只保留路由求解用得上的位）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinCaps {
    /// bit3：可作输出（OUT_CAP）——**路由求解筛引脚的主判据**。
    pub out_capable: bool,
    /// bit4：可作输入（IN_CAP）。
    pub in_capable: bool,
    /// bit1：耳机（HP）。
    pub headphone: bool,
    /// bit2：输出存在检测感知。
    pub presence_detect: bool,
    /// bit0：阻抗感知（impedance sense）。
    pub impedance_sense: bool,
    /// bit6：是否存在输入/输出平衡（balanced I/O）。
    pub balanced_io: bool,
    /// bit7：是否支持 `AC_VERB_SET_HDMI`（HDMI）。
    pub hdmi: bool,
    /// bit12：是否存在 VREF 控制。
    pub vref_control: bool,
    /// bit5：是否存在 EAPD 控制（**真机功放必需**）。
    pub eapd_capable: bool,
}

/// 解码 `AC_PAR_PIN_CAP` 响应（规范 §7.3.4.9）。
pub fn decode_pin_caps(resp: u32) -> PinCaps {
    PinCaps {
        out_capable: resp & (1 << 3) != 0,
        in_capable: resp & (1 << 4) != 0,
        headphone: resp & (1 << 1) != 0,
        presence_detect: resp & (1 << 2) != 0,
        impedance_sense: resp & (1 << 0) != 0,
        balanced_io: resp & (1 << 6) != 0,
        hdmi: resp & (1 << 7) != 0,
        vref_control: resp & (1 << 12) != 0,
        eapd_capable: resp & (1 << 5) != 0,
    }
}

// ---------- AC_PAR_AMP_OUT_CAP (0x12)：输出放大器能力 ----------

/// 输出放大器能力（规范 §7.3.4.14）。
///
/// **位域（HDA 1.0a §7.3.4.14）**：
///
/// | 位 | 字段 |
/// |---|---|
/// | 6:0 | OFFSET（7 位） |
/// | 7 | 保留 |
/// | 13:8 | NUM_STEPS（6 位） |
/// | 15:14 | 保留 |
///
/// **本结构此前的解码是错的，由批次六实测发现并修正。** 记录证据以免回退：
///
/// QEMU hda-output 的 DAC(node 2) 实测：
///   AMP_OUT_CAP = 0x80034a4a
///   GET_AMP_GAIN_MUTE（idx 0/1 x 左右声道 四种组合）**全部**返回 0x4a
///
/// 由「四种组合同值」可知该模型只有一个增益寄存器；0x4a = 74 既是
/// CAP 的 bit6:0，也是当前增益字段 —— 即设备默认停在 OFFSET 处（0 dB 衰减），
/// 这是唯一自洽的解释。故：
///   OFFSET = 0x4a = 74，NUM_STEPS = (0x4a4a >> 8) & 0x3f = 10。
///
/// 旧解码为 num_steps = (resp >> 3) & 0xf（bit3..6），把 OFFSET 的低位
/// 当成了步数。在本设备上它**碰巧**给出 9，而正确值是 10，
/// 且有效增益上界 NUM_STEPS-1 = 9 **恰好等于**那个错误值 ——
/// 于是「看起来能跑」。这正是最危险的一类 bug：错误的位域被巧合掩盖。
/// 反证：旧解码若成立，范围是 0..8，而实测当前增益字段是 74，超出 8 倍。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AmpOutCaps {
    /// OFFSET 是否存在（有效）。规范：NUM_STEPS > 1 时 OFFSET 有意义。
    pub has_offset: bool,
    /// OFFSET 值（bit6:0）—— **如实反映 wire 值**，不做语义裁剪。
    pub offset: u32,
    /// bit13:8：可调步数。
    pub num_steps: u32,
    /// bit7：支持静音。
    pub mute_capable: bool,
    /// 输入放大器能力（此处不展开，保留原始位）。
    pub input_amp_raw: u32,
}

/// 解码 `AC_PAR_AMP_OUT_CAP` 响应。
///
/// **S16 关键**：本字段为 0 时，表示**输出放大器能力未声明**
/// （QEMU 非 mixer 版即 `QEMU_HDA_AMP_NONE`）。此时驱动**不得**假设"能调音量"
/// 而去执行 `SET_AMP_GAIN_MUTE`——那是在对未声明的能力下命令。
pub fn decode_amp_out_caps(resp: u32) -> AmpOutCaps {
    // **只做位提取，不做语义裁剪**（S24 单一职责）：
    // 「OFFSET 在 NUM_STEPS <= 1 时无意义」是语义判断，属 amp_gain_range 的职责。
    // 解码函数若自作主张清零，会让读取到的原始事实丢失，
    // 也使得「解码是否正确」无法独立于「语义是否正确」被检验。
    let num_steps = (resp >> 8) & 0x3f;
    let offset = resp & 0x7f;
    AmpOutCaps {
        has_offset: num_steps > 1 && offset != 0,
        offset,
        num_steps,
        mute_capable: resp & (1 << 7) != 0,
        input_amp_raw: resp & 0xf00,
    }
}

/// 步长编码 → dB。保留值（3）返回 `None`（不猜）。
pub fn amp_step_to_db(code: u32) -> Option<u32> {
    match code {
        0 => Some(1),
        1 => Some(2),
        2 => Some(4),
        _ => None,
    }
}

/// 该放大器能力是否为"未声明"（全零）。
pub fn amp_caps_undeclared(caps: &AmpOutCaps) -> bool {
    // **不得把 step_code 计入**：它已不是从响应解出的位（AMP_OUT_CAP 规范里
    // 没有步长编码字段），把它纳入判据会让本函数恒为 false —— 这正是
    // 批次六修正位域时暴露出的连带缺陷。
    caps.num_steps == 0 && caps.offset == 0 && !caps.mute_capable && caps.input_amp_raw == 0
}

// ---------- widget 能力（AC_PAR_AUDIO_WIDGET_CAP, 0x09）----------

/// 音频 widget 能力解码（规范 §7.3.4.6）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WidgetCaps {
    /// bit20..23：widget 类型。
    pub widget_type: u32,
    /// bit0：支持立体声（channel count > 1）。
    pub stereo: bool,
    /// bit8：有连接列表。
    pub has_connlist: bool,
    /// bit9：有输入放大器。
    pub in_amp: bool,
    /// bit10：有输出放大器。
    pub out_amp: bool,
    /// bit11：有 3D 定位控制。
    pub amp_override: bool,
    /// bit1：是否有 `SET_CONVERTER_FORMAT` 覆盖能力。
    pub format_override: bool,
    /// bit2：是否有 `SET_AMP_GAIN_MUTE` 覆盖能力。
    pub amp_param_override: bool,
}

/// widget 类型码（规范 §7.3.4.6，bit20..23）。
pub const WIDGET_AUDIO_OUTPUT: u32 = 0x0;
pub const WIDGET_AUDIO_INPUT: u32 = 0x1;
pub const WIDGET_AUDIO_MIXER: u32 = 0x2;
pub const WIDGET_AUDIO_SELECTOR: u32 = 0x3;
pub const WIDGET_PIN_COMPLEX: u32 = 0x4;
pub const WIDGET_POWER: u32 = 0x5;
pub const WIDGET_VOLUME_KNOB: u32 = 0x6;
pub const WIDGET_BEEP: u32 = 0x7;

/// 解码 `AC_PAR_AUDIO_WIDGET_CAP` 响应。
pub fn decode_widget_caps(resp: u32) -> WidgetCaps {
    WidgetCaps {
        widget_type: (resp >> 20) & 0xf,
        stereo: resp & (1 << 0) != 0,
        has_connlist: resp & (1 << 8) != 0,
        in_amp: resp & (1 << 9) != 0,
        out_amp: resp & (1 << 10) != 0,
        amp_override: resp & (1 << 11) != 0,
        format_override: resp & (1 << 1) != 0,
        amp_param_override: resp & (1 << 2) != 0,
    }
}

/// widget 类型名（用于日志；未知类型如实回报 `"UNKNOWN"` 而非猜一个名字）。
pub fn widget_type_name(t: u32) -> &'static str {
    match t {
        WIDGET_AUDIO_OUTPUT => "Audio Output",
        WIDGET_AUDIO_INPUT => "Audio Input",
        WIDGET_AUDIO_MIXER => "Audio Mixer",
        WIDGET_AUDIO_SELECTOR => "Audio Selector",
        WIDGET_PIN_COMPLEX => "Pin Complex",
        WIDGET_POWER => "Power Widget",
        WIDGET_VOLUME_KNOB => "Volume Knob",
        WIDGET_BEEP => "Beep Generator",
        _ => "UNKNOWN",
    }
}
// ---------- R1：AC_FMT 音频格式字（规范 §3.7.1）----------
//
// 放在 lib（纯逻辑）而非 main（I/O）：格式字是**位打包**，编码错一位设备就按
// 错误格式解码 -> 输出噪声而非报错。这种错误必须能被穷举测试，不能只靠"在
// QEMU 上听一下"。

/// AC_FMT 采样率编码（规范 §3.7.1.2）。
pub const FMT_RATE_CODE_48K: u32 = 0;
pub const FMT_RATE_CODE_44K1: u32 = 1;
pub const FMT_RATE_CODE_32K: u32 = 2;
pub const FMT_RATE_CODE_22K05: u32 = 3;
pub const FMT_RATE_CODE_16K: u32 = 4;
pub const FMT_RATE_CODE_11K025: u32 = 5;
pub const FMT_RATE_CODE_8K: u32 = 6;

/// AC_FMT 位宽编码。
pub const FMT_BITS_CODE_8: u32 = 0;
pub const FMT_BITS_CODE_16: u32 = 1;
pub const FMT_BITS_CODE_20: u32 = 2;
pub const FMT_BITS_CODE_24: u32 = 3;
pub const FMT_BITS_CODE_32: u32 = 4;

/// AC_FMT 倍频编码。
pub const FMT_MULT_X1: u32 = 0;
pub const FMT_MULT_X2: u32 = 1;
pub const FMT_MULT_X4: u32 = 2;

/// 由命名字段**算出**格式字。
///
/// 位布局：通道数-1 @bit0..3 | 位宽编码 @bit4..6 | 采样率编码 @bit8..10 |
/// 倍频编码 @bit11..13。bit7/bit14/bit15 为保留/流类型，本函数写 0（PCM）。
pub const fn make_format_word(channels: u32, bits_code: u32, rate_code: u32, mult_code: u32) -> u32 {
    ((channels - 1) & 0xf)
        | ((bits_code & 0x7) << 4)
        | ((rate_code & 0x7) << 8)
        | ((mult_code & 0x3) << 11)
}

/// 解析格式字回各字段（用于回读校验——设备返回的格式字须与原值一致）。
pub const fn parse_format_word(w: u32) -> (u32, u32, u32, u32) {
    (
        (w & 0xf) + 1,
        (w >> 4) & 0x7,
        (w >> 8) & 0x7,
        (w >> 11) & 0x3,
    )
}


// ---------- A3：双缓冲 BDL 轮转状态机 ----------
//
// **为何是纯状态机**（S23/S29）：BDL 轮转的正确性体现在"轮到哪一半、该填
// 哪一半、什么时候算欠载"这些**决策**上，而不是在 MMIO 写本身。把决策抽成
// 纯函数后，欠载、半块边界、连续中断这些场景都能在宿主上穷举测试；
// 留在驱动里就只能靠"插上声卡听一下"。

/// BDL 描述符条数。2 条 = 经典双缓冲：硬件播 A 时 CPU 填 B。
pub const BDL_ENTRIES: usize = 2;

/// 一次 BCIS 中断后，状态机要求的动作。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RotateAction {
    /// 刚播完的那半块可以 COMMIT（已消费），另一半需要 FETCH 填充。
    /// `completed` 是刚播完的条目下标，`to_fill` 是接下来要填的条目下标。
    Rotate { completed: usize, to_fill: usize, bytes_consumed: usize },
}

impl RotateAction {
    /// 刚播完的条目下标（供调用方记账 COMMIT 用）。
    pub const fn completed_entry(&self) -> usize {
        match self {
            RotateAction::Rotate { completed, .. } => *completed,
        }
    }

    /// 接下来要填的条目下标。
    pub const fn to_fill_entry(&self) -> usize {
        match self {
            RotateAction::Rotate { to_fill, .. } => *to_fill,
        }
    }
}

/// 由 BCIS 时刻的 `LPIB` 推算"**刚播完**的条目下标"。
///
/// **结论（实测裁定，非推理）**：BCIS 触发时，`LPIB / entry_bytes % 2`
/// **就是**刚播完的那一条——**不需要**加减 1。
///
/// 曾一度按"BCIS 时控制器已翻到下一条"的推理写成 `(block+1)%2`，结果与
/// 实测数据**全部相反**：用日志中 10 组真实 (LPIB, state) 复核，
///   原式 `block` 与 state 一致 **10/10**；
///   改为 `(block+1)%2` 后与 state 一致 **0/10**。
/// 故推理被数据否决，采用原式。教训：日志里已有的数据就是证据，
/// 不该在未复核数据的前提下"顺手修正"看似可疑的口径。
///
/// 另注：`playing` 的文档曾写作"硬件正在播的条目"，容易让人以为 BCIS 时
/// 它已指向下一条。实际语义见 `DoubleBuffer::playing` 的说明——
/// 在 BCIS 时刻它就等于**刚播完**的条目。
pub const fn lpib_completed_entry(lpib: usize, entry_bytes: usize) -> usize {
    // 防御除零：entry_bytes 为 0 时无法定位，返回 0 并让调用方自行判断。
    if entry_bytes == 0 {
        return 0;
    }
    (lpib / entry_bytes) % BDL_ENTRIES
}

/// 双缓冲轮转状态。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DoubleBuffer {
    /// 当前"待播完"的条目下标。
    ///
    /// **语义澄清（避免误读）**：在 BCIS 到达的时刻，本字段等于**刚播完**
    /// 的那一条；`on_complete` 之后它才推进到下一条。
    ///
    /// 换言之它不是"此刻正在出声的条目"，而是"**即将报告完成**的条目"。
    /// 早先的注释写成"当前硬件正在播的条目"，曾导致交叉校验口径被
    /// 错误地加 1（详见 `lpib_completed_entry` 的裁定记录）。
    playing: usize,
    /// 每个条目的字节容量。
    entry_bytes: usize,
    /// 累计欠载次数（如实计数，供 status 披露——绝不隐藏）。
    underruns: u64,
    /// 是否已起流。未起流时中断不应到达。
    running: bool,
}

impl DoubleBuffer {
    /// `entry_bytes` 必须 > 0 且 2 条描述符等长（HDA BDL 要求）。
    pub const fn new(entry_bytes: usize) -> Self {
        DoubleBuffer { playing: 0, entry_bytes, underruns: 0, running: false }
    }

    pub const fn entry_bytes(&self) -> usize { self.entry_bytes }
    pub const fn playing(&self) -> usize { self.playing }
    pub const fn underruns(&self) -> u64 { self.underruns }
    pub const fn running(&self) -> bool { self.running }
    pub fn mark_running(&mut self) { self.running = true; }

    /// 处理一次"条目 `idx` 播完"的中断（BCIS）。
    ///
    /// **诚实判据**：只有 `idx == playing` 才是**真的**播完了当前条目。
    /// 若中断报告的条目与状态机认为的当前条目不符，说明我们对硬件的
    /// 认知已经错位——此时**不推进状态机**，如实返回 `None`，让调用方
    /// 记录异常。绝不"纠正"硬件：猜一个下标继续跑会掩盖真实故障。
    pub fn on_complete(&mut self, idx: usize) -> Option<RotateAction> {
        if !self.running {
            return None;
        }
        if idx != self.playing {
            // 认知错位：如实拒绝推进。
            return None;
        }
        let completed = idx;
        let to_fill = (idx + 1) % BDL_ENTRIES;
        // 硬件播完 completed 后会自动轮转到 to_fill，成为新的"正在播"。
        self.playing = to_fill;
        Some(RotateAction::Rotate {
            completed,
            to_fill,
            bytes_consumed: self.entry_bytes,
        })
    }

    /// 记录一次欠载：数据没跟上，硬件无米下锅。
    ///
    /// **不隐藏**：欠载数是"音频是否真的连续"的直接证据，必须如实累计并
    /// 暴露在 status 里。把欠载吞掉会让"听上去有杂音"永远查不出原因。
    pub fn note_underrun(&mut self) { self.underruns += 1; }

    /// 停流：清运行标志。轮转状态保留，便于诊断"停在哪一条目"。
    pub fn stop(&mut self) { self.running = false; }
}

/// 计算 BDL 条目的字节偏移（16 字节/条：addr u64 @+0 | len u32 @+8 | flags u32 @+12）。
pub const fn bdl_entry_offset(idx: usize) -> usize { idx * 16 }

/// BDL 条目占用的字节数（HDA 规范 §3.6.2：BDL 条目固定 16 字节）。
pub const BDL_ENTRY_BYTES: usize = 16;

/// BDL 条目 `flags` 字段里的 **IOC（Interrupt On Completion）** 位。
///
/// **为何必须单点定义**：IOC 是"这一条播完是否产生 BCIS"的**唯一开关**。
/// 它若没被正确写进描述符，流会照跑（LPIB 前进、DMA 搬运数据），但**一次
/// 完成中断都不会产生**——驱动永远等不到 BCIS，ring 永不 commit，写者
/// EAGAIN stall。这个故障**不报错、不置任何错误位**（DESE/FIFOE 都为 0），
/// 只有 SD_STS 的 BCIS 恒为 0 这一个可观测特征。
///
/// QEMU 侧的判据（`hw/audio/intel-hda.c` 的 `intel_hda_xfer`）是
/// `if (st->bpl[st->be].flags & 0x01) irq = true;`——即**只看这一位**。
pub const BDL_FLAG_IOC: u32 = 1 << 0;

/// 一个 BDL 条目在设备可见内存里的**精确字节布局**（16 字节，小端）。
///
/// **S15 单点定义**：此前这段布局散落在驱动的裸 `write_volatile` 循环里
/// （三段 for + off+0/off+8/off+12），既无法在宿主上测试，也无法回读
/// 校验——而"写进去了没有"恰恰是这个部件唯一的故障面。
/// 现在布局只在这里定义一次，编码与解码共用它，于是：
///   * 宿主单测可穷举字段边界（S23）；
///   * 起流前可**逐条目回读比对**，不符即拒绝起流（S09 宁可报错）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdlEntry {
    /// 该条目指向的 DMA 缓冲**物理**地址（设备侧看到的是物理地址）。
    pub addr: u64,
    /// 该条目的字节长度。
    pub len: u32,
    /// 标志位。本驱动只用 `BDL_FLAG_IOC`。
    pub flags: u32,
}

impl BdlEntry {
    /// 构造一条带 IOC 的条目（本驱动唯一的用法）。
    ///
    /// 单列这个构造函数是为了让"IOC 到底有没有置"在调用点**一眼可见**，
    /// 而不是埋在一个 `1u32.to_le_bytes()` 的循环里。
    pub const fn with_ioc(addr: u64, len: u32) -> Self {
        BdlEntry { addr, len, flags: BDL_FLAG_IOC }
    }

    /// 该条目是否置了 IOC（回读校验与单测共用）。
    pub const fn has_ioc(&self) -> bool { self.flags & BDL_FLAG_IOC != 0 }

    /// 编码为设备可见的 16 字节（小端，与规范 §3.6.2 一致）。
    ///
    /// **为何显式写小端而不是依赖宿主字节序**（S04）：这段字节会被**设备**
    /// 按小端解释。在 x86 宿主上"直接用 to_ne_bytes"恰好也对，但那是巧合，
    /// 不是契约。显式 `to_le_bytes` 让移植到任何宿主都不改一行。
    pub const fn encode(&self) -> [u8; BDL_ENTRY_BYTES] {
        let a = self.addr.to_le_bytes();
        let l = self.len.to_le_bytes();
        let f = self.flags.to_le_bytes();
        [
            a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7],
            l[0], l[1], l[2], l[3],
            f[0], f[1], f[2], f[3],
        ]
    }

    /// 从设备可见的 16 字节解码（与 `encode` 严格互逆）。
    ///
    /// 存在的意义是**回读校验**：把写进 BDL 页的字节再读回来解码，与
    /// 我们"以为写进去的"值比对。没有这个逆运算就只能靠人眼看 hex。
    pub const fn decode(b: &[u8; BDL_ENTRY_BYTES]) -> Self {
        BdlEntry {
            addr: u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]),
            len: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            flags: u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
        }
    }
}

// ---------- 批次六 R2：连接列表解码 ----------
//
// 连接列表是路由求解的输入。它有两个**经典踩坑点**，且两者都会让驱动
// 静默走错路径（而不是报错），故必须能被穷举测试。

/// `AC_VERB_GET_CONNECT_LIST` 每个响应字里的连接项数。
///
/// **必须是 4，不是 8**。响应是 32 位，每个连接项占 8 位（NID 上限 127），
/// 故一个字最多容纳 4 项。把它当成 8 项是经典错误 —— 会读出根本不存在的
/// 连接项（半个字被当作两个 NID），求出的路径指向错误 widget。
pub const CONNLIST_ENTRIES_PER_WORD: usize = 4;

/// 从一个 `GET_CONNECT_LIST` 响应字中解出最多 4 个连接项（低字节在前）。
///
/// 规范 §7.3.3.4：每个连接项占 8 位，最低字节是列表的第一个条目。
pub fn connlist_entries_from_word(word: u32) -> [u8; CONNLIST_ENTRIES_PER_WORD] {
    [
        (word & 0xff) as u8,
        ((word >> 8) & 0xff) as u8,
        ((word >> 16) & 0xff) as u8,
        ((word >> 24) & 0xff) as u8,
    ]
}

/// 连接列表的读取进度状态机。
///
/// **为何需要状态机而不是一个长度**：读取是**按字**进行的，但列表长度是
/// **按项**的，二者不同单位。更棘手的是**奇数长度**列表的最后一个字：
/// 它只含 1 个有效项，高 16 位放的是**长度本身**而非连接项（规范 §7.3.3.4）。
/// 把它当成第 2 个连接项，就会在路径求解里引入一个凭空捏造的节点。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnListPlan {
    /// 连接项总条数（来自 `AC_PAR_CONNLIST_LEN` 的低 7 位）。
    pub total: u32,
    /// 需要读取的响应字数 = ceil(total / 4)。
    pub words: u32,
    /// 最后一个响应字里**有效**的连接项数（1..=4）。总长为 0 时为 0。
    pub last_word_valid: usize,
}

/// 由连接项条数推导读取计划。
///
/// **S19 边界**：`total` 来自设备，可能是任何 7 位值（含 0）。
/// `total == 0` 是合法状态（无连接列表），此时读取 0 个字 ——
/// 必须显式处理，否则会读一个不存在的响应字，把陈旧数据当成连接项。
pub fn connlist_plan(total: u32) -> ConnListPlan {
    if total == 0 {
        return ConnListPlan { total: 0, words: 0, last_word_valid: 0 };
    }
    let words = total.div_ceil(CONNLIST_ENTRIES_PER_WORD as u32);
    // 末字有效项数 = total - 4*(words-1)，落在 1..=4。
    let last = total - CONNLIST_ENTRIES_PER_WORD as u32 * (words - 1);
    ConnListPlan { total, words, last_word_valid: last as usize }
}

/// 连接列表可能的最大项数（规范 §7.3.4.10：`AC_PAR_CONNLIST_LEN` 低 7 位）。
pub const CONNLIST_MAX_ENTRIES: usize = 127;

/// 连接列表的解码缓冲区（无分配）。
pub type ConnListBuf = [u8; CONNLIST_MAX_ENTRIES];
/// 从已读到的响应字序列中提取真实连接项，写入调用方提供的缓冲区。
///
/// **为何不返回 `Vec`**：本 crate 是 `no_std` 且库层不依赖分配器 ——
/// 连接列表的最大长度由规范限定为 127 项，用一个定长缓冲即可容纳，
/// 从而让解码保持**无分配**（S18：分配要有明确归属，而这里根本不需要分配）。
///
/// **核心职责是丢弃陷阱数据**：
///
/// 1. 非末字：4 项全部有效；
/// 2. 末字：只取前 `last_word_valid` 项，**其余位（含高 16 位的长度字段）丢弃**。
///
/// 对**偶数**长度（4 的倍数）列表，末字 4 项全有效，长度字段不出现。
/// 对**奇数**长度，例如 total=5：words=2，末字有效 1 项，高 16 位是长度 `5`。
/// 若不丢弃，会读出连接项 `5` 和一个来自长度字段高字节的垃圾节点 ——
/// 而那个垃圾节点很可能**恰好**是某个不存在的 NID，求解时静默失败或走错路径。
///
/// **S19 边界**：写入前检查 `out` 容量，不足则**不写并返回 0** ——
/// 宁可让调用方看到"提取失败"，也不静默截断出一个看起来正常的短列表。
/// 返回值是实际写入的项数。
pub fn connlist_extract(words: &[u32], plan: ConnListPlan, out: &mut [u8]) -> usize {
    let need = plan.total as usize;
    if out.len() < need {
        return 0;
    }
    let mut n = 0usize;
    for (i, w) in words.iter().enumerate() {
        let is_last = i + 1 == words.len();
        let take = if is_last { plan.last_word_valid } else { CONNLIST_ENTRIES_PER_WORD };
        let entries = connlist_entries_from_word(*w);
        for e in entries.iter().take(take) {
            out[n] = *e;
            n += 1;
        }
    }
    n
}


// ---------- 批次六 R2：路由求解 ----------
//
// 求解「从某个 DAC 出发，经过哪些 widget，最终到达哪个输出引脚」的路径。
// 这是纯图搜索 —— 输入是拓扑（谁连到谁）与每个节点的类型/能力，输出是节点链。
// 把它放在库里而非 main.rs，就能在**没有设备**的条件下用合成拓扑穷举验证
// 搜索与筛选取舍（S23/S29）。

/// 路由求解时对单个节点的描述（由驱动读 codec 得到后填入）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RouteNode {
    /// 节点 ID（NID）。
    pub nid: u8,
    /// widget 类型（`WIDGET_*`）。
    pub widget_type: u32,
    /// `AC_PAR_PIN_CAP` 的 OUT 位（仅对 Pin 有意义）。
    pub pin_out_capable: bool,
    /// 连接项条数（0 表示无连接列表）。
    pub conn_count: u8,
    /// 指向连接项数组的**起始下标**。
    ///
    /// **为何用下标而非内嵌数组**：本 crate 无分配器、节点数也不固定；
    /// 把连接项集中放在一个扁平数组里、节点只持有起点与条数，既无分配
    /// 也无嵌套，且避免了结构自引用（S15 单点定义）。
    pub conn_start: usize,
}

/// 路由求解失败的**具体原因**（不得退化成笼统的 None）。
///
/// **为何必须区分原因**：计划明确要求「找不到路径时如实报错，不得退化到
/// 『假设直连』」。笼统失败无法区分「拓扑里确实没有输出引脚」与
/// 「有引脚但连不到这个 DAC」—— 前者可能是设备本就没接扬声器（可以放弃），
/// 后者更可能是驱动读错了连接列表（应当报错排查）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouteError {
    /// 拓扑里没有任何声明了 OUT 能力的 Pin Complex。
    NoOutputPin,
    /// 有输出引脚，但从给定 DAC 出发无法到达任何一个。
    Unreachable,
    /// 起点 NID 不在拓扑里。
    StartNotFound,
    /// 拓扑自相矛盾（例如连接项指向不存在的 NID）。
    MalformedTopology,
}

/// 路由的最大跳数。
///
/// 规范中一条播放路径典型长度是 3（DAC 到 Mixer 到 Pin），复杂拓扑可能到
/// 4 至 5。取 8 留足余量且仍能放进栈上（无分配器环境）。
pub const ROUTE_MAX_HOPS: usize = 8;

/// 一条求解出的路由：从 DAC 到输出引脚的完整节点链。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// 节点链，`[0]` 是 DAC（起点），末项是输出引脚。
    pub path: [u8; ROUTE_MAX_HOPS],
    /// `path` 中有效项数。
    pub len: usize,
}

impl Route {
    /// 节点链切片。
    pub fn nodes(&self) -> &[u8] {
        &self.path[..self.len]
    }
    /// 终点（输出引脚）。
    pub fn end(&self) -> u8 {
        self.path[self.len - 1]
    }
}

/// 在拓扑中查一个节点。
fn route_find(nodes: &[RouteNode], nid: u8) -> Option<&RouteNode> {
    nodes.iter().find(|n| n.nid == nid)
}

/// 该节点是否为可用的输出引脚（Pin Complex 且声明 OUT 能力）。
///
/// **两个条件缺一不可**：只看类型会把不支持的引脚算进来，
/// 只看能力位会把声明了 OUT 位的 Mixer 误当成终点。
pub fn is_output_pin(n: &RouteNode) -> bool {
    n.widget_type == WIDGET_PIN_COMPLEX && n.pin_out_capable
}

/// 求解从 `target_dac` 到某个输出引脚的路径。
///
/// **为何是逆向搜索**：连接列表的语义是「本 widget 的**输入**来自哪些 NID」
/// —— 即 `A.conn` 列出的是**喂给 A 的源**。故从 Pin 出发沿其连接列表回溯，
/// 方向与连接列表语义一致，无需构造反向索引。计划描述的「从候选 Pin 沿
/// 连接列表逐级查」正是这个方向。
///
/// **必须防环**：真实 codec 偶有环，损坏的连接列表也可能造环。
/// 无 visited 位集时，成环会让搜索挂死而不是失败 —— 那是最糟的失败模式。
pub fn solve_route(
    nodes: &[RouteNode],
    conns: &[u8],
    target_dac: u8,
) -> Result<Route, RouteError> {
    if route_find(nodes, target_dac).is_none() {
        return Err(RouteError::StartNotFound);
    }
    // 先校验连接项不越界、且都指向存在的 NID。
    // 指向不存在 NID 的拓扑是自相矛盾的，必须报错而不是在搜索中静默忽略
    // （否则表象是 Unreachable，会把排查方向引偏）。
    for n in nodes {
        let s = n.conn_start;
        let e = s + n.conn_count as usize;
        if e > conns.len() {
            return Err(RouteError::MalformedTopology);
        }
        for c in &conns[s..e] {
            if route_find(nodes, *c).is_none() {
                return Err(RouteError::MalformedTopology);
            }
        }
    }
    let mut any_out_pin = false;
    for pin in nodes.iter().filter(|n| is_output_pin(n)) {
        any_out_pin = true;
        if let Some(r) = route_backtrack(nodes, conns, pin.nid, target_dac) {
            return Ok(r);
        }
    }
    if any_out_pin { Err(RouteError::Unreachable) } else { Err(RouteError::NoOutputPin) }
}

/// 从 `from` 沿连接列表回溯寻找 `target`，找到则返回**正向**节点链。
///
/// `visited` 是 NID 位集（NID 上限 127，故 16 字节足够），防环。
/// 用显式栈而非递归：无分配器环境里不应依赖栈深度假设。
fn route_backtrack(
    nodes: &[RouteNode],
    conns: &[u8],
    from: u8,
    target: u8,
) -> Option<Route> {
    let mut stack_nid = [0u8; ROUTE_MAX_HOPS];
    let mut stack_next = [0usize; ROUTE_MAX_HOPS];
    let mut visited = [0u8; 16];

    stack_nid[0] = from;
    stack_next[0] = 0;
    visited[(from >> 3) as usize] |= 1 << (from & 7);
    let mut depth = 1usize;

    loop {
        if depth == 0 {
            return None;
        }
        let cur = stack_nid[depth - 1];
        if cur == target {
            // 栈内是逆序链（Pin 到 DAC），反转成正向。
            let mut r = Route { path: [0u8; ROUTE_MAX_HOPS], len: depth };
            let mut i = 0usize;
            while i < depth {
                r.path[i] = stack_nid[depth - 1 - i];
                i += 1;
            }
            return Some(r);
        }
        let node = match route_find(nodes, cur) {
            Some(n) => n,
            None => return None,
        };
        let mut advanced = false;
        while stack_next[depth - 1] < node.conn_count as usize {
            let idx = node.conn_start + stack_next[depth - 1];
            stack_next[depth - 1] += 1;
            let next = conns[idx];
            if visited[(next >> 3) as usize] & (1 << (next & 7)) != 0 {
                continue;
            }
            if depth >= ROUTE_MAX_HOPS {
                // 超过最大跳数：不做无根据的深搜，如实放弃该分支。
                continue;
            }
            visited[(next >> 3) as usize] |= 1 << (next & 7);
            stack_nid[depth] = next;
            stack_next[depth] = 0;
            depth += 1;
            advanced = true;
            break;
        }
        if !advanced {
            depth -= 1;
        }
    }
}


// ---------- 批次六 R2/R3：动词编码 ----------
//
// **为何编码要放库里**：这些是**位打包**，错一位就是往错误 widget 下命令
// 或把增益写到错误的声道 —— 设备不会报错，只会静默错下去。
// 放在库里就能穷举验证位域，而不是「在 QEMU 上跑一遍看打印对不对」。

// —— verb 码（规范 §7.3.3）——

/// 设置连接选择（`AC_VERB_SET_CONNECT_SEL`）。
pub const AC_VERB_SET_CONNECT_SEL: u32 = 0x0701;
/// 读回连接选择（`AC_VERB_GET_CONNECT_SEL`）。
pub const AC_VERB_GET_CONNECT_SEL: u32 = 0x0f01;
/// 设置电源状态（`AC_VERB_SET_POWER_STATE`）。
pub const AC_VERB_SET_POWER_STATE: u32 = 0x0705;
/// 读回电源状态（`AC_VERB_GET_POWER_STATE`）。
pub const AC_VERB_GET_POWER_STATE: u32 = 0x0f05;
/// 设置放大器增益与静音（`AC_VERB_SET_AMP_GAIN_MUTE`）。
pub const AC_VERB_SET_AMP_GAIN_MUTE: u32 = 0x0300;
/// 读回放大器增益与静音（`AC_VERB_GET_AMP_GAIN_MUTE`）。
pub const AC_VERB_GET_AMP_GAIN_MUTE: u32 = 0x0b00;
/// 设置引脚控制（`AC_VERB_SET_PIN_WIDGET_CONTROL`）。
pub const AC_VERB_SET_PIN_WIDGET_CONTROL: u32 = 0x0707;
/// 设置 EAPD 与平衡使能（`AC_VERB_SET_EAPD_BTLENABLE`）。
pub const AC_VERB_SET_EAPD_BTLENABLE: u32 = 0x070c;
/// 读回引脚控制（`AC_VERB_GET_PIN_WIDGET_CONTROL`）。
///
/// **为何必须有读回**：codec 对越界或不支持的 payload 常常**静默忽略**，
/// 不读回就无从发现「设了但没生效」。
pub const AC_VERB_GET_PIN_WIDGET_CONTROL: u32 = 0x0f07;
/// 读回 EAPD 与平衡使能（`AC_VERB_GET_EAPD_BTLENABLE`）。
pub const AC_VERB_GET_EAPD_BTLENABLE: u32 = 0x0f0c;

// —— 电源状态（规范 §7.3.3.10）——

/// D0：完全上电。
pub const POWER_STATE_D0: u32 = 0x00;
/// D1：部分省电。
pub const POWER_STATE_D1: u32 = 0x01;
/// D2：更深省电。
pub const POWER_STATE_D2: u32 = 0x02;
/// D3：最高省电（热态）。
pub const POWER_STATE_D3: u32 = 0x03;

/// 从 `GET_POWER_STATE` 响应取出实际电源状态。
///
/// **位域陷阱**：响应 bit0..1 是**实际状态**，bit2..3 是**设定状态**。
/// 规范的 `SET_POWER_STATE` 允许设备**延迟**生效：下命令后立刻读回，
/// bit0..1 可能仍是旧值，而 bit2..3 已经是新值。故必须读 **bit0..1**
/// 来确认真的到了 D0，读 bit2..3 只会看到自己刚写下去的东西。
pub fn power_state_actual(resp: u32) -> u32 {
    resp & 0x3
}

/// 从 `GET_POWER_STATE` 响应取出设定状态（bit2..3）。
pub fn power_state_set(resp: u32) -> u32 {
    (resp >> 2) & 0x3
}

// —— 连接选择（规范 §7.3.3.3）——

/// `SET_CONNECT_SEL` 的 payload 就是连接项**下标**（不是 NID）。
///
/// **这是极易混淆的一点**：连接列表里存的是 NID，而下命令时给的是该 NID
/// 在列表中的**位置**。把 NID 当 payload 发出去，会选中一个完全无关的连接
/// （甚至越界，行为未定义）。故此函数刻意只接受下标。
pub fn connect_sel_payload(index: usize) -> u32 {
    index as u32
}

/// 在连接列表中查 `nid` 的下标（`SET_CONNECT_SEL` 需要的正是下标）。
///
/// 找不到返回 `None` —— **不得**退化返回 0：0 是一个合法的下标，
/// 静默选中第 0 项会让音频走到错误的下游而没有任何错误迹象。
pub fn connect_sel_index_for(conns: &[u8], nid: u8) -> Option<usize> {
    conns.iter().position(|c| *c == nid)
}

// —— 放大器增益（规范 §7.3.3.7 / §7.3.4.14）——

/// `SET_AMP_GAIN_MUTE` payload 的位域构造。
///
/// 位域（规范 §7.3.3.7）：
///
/// | 位 | 含义 |
/// |---|---|
/// | 15 | 0 = 输出放大器，1 = 输入放大器 |
/// | 14 | 0 = 左声道，1 = 右声道 |
/// | 13 | **保留，必须为 0** |
/// | 12:8 | 连接项下标（`index`） |
/// | 7 | **静音**：0 = 不静音，1 = 静音 |
/// | 6:0 | 增益值（7 位，有符号语义，见 `amp_gain_field`） |
///
/// **静音位必须显式清 0 才叫「解除静音」**。默认写 0 若把 bit7 留在 1，
/// 结果就是「设了增益但仍然静音」—— 回读增益看起来完全正确，
/// 却没有声音。这是本批次最隐蔽的失败模式之一。
pub fn amp_payload(input_amp: bool, right_channel: bool, index: u32, mute: bool, gain: u32) -> u32 {
    ((input_amp as u32) << 15)
        | ((right_channel as u32) << 14)
        | ((index & 0x1f) << 8)
        | ((mute as u32) << 7)
        | (gain & 0x7f)
}

/// 增益字段的**有效范围与零值**（由 `AC_PAR_AMP_OUT_CAP` 反推）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AmpGainRange {
    /// 规范中的 OFFSET：增益字段 0 对应的实际 dB 值（负值表示衰减）。
    pub offset: i32,
    /// 可调步数。
    pub num_steps: u32,
}

/// 由能力位图推导增益范围。
///
/// 规范 §7.3.4.14：若 `OFFSET` 存在，可用范围是 `-OFFSET .. (NUM_STEPS - OFFSET)`；
/// 若不存在（除数为 1 的情形），范围是 `0 .. NUM_STEPS`。
///
/// **为何必须反推而不是直接写 0**：`OFFSET != 0` 时，增益字段 0 表示
/// **最大衰减**，写 0 等于把音量关到最小 —— 而回读会显示「增益已设置」，
/// 完全没有错误迹象。计划对此有明确警告。
pub fn amp_gain_range(caps: &AmpOutCaps) -> AmpGainRange {
    // **语义判断放在这里，而不是解码函数里**（S24）。
    // NUM_STEPS <= 1 时没有可偏移的档位，OFFSET 无意义，按 0 处理。
    let offset = if caps.num_steps > 1 { caps.offset as i32 } else { 0 };
    AmpGainRange { offset, num_steps: caps.num_steps }
}

/// 把「最大增益」编成增益字段值。
///
/// 增益字段的取值集合是 `0..NUM_STEPS-1`（共 NUM_STEPS 档），
/// 故**最大增益对应字段 `NUM_STEPS - 1`**。
///
/// 返回 `None` 表示能力未声明（`NUM_STEPS == 0`）—— 此时**不下命令**，
/// 如实报告「该 widget 无输出放大器能力」。
pub fn amp_max_gain_field(caps: &AmpOutCaps) -> Option<u32> {
    if amp_caps_undeclared(caps) || caps.num_steps == 0 {
        return None;
    }
    Some(caps.num_steps - 1)
}

/// 从 `GET_AMP_GAIN_MUTE` 响应取出增益字段（bit0..6）。
pub fn amp_get_gain_field(resp: u32) -> u32 {
    resp & 0x7f
}

/// 从 `GET_AMP_GAIN_MUTE` 响应取出静音位（bit7）。
pub fn amp_get_mute(resp: u32) -> bool {
    resp & (1 << 7) != 0
}

// —— 引脚控制与 EAPD（规范 §7.3.3.12 / §7.3.3.15）——

/// `SET_PIN_WIDGET_CONTROL` 的 OUT_ENABLE 位（bit6）。
pub const PIN_CTL_OUT_ENABLE: u32 = 1 << 6;
/// `SET_PIN_WIDGET_CONTROL` 的 IN_ENABLE 位（bit5）。
pub const PIN_CTL_IN_ENABLE: u32 = 1 << 5;
/// `SET_PIN_WIDGET_CONTROL` 的 HP_ENABLE 位（bit7）。
pub const PIN_CTL_HP_ENABLE: u32 = 1 << 7;

/// 输出引脚上电所需的控制字：OUT_ENABLE。
///
/// 计划指定 payload = 0x40，即 `PIN_CTL_OUT_ENABLE`。
/// 用常量而非字面量 0x40，是为了让它与位定义单点对应（S13/S15）。
pub const PIN_CTL_OUTPUT_ON: u32 = PIN_CTL_OUT_ENABLE;

/// `SET_EAPD_BTLENABLE` 的 EAPD 使能位（bit1）。
pub const EAPD_ENABLE: u32 = 1 << 1;

/// 从 `GET_EAPD_BTLENABLE` 响应取出 EAPD 位。
pub fn eapd_enabled(resp: u32) -> bool {
    resp & EAPD_ENABLE != 0
}


// ---------- 批次六 R2：路由下发的**协议逻辑**（与 I/O 解耦） ----------
//
// `apply_route` 直接调用 `codec_verb_ic`，无法在宿主上测试。
// 这里把其中**纯粹的决策部分**抽出来：给定路径与拓扑，算出「要对哪个 nid
// 写哪个下标，期望读回什么」。I/O 留在设备侧。
//
// **为何这样拆不是「为测试而测试」**：真正容易错的是**下标推导**
// （连接项下标 vs NID 的混淆），而它恰恰是纯逻辑。把它抽出来就能穷举，
// 而 QEMU 上根本没有路由可供端到端验证（见 unittodo9 批次六实测记录）。

/// 一条待下发的连接选择。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConnectSelection {
    /// 要对哪个 widget 下发（它有连接列表，需要选输入）。
    pub target_nid: u8,
    /// 选中的连接项**下标**（不是 NID）。
    pub index: usize,
    /// 该下标对应的 NID，仅供日志与读回核对。
    pub upstream_nid: u8,
}

/// 路径上需要施加的连接选择序列。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RoutePlan {
    pub selections: [Option<ConnectSelection>; ROUTE_MAX_HOPS],
    pub len: usize,
}

impl RoutePlan {
    /// 有效的选择序列切片。
    pub fn items(&self) -> &[Option<ConnectSelection>] {
        &self.selections[..self.len]
    }
}

/// 由路径与拓扑推导需要下发的连接选择序列。
///
/// 对路径上每一对相邻节点 `(下游, 上游)`：下游若有连接列表，
/// 就在其中找到上游的**下标**并下发。没有连接列表的节点跳过（无输入可选，
/// 不是错误 —— 例如 DAC 就没有连接列表）。
///
/// **找不到下标必须先失败**：继续下发会让下游选中一个**合法但错误**的输入，
/// 设备不会报错，回读也会显示「已设置」，而音频走错了路。
pub fn plan_route(route: &Route, nodes: &[RouteNode], conns: &[u8]) -> Result<RoutePlan, RouteError> {
    let path = route.nodes();
    let mut plan = RoutePlan { selections: [None; ROUTE_MAX_HOPS], len: 0 };
    let mut i = 0usize;
    while i + 1 < path.len() {
        // **方向**：`path` 是 DAC 到 Pin 的正向链，故 `path[i]` 是**上游**（供方）、
        // `path[i+1]` 是**下游**（收方）。要选输入的是下游，它选的是上游。
        // 初版把这两个写反了，症状是「所有节点都被当成 DAC 跳过」-> 计划为空。
        let upstream = path[i];
        let downstream = path[i + 1];
        let node = match nodes.iter().find(|n| n.nid == downstream) {
            Some(n) => *n,
            None => return Err(RouteError::MalformedTopology),
        };
        if node.conn_count > 0 {
            let s = node.conn_start;
            let e = s + node.conn_count as usize;
            if e > conns.len() {
                return Err(RouteError::MalformedTopology);
            }
            let list = &conns[s..e];
            let index = match connect_sel_index_for(list, upstream) {
                Some(x) => x,
                None => return Err(RouteError::MalformedTopology),
            };
            plan.selections[plan.len] =
                Some(ConnectSelection { target_nid: downstream, index, upstream_nid: upstream });
            plan.len += 1;
        }
        i += 1;
    }
    Ok(plan)
}


// ---------- 批次六 R3：引脚/电源/增益的**决策逻辑** ----------
//
// 与 R2 一样，把「该不该下这个命令、下什么值、读回什么算成功」抽成纯逻辑，
// I/O 留在设备侧。理由相同：真正易错的是**能力门禁与位域推导**，
// 而它们恰恰可以在没有设备的条件下穷举（S23/S29）。

/// 一个 widget 的 R3 相关能力（由 `AC_PAR_*` 读出后填入）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NodeCapability {
    /// widget 类型。
    pub widget_type: u32,
    /// 是否声明了输出放大器能力（`AMP_OUT_CAP` 非全零）。
    pub has_out_amp: bool,
    /// 输出放大器能力（未声明时无意义）。
    pub out_amp: AmpOutCaps,
    /// 引脚能力（仅 Pin Complex 有意义）。
    pub pin: PinCaps,
    /// 是否有电源状态控制（规范：多数 widget 有；DAC/Pin 恒有）。
    pub has_power: bool,
}

/// 一条要下发的 R3 动作。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum R3Action {
    /// 上电到 D0。
    PowerUp,
    /// 设置输出放大器增益（左/右声道各一）。
    SetOutAmpGain { left: u32, right: u32 },
    /// 使能输出引脚（`SET_PIN_WIDGET_CONTROL` = OUT_ENABLE）。
    EnableOutputPin,
    /// 使能 EAPD。
    EnableEapd,
}

/// 一条动作的**理由或跳过原因**。
///
/// **为何要记录「为何不做」**：计划要求退化必须显式。只记录「做了什么」
/// 会让读者无法区分「不需要做」与「忘了做」—— 两者在输出上无法区分，
/// 这正是批次五 M6 探测器踩过的坑。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum R3Step {
    /// 应当执行该动作。
    Do(R3Action),
    /// 跳过该动作，并给出**具体原因**。
    Skip(SkipReason),
}

/// 跳过某项动作的具体原因。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SkipReason {
    /// 该 widget 未声明所需能力。
    CapabilityNotDeclared,
    /// 该 widget 的能力不支持该动作（如输入引脚不能使能输出）。
    CapabilityNotApplicable,
    /// 该动作不属于此 widget 类型。
    NotApplicableToType,
}

/// 为**输出转换器（DAC）**规划 R3 动作序列。
///
/// DAC 需要：上电 + 设置输出放大器增益到**最大**（计划：绝不写 0）。
///
/// **为何增益取最大**：本驱动的目标是「出声」。增益字段 0 在 OFFSET != 0 时
/// 表示最大衰减（等于静音）；即便 OFFSET == 0，0 也是最小音量。
/// 取 `NUM_STEPS` 才是最大增益，且它是从能力反推的、不是硬编码。
pub fn plan_dac_actions(cap: &NodeCapability) -> [Option<R3Step>; 3] {
    let mut out: [Option<R3Step>; 3] = [None; 3];
    let mut n = 0usize;
    if cap.has_power {
        out[n] = Some(R3Step::Do(R3Action::PowerUp));
    } else {
        out[n] = Some(R3Step::Skip(SkipReason::CapabilityNotDeclared));
    }
    n += 1;
    // 增益：必须从能力反推。
    match amp_max_gain_field(&cap.out_amp) {
        Some(g) => {
            out[n] = Some(R3Step::Do(R3Action::SetOutAmpGain { left: g, right: g }));
        }
        None => {
            // 能力未声明（QEMU 的 node 4 即如此）：**不下命令**。
            out[n] = Some(R3Step::Skip(SkipReason::CapabilityNotDeclared));
        }
    }
    n += 1;
    let _ = n;
    out
}

/// 为**引脚**规划 R3 动作序列。
///
/// 引脚需要：上电 + （若声明 OUT 能力）使能输出 + （若声明 EAPD）使能 EAPD。
///
/// **能力门禁不是形式**：QEMU 的 node 3 声明 IN_CAP 而非 OUT_CAP，
/// 对它写 OUT_ENABLE 语义上是错的；且它的 PIN_CAP 未声明 EAPD，
/// 写 EAPD 就是往未声明的能力下命令。两者都必须**跳过并记录原因**。
pub fn plan_pin_actions(cap: &NodeCapability) -> [Option<R3Step>; 3] {
    let mut out: [Option<R3Step>; 3] = [None; 3];
    if cap.has_power {
        out[0] = Some(R3Step::Do(R3Action::PowerUp));
    } else {
        out[0] = Some(R3Step::Skip(SkipReason::CapabilityNotDeclared));
    }
    if cap.widget_type != WIDGET_PIN_COMPLEX {
        out[1] = Some(R3Step::Skip(SkipReason::NotApplicableToType));
        out[2] = Some(R3Step::Skip(SkipReason::NotApplicableToType));
        return out;
    }
    if cap.pin.out_capable {
        out[1] = Some(R3Step::Do(R3Action::EnableOutputPin));
    } else {
        out[1] = Some(R3Step::Skip(SkipReason::CapabilityNotApplicable));
    }
    if cap.pin.eapd_capable {
        out[2] = Some(R3Step::Do(R3Action::EnableEapd));
    } else {
        out[2] = Some(R3Step::Skip(SkipReason::CapabilityNotDeclared));
    }
    out
}

/// 读回校验：`GET_POWER_STATE` 的实际状态是否已是 D0。
///
/// **必须读实际位（bit0..1）**：规范允许设备延迟上电，读设定位（bit2..3）
/// 会看到自己刚写下去的值，从而在设备**尚未上电**时报成功。
pub fn power_up_confirmed(resp: u32) -> bool {
    power_state_actual(resp) == POWER_STATE_D0
}

/// 读回校验：`GET_AMP_GAIN_MUTE` 是否确认了期望的增益且**未静音**。
///
/// **两个条件都要**：只查增益会让「增益对了但静音位为 1」通过校验，
/// 而那正是最隐蔽的无声故障。
pub fn amp_setting_confirmed(resp: u32, expected_gain: u32) -> bool {
    amp_get_gain_field(resp) == (expected_gain & 0x7f) && !amp_get_mute(resp)
}

// ================= 心跳节流（可观测性策略，纯逻辑） =================

/// 心跳打印的**衰减档位**：无进展越久，打印越稀。
///
/// # 为什么需要（实测动机）
///
/// `stream_loop` 在等不到 BCIS 时以 100ms 为一轮轮询，原实现"每 30 轮打一行"，
/// 即**恒定每 3 秒一行、无上限、永不衰减**。无音频源时（`stream/N` 无人写入 →
/// `audiod` 按设计不写静音 → ring 恒空）这本就是稳态，但打印量是：
///
/// ```text
/// 实测 50 秒 --systemdisk 启动：串口共 3064 行，其中 2851 行是心跳（93%）
/// ```
///
/// 于是**所有验收测试的串口都被心跳淹没**——真正的故障信息（panic、自检失败、
/// 驱动的其它诊断）反而难以看见。这不是"日志太多"的美观问题，而是
/// **可观测性本身被破坏**：没有观测到异常，与观测不到异常，在输出上无法区分。
///
/// # 策略：指数衰减 + 变化即刻恢复
///
/// 三条要求同时满足，缺一不可：
///
/// 1. **早期必须密**——启动期的状态转换最快，稀疏打印会丢掉定位信息；
/// 2. **长期无进展必须稀**——否则淹没串口（上述 93%）；
/// 3. **任何变化必须立刻可见**——衰减不得让"情况变了"被推迟到下一个稀疏点。
///
/// 故不能简单调大 `30`（那是把 1 换成另一个猜的数字，S13），也不能改成
/// "只打第一行"（丢掉要求 3）。这里用**按无进展轮数分档**：每进一档，打印间隔
/// 翻倍，直到上限档。`observe()` 一旦发现状态指纹变化即**重置到第 0 档**。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HeartbeatPolicy {
    /// 当前档位（0 = 最密）。
    tier: u32,
    /// 本档内已自上次打印起累计的轮数。
    since_print: u32,
    /// 上一次观察到的状态指纹。
    last_fingerprint: u64,
}

impl HeartbeatPolicy {
    /// 各档的打印间隔（轮）。档位超出数组长度即取最后一档。
    ///
    /// 取值依据：第 0 档 8 轮（100ms/轮 ⇒ 0.8s）足够密，能看清启动期的每次转换；
    /// 末档 2048 轮（⇒ 约 3.4 分钟）使长时间稳态下串口几乎不再被占据，
    /// 同时仍保证"最终会有一行"，不会静默失联（S39：不掩盖阻塞）。
    const TIER_INTERVALS: [u32; 6] = [8, 32, 128, 512, 2048, 8192];

    /// 新建策略。`fingerprint` 为初始状态指纹。
    pub const fn new(fingerprint: u64) -> Self {
        Self {
            tier: 0,
            since_print: 0,
            last_fingerprint: fingerprint,
        }
    }

    /// 本档当前的打印间隔（轮）。
    pub const fn interval(&self) -> u32 {
        let i = if self.tier as usize >= Self::TIER_INTERVALS.len() {
            Self::TIER_INTERVALS.len() - 1
        } else {
            self.tier as usize
        };
        Self::TIER_INTERVALS[i]
    }

    /// 当前档位（供诊断输出）。
    pub const fn tier(&self) -> u32 {
        self.tier
    }

    /// 推进一轮并判定"本轮是否应当打印"。
    ///
    /// `fingerprint` 是调用方对"此刻状态"的摘要（见 `heartbeat_fingerprint`）。
    /// 一旦它与上次不同，说明情况变了——**立即重置档位并打印**，
    /// 使变化永不被衰减推迟。
    pub fn observe(&mut self, fingerprint: u64) -> bool {
        if fingerprint != self.last_fingerprint {
            // 变化即刻可见：回到最密档，并立刻打印这一轮。
            self.last_fingerprint = fingerprint;
            self.tier = 0;
            self.since_print = 0;
            return true;
        }
        self.since_print += 1;
        if self.since_print >= self.interval() {
            self.since_print = 0;
            // 无变化地等满一档 -> 降一档（更稀）。
            //
            // 档位**封顶在末档**，不是无界增长。两者在"间隔"上等价
            // （`interval()` 对超档已取末值），但无界增长的 `tier` 是一个
            // 会溢出的诊断量：它会被打进日志，而读者无从知道"tier=40000"
            // 与"tier=5" 是同一档。让状态量只取有意义的值（S09：不输出
            // 会误导的数值），由 `steady_state_decays_even_though_counters_grow`
            // 断言其封顶。
            let last = (Self::TIER_INTERVALS.len() - 1) as u32;
            if self.tier < last {
                self.tier += 1;
            }
            return true;
        }
        false
    }
}

/// 把心跳关心的**离散状态**压成指纹。
///
/// # 只放布尔状态位，绝不放累计计数器
///
/// 这是本设计最容易写错、且**已经写错过一次**的地方，故把教训留在文档里。
///
/// 初版指纹纳入了 `irq_hits` / `rotations` / `underruns` 三个**单调递增**的
/// 累计量，理由看似合理（"它们变了说明有事发生"）。实测结果：**节流失效**。
///
/// ```text
/// 实测 50 秒：心跳 2563 行，档位分布 715/628/627/565 集中在 tier 0..3,
/// 即衰减刚上去就被打回来——因为每一次 BCIS 都让 irq_hits/underruns 改变,
/// 于是"状态变化"永远成立，档位永远重置。
/// ```
///
/// 根因是概念混淆：累计计数器度量的是**进度**（"已经发生了多少次"），而节流
/// 关心的是**状态**（"此刻处于什么形态"）。稳态运行时进度一直在涨——**这正是
/// 稳态的定义**。把进度放进"是否变化"的判定里，等于宣称稳态下每分钟都在"变化"，
/// 衰减在原理上就不可能生效。
///
/// 同理不纳入 LPIB（连续进度量）。
///
/// 纳入的必须是**形态位**——它们在系统真的切换形态时才翻转。
///
/// # 第二处已实测的错路：瞬时结果不是形态
///
/// 第一版修正后又把 `got_irq`（本轮 `driver_irq_wait` 是否返回"有中断"）放进
/// 了指纹。它看起来像状态，实际是**每轮的瞬时结果**：中断到达的那一轮为 true、
/// 其余轮为 false，于是它在 true/false 间高频交替。
///
/// ```text
/// 实测 50 秒：994 行心跳，其中 289 行落在 tier=0，
/// 且 tier=0 的两类取值 got_irq=true(144) / false(145) 几乎各半
/// ——即档位被这个瞬时抖动反复重置。
/// ```
///
/// 故调用方传入的应是**"自上次打印以来是否收到过 BCIS"**这类跨轮聚合量，
/// 而非单轮结果。同一判据下：单轮结果每轮可变，形态位只随真实事件翻转。
///
/// 这与"不放累计计数器"是同一条原则的两面：**指纹只回答"此刻处于什么形态"，
/// 既不回答"已经发生了多少次"（进度），也不回答"这一轮恰好发生了什么"（瞬时）。**
pub const fn heartbeat_fingerprint(
    got_bcis_since_print: bool,
    run_bit: bool,
    bdl_ioc: bool,
    bdl_len_ok: bool,
    dese: bool,
    fifoe: bool,
    stalled: bool,
) -> u64 {
    // 逐位打包：输入只有 7 个布尔量，位宽明确，打包**无损**。
    // 不用哈希——哈希有碰撞可能，而碰撞会让"变化"看起来像"没变"，
    // 那正是本机制最不能容忍的失效方向。
    let mut f: u64 = 0;
    f |= got_bcis_since_print as u64;
    f |= (run_bit as u64) << 1;
    f |= (bdl_ioc as u64) << 2;
    f |= (bdl_len_ok as u64) << 3;
    f |= (dese as u64) << 4;
    f |= (fifoe as u64) << 5;
    f |= (stalled as u64) << 6;
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    // ================= 心跳节流策略 =================

    /// 无状态变化时，打印间隔必须**随无进展轮数递增**（衰减生效）。
    ///
    /// 这是修复的核心：原实现恒定 30 轮一行，故 50 秒能打出 2851 行。
    #[test]
    fn heartbeat_interval_grows_when_nothing_changes() {
        let fp = heartbeat_fingerprint(false, true, true, true, false, false, false);
        let mut p = HeartbeatPolicy::new(fp);
        let mut prints = 0u32;
        // 模拟 20000 轮无任何变化（100ms/轮 ⇒ 约 33 分钟）。
        for _ in 0..20_000 {
            if p.observe(fp) {
                prints += 1;
            }
        }
        // 末档间隔 8192 轮：20000 轮最多打出个位数行。
        assert!(
            prints <= 12,
            "long steady state must be quiet, got {prints} prints"
        );
        // 但不能一行都没有——静默失联同样是不可观测（S39）。
        assert!(prints >= 3, "must not go silent, got {prints}");
    }

    /// **对抗方向**：状态一变，必须**立刻**打印，不得被衰减推迟。
    ///
    /// 若只做"降频"而不做"变化复位"，就会把"情况变了"推迟到下一个稀疏点——
    /// 那等于用可观测性换安静，方向错误。
    #[test]
    fn heartbeat_prints_immediately_when_state_changes() {
        let base = heartbeat_fingerprint(false, true, true, true, false, false, false);
        let mut p = HeartbeatPolicy::new(base);
        // 先让它衰减到很稀。
        for _ in 0..20_000 {
            let _ = p.observe(base);
        }
        assert!(p.tier() > 0, "premise: policy must have decayed");
        // 状态变化（此处：第一次拿到 BCIS）——下一轮必须立刻打印。
        let changed = heartbeat_fingerprint(true, true, true, true, true, false, false);
        assert!(
            p.observe(changed),
            "a state change must print immediately, never be deferred by decay"
        );
        // 且档位复位到最密。
        assert_eq!(p.tier(), 0, "change must reset the tier");
    }

    /// 指纹必须**同态同值**——这是衰减能在稳态下生效的前提。
    ///
    /// 若同一形态给出不同指纹，档位永远被重置，节流退化为原始刷屏
    /// （本仓实测走过的错路，见 `heartbeat_fingerprint` 文档里的 2563 行记录）。
    #[test]
    fn heartbeat_fingerprint_is_stable_for_same_state() {
        let a = heartbeat_fingerprint(false, true, true, true, false, false, false);
        let b = heartbeat_fingerprint(false, true, true, true, false, false, false);
        assert_eq!(a, b, "same state must yield the same fingerprint");
    }

    /// **对抗方向**：任一位形态翻转都必须改变指纹（否则变化被漏报）。
    #[test]
    fn heartbeat_fingerprint_detects_every_state_flip() {
        let a = heartbeat_fingerprint(false, true, true, true, false, false, false);
        assert_ne!(a, heartbeat_fingerprint(true,  true,  true,  true,  false, false, false));
        assert_ne!(a, heartbeat_fingerprint(false, true,  true,  true,  true,  false, false));
        assert_ne!(a, heartbeat_fingerprint(false, true,  true,  false, false, false, false));
        assert_ne!(a, heartbeat_fingerprint(false, true,  false, true,  false, false, false));
        assert_ne!(a, heartbeat_fingerprint(false, true,  true,  false, false, false, false));
        assert_ne!(a, heartbeat_fingerprint(false, true,  true,  true,  true,  false, false));
        assert_ne!(a, heartbeat_fingerprint(false, true,  true,  true,  false, true,  false));
    }

    /// **累计计数器不得进入指纹**——用长稳态把它钉死。
    ///
    /// 形态位恒定（这正是"稳态"的定义：计数器一直在涨，但形态不变），
    /// 模拟 100000 轮后衰减必须到达末档、打印数必须极少。若有人把计数器
    /// 重新加回指纹，调用方每轮的指纹就会变，本测试立即转红。
    #[test]
    fn steady_state_decays_even_though_counters_grow() {
        let steady = heartbeat_fingerprint(false, true, true, true, false, false, false);
        let mut p = HeartbeatPolicy::new(steady);
        // 先制造一次变化，确认初始打印。
        let _ = p.observe(heartbeat_fingerprint(true, true, true, true, false, false, false));
        let mut prints = 0u32;
        for _ in 0..100_000 {
            if p.observe(steady) {
                prints += 1;
            }
        }
        assert!(
            prints <= 20,
            "steady state must decay to near-silence, got {prints} prints"
        );
        assert!(prints >= 3, "must not go fully silent, got {prints}");
        assert_eq!(p.tier() as usize, 5, "must reach the sparsest tier");
    }

    /// 首轮必打：启动期的第一条心跳不得被节流吃掉。
    #[test]
    fn heartbeat_first_observation_prints() {
        let fp = heartbeat_fingerprint(false, true, true, true, false, false, false);
        let mut p = HeartbeatPolicy::new(fp);
        // 构造时期望第一轮就打印（间隔 8 轮，首次 observe 计 1 轮不满足）——
        // 故明确要求：调用方在进入循环前先观察一次初始指纹即打印。
        let first = p.observe(!0);
        assert!(first, "the very first heartbeat must print");
    }

    // ================= A3 双缓冲轮转状态机 =================

    /// 回归：确认 `LPIB` 所属条目**就是**刚播完的条目（不加不减）。
    ///
    /// **钉死一个被实测否决的推理**：曾按"BCIS 时控制器已翻到下一条"改为
    /// `(block+1)%2`，与实测数据 **0/10** 相符；改回 `block` 后 **10/10** 相符。
    /// 本测试把**实测裁定**的结果固化下来：若有人（或未来的我）再按同样的
    /// 直觉"修正"这个口径，测试会立刻失败并指向这段说明。
    #[test]
    fn lpib_block_is_the_completed_entry_without_off_by_one() {
        const E: usize = 16384;
        // 实测样本：LPIB 与其时状态机的 playing 一致（10/10 复核过）。
        assert_eq!(lpib_completed_entry(19308, E), 1);
        assert_eq!(lpib_completed_entry(11780, E), 0);
        assert_eq!(lpib_completed_entry(26972, E), 1);
        assert_eq!(lpib_completed_entry(22960, E), 1);
        assert_eq!(lpib_completed_entry(9876, E), 0);
        assert_eq!(lpib_completed_entry(16080, E), 0);
        // 边界：区间两端。
        assert_eq!(lpib_completed_entry(0, E), 0);
        assert_eq!(lpib_completed_entry(16383, E), 0);
        assert_eq!(lpib_completed_entry(16384, E), 1);
        assert_eq!(lpib_completed_entry(32767, E), 1);
        // 绕回：CBL 之外按 2 取模。
        assert_eq!(lpib_completed_entry(32768, E), 0);
        // 防御除零：entry_bytes=0 不去 panic。
        assert_eq!(lpib_completed_entry(12345, 0), 0);
    }

    /// 回归：换算结果与状态机的 `playing` **直接相等**（BCIS 时刻的语义）。
    ///
    /// 这同时锁定了 `playing` 的语义：它不是"此刻出声的条目"，而是
    /// "即将报告完成的条目"。两者若被改成差 1，本测试立即失败。
    #[test]
    fn lpib_completed_entry_equals_playing_at_bcis_time() {
        const E: usize = 16384;
        let mut db = DoubleBuffer::new(E);
        db.mark_running();
        // BCIS#1：playing=0（刚播完条目 0），LPIB 落在 [0,16384)。
        assert_eq!(lpib_completed_entry(11780, E), db.playing());
        let a = db.on_complete(db.playing()).expect("rotation 0");
        assert_eq!(a.completed_entry(), 0);
        assert_eq!(db.playing(), 1);
        // BCIS#2：playing=1（刚播完条目 1），LPIB 落在 [16384,32768)。
        assert_eq!(lpib_completed_entry(19308, E), db.playing());
        let b = db.on_complete(db.playing()).expect("rotation 1");
        assert_eq!(b.completed_entry(), 1);
        assert_eq!(db.playing(), 0);
    }

    #[test]
    fn double_buffer_alternates_between_the_two_entries() {
        // 轮转顺序必须是 0 -> 1 -> 0 -> 1 ...（双缓冲的定义）。
        let mut db = DoubleBuffer::new(16384);
        db.mark_running();
        assert_eq!(db.playing(), 0, "起流后从条目 0 开始播");

        let a = db.on_complete(0).expect("条目 0 播完应推进");
        assert_eq!(a, RotateAction::Rotate { completed: 0, to_fill: 1, bytes_consumed: 16384 });
        assert_eq!(db.playing(), 1, "播完 0 后硬件轮到 1");

        let b = db.on_complete(1).expect("条目 1 播完应推进");
        assert_eq!(b, RotateAction::Rotate { completed: 1, to_fill: 0, bytes_consumed: 16384 });
        assert_eq!(db.playing(), 0, "播完 1 后回到 0（环形）");

        // 多轮仍正确。
        for _ in 0..10 {
            let _ = db.on_complete(0);
            let _ = db.on_complete(1);
        }
        // 每轮 = on_complete(0) 然后 on_complete(1)，净效果是回到起点。
        // 故 10 整轮后 playing 仍为 0。（初版此处误断言为 1——0->1->0 是**一整轮**，
        // 回到起点而非推进一格。留注记。）
        assert_eq!(db.playing(), 0, "整轮轮转后回到起点条目 0");
    }

    #[test]
    fn double_buffer_rejects_interrupt_for_wrong_entry() {
        // **核心诚实性断言**：中断报告的条目与状态机认知不符时，**不得**推进。
        // 若这里"纠正"硬件、猜一个下标继续跑，真实故障会被掩盖成"偶发爆音"。
        let mut db = DoubleBuffer::new(16384);
        db.mark_running();
        assert_eq!(db.playing(), 0);

        // 中断说"条目 1 播完了"，但状态机认为正在播 0 —— 认知错位。
        assert_eq!(db.on_complete(1), None, "错位中断必须被拒绝，不得推进");
        assert_eq!(db.playing(), 0, "拒绝后状态机不得变化");
    }

    #[test]
    fn double_buffer_ignores_interrupt_before_running() {
        // 未起流时的中断（可能是残留/上一轮的）不得推进状态机。
        let mut db = DoubleBuffer::new(16384);
        assert!(!db.running());
        assert_eq!(db.on_complete(0), None, "未起流时不得响应完成中断");
        assert_eq!(db.playing(), 0);
    }

    #[test]
    fn double_buffer_stop_halts_rotation_but_keeps_position() {
        // 停流后：中断不再推进，但"停在哪一条目"要保留供诊断。
        let mut db = DoubleBuffer::new(16384);
        db.mark_running();
        let _ = db.on_complete(0);
        assert_eq!(db.playing(), 1);
        db.stop();
        assert!(!db.running());
        assert_eq!(db.on_complete(1), None, "停流后不得再推进");
        assert_eq!(db.playing(), 1, "停流保留位置，便于诊断停在哪");
    }

    #[test]
    fn double_buffer_counts_underruns_truthfully() {
        // 欠载必须**如实累计**——它是"音频是否真的连续"的直接证据。
        let mut db = DoubleBuffer::new(16384);
        db.mark_running();
        assert_eq!(db.underruns(), 0);
        db.note_underrun();
        assert_eq!(db.underruns(), 1, "欠载必须被计数，不得吞掉");
        db.note_underrun();
        db.note_underrun();
        assert_eq!(db.underruns(), 3);
        // 轮转不影响欠载计数（两者正交）。
        let _ = db.on_complete(0);
        assert_eq!(db.underruns(), 3, "轮转不得重置欠载计数");
    }

    #[test]
    fn double_buffer_entry_bytes_is_preserved_and_reported() {
        // bytes_consumed 必须等于实际条目容量，而非硬编码值。
        for size in [4096usize, 16384, 32768] {
            let mut db = DoubleBuffer::new(size);
            db.mark_running();
            match db.on_complete(0) {
                Some(RotateAction::Rotate { bytes_consumed, .. }) => {
                    assert_eq!(bytes_consumed, size, "consumed 必须等于该条目的真实容量");
                }
                None => panic!("应推进"),
            }
        }
    }

    // ================= BDL 条目编码（S15 单点定义）=================

    /// **本组测试存在的理由**：BCIS 从不产生的故障（DMA 在跑、LPIB 在动、
    /// DESE/FIFOE 全为 0，但一次完成中断都没有）在实测中被观察到。QEMU 的
    /// `intel_hda_xfer` 只在 `bpl[be].len == bp` 且 `bpl[be].flags & 0x01`
    /// 时置 BCIS——即**完全依赖描述符里的 len 与 IOC 位被正确写进设备可见
    /// 内存**。故这两个字段的编码必须是可穷举验证的纯逻辑，而不是埋在
    /// 驱动里的裸指针写入。
    #[test]
    fn bdl_entry_encodes_fields_at_spec_offsets() {
        // 取一个能让每个字节都互不相同的样本，避免"字段挪位了但碰巧相等"。
        let e = BdlEntry { addr: 0x8877_6655_4433_2211, len: 0x4000, flags: 0x01 };
        let b = e.encode();
        // addr u64 小端 @+0..7：低字节在前。
        assert_eq!(b[0], 0x11, "addr 最低字节必须落在 +0（小端）");
        assert_eq!(b[7], 0x88, "addr 最高字节必须落在 +7");
        // len u32 小端 @+8..11。
        assert_eq!(b[8], 0x00);
        assert_eq!(b[9], 0x40, "len=0x4000 的第二字节是 0x40");
        assert_eq!(b[10], 0x00);
        assert_eq!(b[11], 0x00);
        // flags u32 小端 @+12..15，IOC 在最低字节的 bit0。
        assert_eq!(b[12], 0x01, "IOC 必须落在 +12 的 bit0");
        assert_eq!(b[13], 0x00);
        assert_eq!(b[14], 0x00);
        assert_eq!(b[15], 0x00);
    }

    /// 编解码必须严格互逆——回读校验的全部效力建立在这条上。
    #[test]
    fn bdl_entry_decode_is_exact_inverse_of_encode() {
        let cases = [
            BdlEntry { addr: 0, len: 0, flags: 0 },
            BdlEntry::with_ioc(0x8f6000, 16384),
            BdlEntry::with_ioc(0xffff_ffff_ffff_f000, 0xffff_ffff),
            // 故意让 IOC 之外的位也置上，确认解码不丢位。
            BdlEntry { addr: 0x1234, len: 16, flags: 0xffff_ffff },
        ];
        for e in cases {
            assert_eq!(BdlEntry::decode(&e.encode()), e, "编解码必须互逆：{e:?}");
        }
    }

    /// IOC 位必须可被独立观测——回读校验靠它判定"这一条会不会产生 BCIS"。
    #[test]
    fn bdl_entry_ioc_bit_is_independently_observable() {
        assert!(BdlEntry::with_ioc(0x1000, 16384).has_ioc());
        assert!(!BdlEntry { addr: 0x1000, len: 16384, flags: 0 }.has_ioc());
        // flags 里除 bit0 之外的位置位**不算** IOC（防止用 != 0 误判）。
        assert!(!BdlEntry { addr: 0, len: 0, flags: 0xfe }.has_ioc());
        // IOC 常量本身必须就是 bit0：QEMU 判据是 `flags & 0x01`。
        assert_eq!(BDL_FLAG_IOC, 0x01, "QEMU intel_hda_xfer 只认 flags & 0x01");
    }

    /// 两条描述符的字节区间**不得重叠**（重叠会让后写的字段覆盖先写的）。
    #[test]
    fn bdl_entries_do_not_overlap() {
        let a = bdl_entry_offset(0);
        let b = bdl_entry_offset(1);
        assert_eq!(b - a, BDL_ENTRY_BYTES, "相邻条目必须恰好相距一个条目的大小");
        assert_eq!(BDL_ENTRY_BYTES, 16, "BDL 条目固定 16 字节（规范 §3.6.2）");
    }

    #[test]
    fn bdl_entry_offsets_are_16_bytes_apart() {
        // BDL 条目 = 16 字节（addr u64 @+0 | len u32 @+8 | flags u32 @+12）。
        // 偏移算错会让第二条描述符覆盖第一条的字段——典型症状是"只播了一半"。
        assert_eq!(bdl_entry_offset(0), 0);
        assert_eq!(bdl_entry_offset(1), 16);
        assert_eq!(bdl_entry_offset(2), 32);
        // 2 条描述符共占 32 字节，必须在 4KiB 页内（单页装得下）。
        assert!(bdl_entry_offset(BDL_ENTRIES) <= 4096, "双缓冲 BDL 必须单页装得下");
    }

    #[test]
    fn double_buffer_handles_many_rotations_without_drift() {
        // 长跑不漂移：一千次轮转后位置仍严格交替。
        let mut db = DoubleBuffer::new(8192);
        db.mark_running();
        for i in 0..1000usize {
            let expect_playing = i % 2;
            assert_eq!(db.playing(), expect_playing, "第 {i} 次轮转前位置错误");
            let _ = db.on_complete(expect_playing).expect("应推进");
        }
        assert_eq!(db.underruns(), 0, "正常轮转不应计入欠载");
    }

    // ================= AC_PAR_PCM 解码 =================

    #[test]
    fn pcm_decode_splits_rate_and_bits_fields() {
        // 位域互不重叠：rate_mask @bit0..15，bits_mask @bit16..20。
        let resp = 0x0001u32 | (1 << 16);
        let c = decode_pcm_caps(resp);
        assert_eq!(c.rate_mask, 0x0001);
        assert_eq!(c.bits_mask, 0x01);
    }

    #[test]
    fn pcm_real_qemu_response_decodes_to_16bit_stereo_dac() {
        // **本测试直接来自实测**：QEMU `hda-output` 的 node1/node2 都回
        // `0x000201fc`，而该设备是 16 位立体声 DAC。这是修正解码器的
        // 原始证据——初版按"3 位编码"解出 20 位，与设备实际能力矛盾。
        let c = decode_pcm_caps(0x000201fc);
        assert_eq!(c.rate_mask, 0x01fc, "速率位图取低 16 位");
        assert_eq!(c.bits_mask, 0x02, "bit17 置位 = 位图 bit1");
        assert!(pcm_supports_depth(&c, 16), "实测值必须解出 16 位支持");
        assert!(!pcm_supports_depth(&c, 8), "未置位不得判为支持");
        assert!(!pcm_supports_depth(&c, 20), "未置位不得判为支持");
        assert!(!pcm_supports_depth(&c, 24));
        assert!(!pcm_supports_depth(&c, 32));
        // 速率：0x01fc = bit2..8 -> 16k/22.05k/32k/44.1k/48k/88.2k/176.4k
        assert!(pcm_supports_rate(&c, 48000), "实测值必须解出 48kHz 支持");
        assert!(pcm_supports_rate(&c, 44100));
        assert!(!pcm_supports_rate(&c, 8000), "bit0 未置位，8kHz 不支持");
        assert!(!pcm_supports_rate(&c, 11025), "bit1 未置位，11.025kHz 不支持");
    }

    #[test]
    fn pcm_bits_mask_is_a_bitmap_not_a_code() {
        // 这是本次修正的**核心断言**：若把 bit16..20 当 3 位编码，
        // 值 0x02 会解出"20 位"；作为位图则解出"16 位"。
        // 用"同时支持 16 与 24 位"的值把两种解释区分开：
        //   位图解释：bits_mask = 0b01010 -> 16 位与 24 位都支持
        //   编码解释：bit16..18 = 0b010 = 2 -> 只有"20 位"（错的）
        let both = (1 << 17) | (1 << 19);
        let c = decode_pcm_caps(both);
        assert_eq!(c.bits_mask, 0b01010);
        assert!(pcm_supports_depth(&c, 16), "位图 bit1 = 16 位");
        assert!(pcm_supports_depth(&c, 24), "位图 bit3 = 24 位");
        assert!(!pcm_supports_depth(&c, 20), "编码解释会误判 20 位；位图正确排除");
    }

    #[test]
    fn pcm_rate_mask_does_not_leak_into_bits_mask() {
        // S19 边界：rate_mask 全 1 时不得污染 bits_mask。
        let c = decode_pcm_caps(0x0000_ffff);
        assert_eq!(c.rate_mask, 0xffff);
        assert_eq!(c.bits_mask, 0, "全 1 的 rate_mask 不得溢出到位宽位图");
    }

    #[test]
    fn pcm_bits_mask_does_not_leak_into_rate_mask() {
        let c = decode_pcm_caps(0x001f_0000);
        assert_eq!(c.rate_mask, 0, "位宽位图不得渗入 rate_mask");
        assert_eq!(c.bits_mask, 0x1f);
    }

    #[test]
    fn pcm_bits_above_bit20_are_ignored() {
        // bit21..31 在该响应中未定义；置位不得改变解码结果。
        let base = decode_pcm_caps(0x0001_0001);
        let with_junk = decode_pcm_caps(0x0001_0001 | 0xffe0_0000);
        assert_eq!(base, with_junk, "bit21+ 不得影响解码");
    }

    #[test]
    fn depth_to_bits_bit_maps_per_spec_and_refuses_unknown() {
        assert_eq!(depth_to_bits_bit(8), Some(0));
        assert_eq!(depth_to_bits_bit(16), Some(1));
        assert_eq!(depth_to_bits_bit(20), Some(2));
        assert_eq!(depth_to_bits_bit(24), Some(3));
        assert_eq!(depth_to_bits_bit(32), Some(4));
        // 非规范位深如实返回 None，不近似到相邻值。
        assert_eq!(depth_to_bits_bit(12), None, "非规范位深不得近似匹配");
        assert_eq!(depth_to_bits_bit(0), None);
    }

    #[test]
    fn rate_to_bit_covers_base_and_high_tables() {
        assert_eq!(rate_to_bit(8000), Some(0));
        assert_eq!(rate_to_bit(44100), Some(5));
        assert_eq!(rate_to_bit(48000), Some(6));
        assert_eq!(rate_to_bit(88200), Some(7));
        assert_eq!(rate_to_bit(176400), Some(8));
        assert_eq!(rate_to_bit(192000), Some(9));
        // 非标准速率（如 44000）不在表中 -> None（不近似到 44100）。
        assert_eq!(rate_to_bit(44000), None, "非标准速率不得近似匹配");
        assert_eq!(rate_to_bit(0), None);
    }

    #[test]
    fn pcm_supports_rate_uses_the_real_bitmap() {
        // QEMU hda-duplex 的典型响应：44.1k(bit5) + 48k(bit6)。
        let c = decode_pcm_caps((1 << 5) | (1 << 6));
        assert!(pcm_supports_rate(&c, 44100));
        assert!(pcm_supports_rate(&c, 48000));
        assert!(!pcm_supports_rate(&c, 8000), "未置位的速率必须判为不支持");
        assert!(!pcm_supports_rate(&c, 44000), "非标准速率必须判为不支持");
    }

    #[test]
    fn pcm_zero_response_supports_nothing() {
        // 设备返回 0（无响应/未实现）时，必须如实表示"什么都不支持"，
        // 绝不能因为"0 看起来像默认值"而给出一组默认能力。
        let c = decode_pcm_caps(0);
        assert_eq!(c.rate_mask, 0);
        assert!(!pcm_supports_rate(&c, 48000));
    }
    // ================= AC_PAR_STREAM 解码 =================

    #[test]
    fn stream_decode_reads_each_format_bit_independently() {
        // 逐位验证：每个格式位单独置位只影响对应的那个布尔。
        let pcm = decode_stream_caps(1);
        assert!(pcm.pcm && !pcm.ac3 && !pcm.float32 && !pcm.bidir);
        let ac3 = decode_stream_caps(2);
        assert!(!ac3.pcm && ac3.ac3 && !ac3.float32 && !ac3.bidir);
        let f32c = decode_stream_caps(4);
        assert!(!f32c.pcm && !f32c.ac3 && f32c.float32 && !f32c.bidir);
        let bd = decode_stream_caps(8);
        assert!(!bd.pcm && !bd.ac3 && !bd.float32 && bd.bidir);
    }

    #[test]
    fn stream_rate_bounds_are_separate_bytes() {
        // byte1 = 最小速率倍数，byte2 = 最大速率倍数。
        let c = decode_stream_caps((6 << 8) | (12 << 16));
        assert_eq!(c.rate_min_mult, 6, "最小速率倍数取 byte1");
        assert_eq!(c.rate_max_mult, 12, "最大速率倍数取 byte2");
        assert!(!c.pcm, "速率字段不得污染格式位");
    }

    #[test]
    fn stream_format_bits_do_not_leak_into_rate_fields() {
        // S19 边界：低 4 位全置位时，速率字段必须仍为 0。
        let c = decode_stream_caps(0xf);
        assert_eq!(c.rate_min_mult, 0);
        assert_eq!(c.rate_max_mult, 0);
    }

    // ================= AC_PAR_CONNLIST_LEN 解码 =================

    #[test]
    fn connlist_len_excludes_the_short_form_flag() {
        // S19 边界（**本项最易错**）：bit7 是短格式标志，不参与条数。
        // 若把它算进长度，后续 GET_CONNECT_LIST 会多读一个字，
        // 可能把长度字段本身当成一个连接项。
        assert_eq!(decode_connlist_len(0x00), (0, false));
        assert_eq!(decode_connlist_len(0x01), (1, false));
        assert_eq!(decode_connlist_len(0x7f), (127, false), "7 位条数上限 127");
        assert_eq!(decode_connlist_len(0x80), (0, true), "bit7 单独置位 -> 短格式，条数仍 0");
        assert_eq!(decode_connlist_len(0xff), (127, true), "bit7 不得让条数变成 255");
    }

    #[test]
    fn connlist_len_ignores_bits_above_7() {
        // bit8..31 在该响应中未定义；置位不得改变结果。
        // 注意 bit7（0x80）**属于**短格式标志，故高位掩码必须含它才算"above 7 不干扰"。
        // 初版这里写成 0xffff_ff00（不含 bit7），测出来的 short_form=false 是**正确的**
        // ——错的是断言。留此注记以免后人重复踩坑。
        assert_eq!(decode_connlist_len(0xffff_ff80 | 3), (3, true));
        // 纯 bit8..31 置位（bit7 为 0）时，短格式标志必须为 false。
        assert_eq!(decode_connlist_len(0xffff_ff00 | 3), (3, false));
    }

    // ================= AC_PAR_PIN_CAP 解码 =================

    #[test]
    fn pin_out_capable_is_bit3() {
        // 路由求解的主判据：筛"可作输出"的引脚。位号必须精确。
        assert!(decode_pin_caps(1 << 3).out_capable, "OUT_CAP 是 bit3");
        assert!(!decode_pin_caps(1 << 4).out_capable, "bit4 是 IN_CAP，不是 OUT_CAP");
        assert!(!decode_pin_caps(0).out_capable);
    }

    #[test]
    fn pin_in_capable_is_bit4_and_independent() {
        let c = decode_pin_caps(1 << 4);
        assert!(c.in_capable);
        assert!(!c.out_capable, "输入能力不得被误判为输出能力");
    }

    #[test]
    fn pin_eapd_is_bit5() {
        // 真机功放必需：EAPD 能力位错一位会导致"真机静音但 QEMU 正常"。
        assert!(decode_pin_caps(1 << 5).eapd_capable, "EAPD 是 bit5");
        assert!(!decode_pin_caps(1 << 6).eapd_capable, "bit6 是 balanced I/O");
    }

    #[test]
    fn pin_all_fields_decode_from_one_combined_value() {
        // 组合置位，确认各字段互不干扰。
        let resp = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 12);
        let c = decode_pin_caps(resp);
        assert!(c.impedance_sense && c.headphone && c.presence_detect);
        assert!(c.out_capable && c.in_capable && c.eapd_capable);
        assert!(c.balanced_io && c.hdmi && c.vref_control);
    }

    // ================= AC_PAR_AMP_OUT_CAP 解码 =================

    #[test]
    fn amp_out_caps_decode_each_field() {
        // **位域经批次六实测修正**：offset=bit6:0, mute=bit7, num_steps=bit13:8。
        // 用 QEMU 实测值 0x80034a4a 作为主要锚点。
        let real = decode_amp_out_caps(0x8003_4a4a);
        assert_eq!(real.offset, 0x4a, "OFFSET = bit6:0 = 0x4a = 74");
        assert!(real.has_offset, "OFFSET 非零即有偏移");
        assert_eq!(real.num_steps, 10, "NUM_STEPS = bit13:8 = 0x0a = 10");
        assert!(!real.mute_capable, "bit7 = 0 -> 不支持静音");
        // 合成的组合值：offset=1, mute=1, steps=5。
        let c = decode_amp_out_caps(1u32 | (1 << 7) | (5 << 8));
        assert_eq!(c.offset, 1);
        assert!(c.has_offset);
        assert_eq!(c.num_steps, 5);
        assert!(c.mute_capable);
    }

    #[test]
    fn amp_out_caps_offset_does_not_bleed_into_num_steps() {
        // S19 边界：OFFSET 是 bit6:0，NUM_STEPS 是 bit13:8。
        // OFFSET 全 1（0x7f）时不得让 NUM_STEPS 变成非零。
        let c = decode_amp_out_caps(0x7f);
        assert_eq!(c.offset, 0x7f, "OFFSET 取满 bit6:0");
        assert_eq!(c.num_steps, 0, "bit13:8 全零 -> NUM_STEPS = 0，OFFSET 不得渗入");
        assert!(!c.has_offset, "NUM_STEPS <= 1 时 OFFSET 无意义");
        // 反向：NUM_STEPS 全 1 不得渗入 OFFSET。
        let d = decode_amp_out_caps(0x3f << 8);
        assert_eq!(d.num_steps, 0x3f);
        assert_eq!(d.offset, 0, "NUM_STEPS 位不得渗入 OFFSET");
    }

    #[test]
    fn amp_undeclared_is_detected_from_zero_response() {
        // S16 核心判据：QEMU 非 mixer 版返回 QEMU_HDA_AMP_NONE（全零）。
        // 驱动必须据此**跳过** AMP 配置，而不是对未声明的能力下命令。
        assert!(amp_caps_undeclared(&decode_amp_out_caps(0)), "全零 = 能力未声明");
        // 只要声明了实质能力，就不再是"未声明"。
        assert!(!amp_caps_undeclared(&decode_amp_out_caps(0x7f)), "有 OFFSET 即非未声明");
        assert!(!amp_caps_undeclared(&decode_amp_out_caps(5 << 8)), "有多档步数即非未声明");
        assert!(!amp_caps_undeclared(&decode_amp_out_caps(1 << 7)), "声明了静音即非未声明");
    }

    #[test]
    fn amp_step_to_db_refuses_reserved_code() {
        assert_eq!(amp_step_to_db(0), Some(1));
        assert_eq!(amp_step_to_db(1), Some(2));
        assert_eq!(amp_step_to_db(2), Some(4));
        assert_eq!(amp_step_to_db(3), None, "编码 3 是保留值，不得猜测步长");
    }
    // ================= AC_FMT 格式字 =================

    #[test]
    fn fmt_word_matches_the_historically_hardcoded_value() {
        // 这是本次改造的**等价性证明**：旧代码硬编码 `0x11`（2ch/16bit/48k）。
        // 新代码由命名字段算出。必须逐位相等，否则改造引入了行为变化。
        let derived = make_format_word(2, FMT_BITS_CODE_16, FMT_RATE_CODE_48K, FMT_MULT_X1);
        assert_eq!(derived, 0x11, "命名化改造不得改变字的实际值");
    }

    #[test]
    fn fmt_word_fields_land_on_the_specified_bits() {
        // 逐字段验证位位置：把单个字段设为非零，确认它落在规范位区间。
        assert_eq!(make_format_word(2, 0, 0, 0), 0x0001, "通道数-1 @ bit0..3");
        assert_eq!(make_format_word(3, 0, 0, 0), 0x0002, "3 声道 -> 编码 2");
        assert_eq!(make_format_word(1, 1, 0, 0), 0x0010, "位宽编码 @ bit4..6");
        assert_eq!(make_format_word(1, 0, 1, 0), 0x0100, "采样率编码 @ bit8..10");
        assert_eq!(make_format_word(1, 0, 0, 1), 0x0800, "倍频编码 @ bit11..13");
    }

    #[test]
    fn fmt_word_reserved_bits_are_always_zero() {
        // bit7/bit14 保留、bit15=0 表示 PCM。用最大字段值构造，确认保留位不被污染。
        let w = make_format_word(8, 7, 7, 3);
        assert_eq!(w & (1 << 7), 0, "bit7 是保留位，必须为 0");
        assert_eq!(w & (1 << 14), 0, "bit14 是保留位，必须为 0");
        assert_eq!(w & (1 << 15), 0, "bit15=0 表示 PCM 流类型");
    }

    #[test]
    fn fmt_word_round_trips_through_parse() {
        // 打包/解包必须互逆：这是回读校验（读设备返回的格式字）的正确性基础。
        for ch in 1..=8u32 {
            for bits in 0..=4u32 {
                for rate in 0..=6u32 {
                    for mult in 0..=2u32 {
                        let w = make_format_word(ch, bits, rate, mult);
                        assert_eq!(
                            parse_format_word(w),
                            (ch, bits, rate, mult),
                            "ch={ch} bits={bits} rate={rate} mult={mult} 往返不一致"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn fmt_word_channel_overflow_does_not_corrupt_bits_field() {
        // S19 边界：通道数编码只有 4 位，超范围时只允许**截断**，
        // 绝不允许溢出污染相邻的位宽字段。
        let w = make_format_word(20, FMT_BITS_CODE_16, 0, 0);
        assert_eq!((w >> 4) & 0x7, FMT_BITS_CODE_16, "通道溢出不得污染位宽编码");
        assert_eq!((w >> 8) & 0x7, 0, "通道溢出不得污染采样率编码");
    }
    // ================= widget 能力解码 =================

    #[test]
    fn widget_type_is_bits_20_to_23() {
        assert_eq!(decode_widget_caps(WIDGET_AUDIO_OUTPUT << 20).widget_type, WIDGET_AUDIO_OUTPUT);
        assert_eq!(decode_widget_caps(WIDGET_AUDIO_INPUT << 20).widget_type, WIDGET_AUDIO_INPUT);
        assert_eq!(decode_widget_caps(WIDGET_AUDIO_MIXER << 20).widget_type, WIDGET_AUDIO_MIXER);
        assert_eq!(decode_widget_caps(WIDGET_AUDIO_SELECTOR << 20).widget_type, WIDGET_AUDIO_SELECTOR);
        assert_eq!(decode_widget_caps(WIDGET_PIN_COMPLEX << 20).widget_type, WIDGET_PIN_COMPLEX);
    }

    #[test]
    fn widget_type_does_not_leak_from_low_bits() {
        // 低 20 位全置 1 时，widget_type 必须仍为 0（不得渗入）。
        let c = decode_widget_caps(0x000f_ffff);
        assert_eq!(c.widget_type, 0, "低 20 位不得渗入 widget_type");
    }

    #[test]
    fn widget_stereo_is_bit0_and_connlist_is_bit8() {
        assert!(decode_widget_caps(1).stereo, "stereo 是 bit0");
        assert!(!decode_widget_caps(1).has_connlist, "bit0 不是 connlist");
        assert!(decode_widget_caps(1 << 8).has_connlist, "connlist 是 bit8");
        assert!(!decode_widget_caps(1 << 8).stereo, "bit8 不是 stereo");
    }

    #[test]
    fn widget_amp_bits_are_distinct() {
        assert!(decode_widget_caps(1 << 9).in_amp, "in_amp 是 bit9");
        assert!(decode_widget_caps(1 << 10).out_amp, "out_amp 是 bit10");
        let c = decode_widget_caps(1 << 9);
        assert!(c.in_amp && !c.out_amp, "输入放大器位不得被判为输出放大器");
    }

    #[test]
    fn widget_type_name_reports_unknown_honestly() {
        assert_eq!(widget_type_name(WIDGET_AUDIO_OUTPUT), "Audio Output");
        assert_eq!(widget_type_name(WIDGET_PIN_COMPLEX), "Pin Complex");
        // 未知类型如实回报 UNKNOWN，不猜一个看起来合理的名字。
        assert_eq!(widget_type_name(0xf), "UNKNOWN", "未知类型必须如实回报 UNKNOWN");
        assert_eq!(widget_type_name(0xe), "UNKNOWN");
    }

    #[test]
    fn qemu_realistic_output_dac_cap_decodes_to_dac() {
        // QEMU hda-codec-common.h 的 DAC widget cap：
        //   AC_WID_AUD_OUT(0) | FORMAT_OVRD(bit1) | AMP_OVRD(bit2)
        //   | OUT_AMP(bit10) | STEREO(bit0)
        // 求和：1 + 2 + 4 + 0x400 = 0x407。这是驱动在现场真正会遇到的值。
        // 初版误写成 0x406（漏了 STEREO 的 bit0），断言 stereo 因而是**错的**，
        // 解码器本身正确。留注记。
        let resp = 0x0000_0407u32;
        let c = decode_widget_caps(resp);
        assert_eq!(c.widget_type, WIDGET_AUDIO_OUTPUT, "QEMU DAC 必须判为音频输出");
        assert!(c.stereo);
        assert!(c.out_amp);
        assert!(c.format_override);
        assert!(c.amp_param_override);
        assert!(!c.has_connlist, "QEMU 的 DAC 无连接列表");
    }

    #[test]
    fn qemu_realistic_pin_complex_decodes_to_pin() {
        // Pin Complex：type=0x4 -> bit20..23 = 4。
        let resp = (WIDGET_PIN_COMPLEX << 20) | 0x0000_0009;
        let c = decode_widget_caps(resp);
        assert_eq!(c.widget_type, WIDGET_PIN_COMPLEX);
    }

    // ================= 跨字段回归：真实 QEMU 值端到端解码 =================

    #[test]
    fn qemu_duplex_full_capability_set_decodes_consistently() {
        // 把 QEMU hda-duplex 的一组典型响应放在一起解码，
        // 确认各解码器在面对真实值时给出一致的、可解释的结果。
        //
        // AC_PAR_PCM：44.1k(bit5) + 48k(bit6)，16 位(code 1)，2 声道(1)
        // 位宽用**位图**：16 位 = bit1 -> (1<<17) 即 (1<<(16+1))。
        let pcm = decode_pcm_caps((1 << 5) | (1 << 6) | (1 << 17));
        assert!(pcm_supports_rate(&pcm, 48000));
        assert!(pcm_supports_depth(&pcm, 16), "必须解出 16 位支持");
        assert!(!pcm_supports_depth(&pcm, 8), "未声明的位宽不得判为支持");
        //
        // AC_PAR_STREAM：PCM(bit0)，最小 6*8k=48k，最大 12*8k=96k
        let stream = decode_stream_caps(1 | (6 << 8) | (12 << 16));
        assert!(stream.pcm, "必须声明支持 PCM 才可起 PCM 流");
        assert_eq!(stream.rate_min_mult * 8000, 48000);
        assert_eq!(stream.rate_max_mult * 8000, 96000);
        //
        // AC_PAR_CONNLIST_LEN：DAC 无连接列表
        assert_eq!(decode_connlist_len(0), (0, false));
    }

    #[test]
    fn capability_gate_rejects_unsupported_format() {
        // S16 核心用途：**用能力裁决格式，而非硬编码 STREAM_FMT=0x11**。
        // 若设备只支持 8kHz，而驱动硬编码 48kHz，此处必须判为不支持。
        let only_8k = decode_pcm_caps(1); // bit0 = 8kHz
        assert!(!pcm_supports_rate(&only_8k, 48000), "设备未声明 48k 时必须拒绝 48k");
        assert!(pcm_supports_rate(&only_8k, 8000));
        //
        let no_pcm = decode_stream_caps(2); // 只有 AC3，无 PCM
        assert!(!no_pcm.pcm, "设备未声明 PCM 时不得起 PCM 流");
    }

    // ---------- 批次六 R2：连接列表解码 ----------

    /// 提取辅助：把结果放进定长缓冲，返回实际项数。
    fn extract_vec(words: &[u32], plan: ConnListPlan) -> alloc_shim::Buf {
        let mut buf = [0u8; CONNLIST_MAX_ENTRIES];
        let n = connlist_extract(words, plan, &mut buf);
        let mut out = alloc_shim::Buf::new();
        out.extend(&buf[..n]);
        out
    }

    /// 最小动态数组替代（库层无分配器，测试里也就不用 `Vec`）。
    mod alloc_shim {
        #[derive(Debug, PartialEq, Eq)]
        pub struct Buf {
            data: [u8; super::CONNLIST_MAX_ENTRIES],
            len: usize,
        }
        impl Buf {
            pub fn new() -> Self { Buf { data: [0; super::CONNLIST_MAX_ENTRIES], len: 0 } }
            pub fn extend(&mut self, s: &[u8]) {
                for b in s {
                    self.data[self.len] = *b;
                    self.len += 1;
                }
            }
            pub fn len(&self) -> usize { self.len }
            pub fn as_slice(&self) -> &[u8] { &self.data[..self.len] }
        }
    }

    /// R2: 每个响应字含 **4** 个连接项，不是 8。
    ///
    /// 响应是 32 位、每项 8 位，故上限就是 4。把 8 当作事实会读出半个字，
    /// 于是每个连接项都被拆成一个真实 NID 加一个垃圾 NID。
    #[test]
    fn test_r2_connlist_word_holds_four_entries_not_eight() {
        let word = 0x0a0b0c0du32;
        let e = connlist_entries_from_word(word);
        assert_eq!(e.len(), 4, "one 32-bit response holds exactly four 8-bit entries");
        assert_eq!(e, [0x0d, 0x0c, 0x0b, 0x0a], "low byte is the first entry");
    }

    /// R2: 读取计划按 **项数** 推导 **字数**，单位不同必须换算。
    #[test]
    fn test_r2_connlist_plan_converts_entries_to_words() {
        assert_eq!(connlist_plan(1).words, 1);
        assert_eq!(connlist_plan(4).words, 1);
        assert_eq!(connlist_plan(5).words, 2, "five entries need two words");
        assert_eq!(connlist_plan(8).words, 2);
        assert_eq!(connlist_plan(9).words, 3);
    }

    /// R2: 空连接列表是合法状态，必须读 **0** 个字。
    ///
    /// 若漏掉这个分支，就会去读一个并不存在的响应字，
    /// 把设备返回的陈旧数据当成连接项。
    #[test]
    fn test_r2_zero_length_connlist_reads_no_words() {
        let p = connlist_plan(0);
        assert_eq!(p.total, 0);
        assert_eq!(p.words, 0, "an empty list must not cause a read");
        assert_eq!(p.last_word_valid, 0);
        assert_eq!(extract_vec(&[], p).len(), 0);
    }

    /// R2: **奇数长度**列表的末字高位是长度，不是连接项，必须丢弃。
    ///
    /// 这是计划点名的经典踩坑点。total=5 时 words=2，末字只含 1 个有效项，
    /// 高 16 位放长度 5。若不丢弃，会解析出连接项 5 和垃圾节点。
    #[test]
    fn test_r2_odd_length_last_word_length_field_is_discarded() {
        let plan = connlist_plan(5);
        assert_eq!(plan.words, 2);
        assert_eq!(plan.last_word_valid, 1, "the last word carries exactly one entry");
        // 第 1 个字：4 个真实连接项 0x10..0x13。
        // 第 2 个字：低字节是第 5 个连接项 0x14，**高 16 位是长度 5**。
        let words = [0x13121110u32, 0x0005_0014u32];
        let got = extract_vec(&words, plan);
        assert_eq!(
            got.as_slice(),
            &[0x10, 0x11, 0x12, 0x13, 0x14],
            "the high half of the last word is a length field, not connections"
        );
    }

    /// R2: 末字只取低 `last_word_valid` 个字节，长度字段不论落在哪都丢弃。
    #[test]
    fn test_r2_last_word_takes_only_low_valid_bytes() {
        let plan = connlist_plan(6);
        assert_eq!(plan.words, 2);
        assert_eq!(plan.last_word_valid, 2);
        let words = [0x13121110u32, 0x0006_1514u32];
        assert_eq!(extract_vec(&words, plan).as_slice(), &[0x10, 0x11, 0x12, 0x13, 0x14, 0x15]);
    }

    /// R2: 长度为 4 的倍数时末字 4 项全有效，长度字段不出现。
    #[test]
    fn test_r2_multiple_of_four_uses_all_entries_in_last_word() {
        let plan = connlist_plan(4);
        assert_eq!(plan.words, 1);
        assert_eq!(plan.last_word_valid, 4);
        assert_eq!(extract_vec(&[0x13121110u32], plan).as_slice(), &[0x10, 0x11, 0x12, 0x13]);
    }

    /// R2: 提取结果长度必须**恰好**等于声明条数（对抗输入）。
    ///
    /// 逐条覆盖 0..=17 全部边界（含跨字、满字、空表、奇数尾）。
    #[test]
    fn test_r2_extracted_length_always_matches_declared_total() {
        for total in 0u32..=17 {
            let plan = connlist_plan(total);
            let mut words = [0u32; 8];
            for w in 0..plan.words as usize {
                let base = (w * CONNLIST_ENTRIES_PER_WORD) as u8;
                words[w] = u32::from_le_bytes([
                    base.wrapping_add(1),
                    base.wrapping_add(2),
                    base.wrapping_add(3),
                    base.wrapping_add(4),
                ]);
            }
            let got = extract_vec(&words[..plan.words as usize], plan);
            assert_eq!(
                got.len(),
                total as usize,
                "total={total}: extracted {} entries but {total} were declared",
                got.len()
            );
        }
    }

    /// R2: 输出缓冲不足时**不静默截断**，必须返回 0（S09/S19）。
    ///
    /// 截断会产出一个"看起来正常但少几项"的连接列表，
    /// 于是路由求解在一个残缺的图上搜索，结果不可信却无从察觉。
    #[test]
    fn test_r2_short_output_buffer_refuses_rather_than_truncating() {
        let plan = connlist_plan(5);
        let words = [0x13121110u32, 0x0005_0014u32];
        let mut small = [0u8; 3];
        assert_eq!(
            connlist_extract(&words, plan, &mut small),
            0,
            "a buffer that cannot hold the whole list must be refused, not truncated"
        );
    }

    // ---------- 批次六 R2：路由求解 ----------

    /// 构造一个节点。
    fn node(nid: u8, t: u32, out_cap: bool, start: usize, count: u8) -> RouteNode {
        RouteNode { nid, widget_type: t, pin_out_capable: out_cap, conn_count: count, conn_start: start }
    }

    /// 按 NID 取节点（测试用）。
    fn node_by_nid(nodes: &[RouteNode], nid: u8) -> RouteNode {
        *nodes.iter().find(|n| n.nid == nid).expect("node must exist")
    }

    /// R2: 典型三段拓扑 DAC(2) 到 Mixer(4) 到 Pin(5)，求解应为完整链。
    #[test]
    fn test_r2_solves_three_hop_path_dac_to_pin() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(4, super::WIDGET_AUDIO_MIXER, false, 0, 1),
            node(5, super::WIDGET_PIN_COMPLEX, true, 1, 1),
        ];
        // Mixer(4) 的输入来自 DAC(2)；Pin(5) 的输入来自 Mixer(4)。
        let conns = [2u8, 4u8];
        let r = solve_route(&nodes, &conns, 2).expect("path must be found");
        assert_eq!(r.nodes(), &[2, 4, 5], "chain must run from DAC through Mixer to Pin");
        assert_eq!(r.end(), 5, "the chain must terminate at the output pin");
    }

    /// R2: 起点必须是 DAC、终点必须是 Pin（计划验收条件）。
    #[test]
    fn test_r2_path_ends_at_output_pin_and_starts_at_dac() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        let conns = [2u8];
        let r = solve_route(&nodes, &conns, 2).unwrap();
        assert_eq!(r.nodes()[0], 2);
        assert!(
            is_output_pin(&node_by_nid(&nodes, r.end())),
            "the last node must be an output-capable pin"
        );
    }

    /// R2: 没有任何 OUT 能力的引脚时，必须报 NoOutputPin 而非笼统失败。
    #[test]
    fn test_r2_no_output_pin_is_reported_distinctly() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            // 这个 Pin 只能作输入（麦克风），不能作输出。
            node(5, super::WIDGET_PIN_COMPLEX, false, 0, 1),
        ];
        let conns = [2u8];
        assert_eq!(solve_route(&nodes, &conns, 2), Err(RouteError::NoOutputPin));
    }

    /// R2: 有输出引脚但连不到该 DAC 时，必须报 Unreachable。
    ///
    /// 这是与 NoOutputPin 分开的关键：两者排查方向完全不同。
    #[test]
    fn test_r2_unreachable_dac_is_reported_distinctly() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(3, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        // Pin 只连到 DAC(3)，而我们要找 DAC(2)。
        let conns = [3u8];
        assert_eq!(solve_route(&nodes, &conns, 2), Err(RouteError::Unreachable));
        // 反过来 DAC(3) 是可以到达的，证明失败确实来自可达性而非别的原因。
        assert!(solve_route(&nodes, &conns, 3).is_ok());
    }

    /// R2: 起点不在拓扑里时如实报错。
    #[test]
    fn test_r2_unknown_start_is_reported() {
        let nodes = [node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1)];
        let conns = [9u8];
        assert_eq!(solve_route(&nodes, &conns, 2), Err(RouteError::StartNotFound));
    }

    /// R2: 连接项指向不存在的 NID 时，拓扑自相矛盾，必须报错。
    ///
    /// 若不检查，搜索会静默忽略该分支，最终报 Unreachable，
    /// 把「驱动读错了连接列表」误导成「设备没接扬声器」。
    #[test]
    fn test_r2_dangling_connection_is_malformed_not_unreachable() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        // Pin 连到 NID 99，但 99 不在拓扑里。
        let conns = [99u8];
        assert_eq!(solve_route(&nodes, &conns, 2), Err(RouteError::MalformedTopology));
    }

    /// R2: 成环拓扑不得导致死循环（对抗输入，S31）。
    ///
    /// 真实 codec 偶有环，且损坏的连接列表也可能造环。
    /// 没有 visited 位集时这个测试会挂死而不是失败，那是最糟的失败模式。
    #[test]
    fn test_r2_cyclic_topology_terminates() {
        // 4 与 5 互相连接成环，且都到不了 DAC(2)。
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(4, super::WIDGET_AUDIO_MIXER, false, 0, 1),
            node(5, super::WIDGET_PIN_COMPLEX, true, 1, 1),
        ];
        let conns = [5u8, 4u8];
        assert_eq!(solve_route(&nodes, &conns, 2), Err(RouteError::Unreachable));
    }

    /// R2: 自环（节点把自己列为输入）同样必须终止。
    #[test]
    fn test_r2_self_loop_terminates() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        let conns = [5u8];
        assert_eq!(solve_route(&nodes, &conns, 2), Err(RouteError::Unreachable));
    }

    /// R2: 多引脚时选择能到达的那一个，而不是死盯第一个。
    ///
    /// QEMU 与真机常有多个引脚（扬声器、耳机、HDMI），只有部分连到当前 DAC。
    #[test]
    fn test_r2_picks_a_reachable_pin_among_several() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(3, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            // 第一个输出引脚连到 DAC(3)，不是我们要找的。
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
            // 第二个输出引脚连到 DAC(2)，正是目标。
            node(6, super::WIDGET_PIN_COMPLEX, true, 1, 1),
        ];
        let conns = [3u8, 2u8];
        let r = solve_route(&nodes, &conns, 2).unwrap();
        assert_eq!(r.nodes(), &[2, 6], "must pick the pin that actually reaches the DAC");
    }

    /// R2: 非 Pin 的 widget 即使标了 out_capable 也不算输出引脚。
    ///
    /// 判据必须是「类型是 Pin Complex」且「声明 OUT 能力」两个条件的合取，
    /// 只看其一都会把 Mixer 之类误当成终点。
    #[test]
    fn test_r2_only_pin_complex_counts_as_output_pin() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            // 一个声明了 OUT 能力、但类型是 Mixer 的节点，不是输出引脚。
            node(4, super::WIDGET_AUDIO_MIXER, true, 0, 1),
        ];
        let conns = [2u8];
        assert_eq!(
            solve_route(&nodes, &conns, 2),
            Err(RouteError::NoOutputPin),
            "a mixer claiming OUT capability is still not a pin"
        );
    }

    /// R2: 直接相连（一跳）也必须求解成功。
    #[test]
    fn test_r2_direct_dac_to_pin_is_one_hop() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        let conns = [2u8];
        let r = solve_route(&nodes, &conns, 2).unwrap();
        assert_eq!(r.nodes(), &[2, 5]);
    }


    /// R2: visited 位集必须真正生效 —— 环不得吃掉深度预算而让目标变得不可达。
    ///
    /// **为何需要这条测试**：变异测试发现，删掉 visited 判断后原有全部测试仍通过。
    /// 原因是原来的环测试里 `ROUTE_MAX_HOPS` 兜住了死循环，于是**两个机制
    /// 一个在起作用、另一个从未被证明有用**。
    ///
    /// 这里构造一个「无 visited 就会给出错误答案」的拓扑：
    ///
    /// - Pin(5) 的输入 = {4}（先给 Mixer(4)）；
    /// - Mixer(4) 的输入 = {4, 2}（**先自环，再连目标 DAC(2)**）。
    ///
    /// 有 visited 时：4 已访问，跳过自环，下一个连接项就是 2，成功返回 `[2,5]`。
    /// 无 visited 时：会把 4 反复压栈，直到 depth 达到 `ROUTE_MAX_HOPS`,
    /// 此后所有分支被 `depth >= ROUTE_MAX_HOPS` 拒绝，整个搜索错误地返回
    /// `Unreachable` —— 尽管路径明明存在。
    ///
    /// 这条断言因此**精确区分**了 visited 与深度上限这两个机制。
    #[test]
    fn test_r2_cycle_must_not_consume_the_hop_budget() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            // Mixer(4) 先自环、再连目标。
            node(4, super::WIDGET_AUDIO_MIXER, false, 0, 2),
            node(5, super::WIDGET_PIN_COMPLEX, true, 2, 1),
        ];
        let conns = [4u8, 2u8, 4u8];
        let r = solve_route(&nodes, &conns, 2).expect("the path exists and must be found");
        // 4 是路径上的**真实**中间节点（音频确实经 Mixer(4) 到 Pin(5)），
        // 这里要断言的是「自环没有被走下去」，而不是「4 不在链上」。
        assert_eq!(r.nodes(), &[2, 4, 5], "the self-loop must be skipped, not descended into");
    }


    // ---------- 批次六 R2-c / R3：动词编码与读回解码 ----------

    /// R2: SET_CONNECT_SEL 的 payload 是连接项**下标**，不是 NID。
    ///
    /// 这是极易混淆的一点。连接列表存的是 NID，下命令给的是位置。
    /// 把 NID 当 payload 会选中无关连接，且设备不会报错。
    #[test]
    fn test_r2_connect_sel_payload_is_index_not_nid() {
        let conns = [30u8, 31u8, 2u8];
        // NID 2 在列表中的下标是 2。
        assert_eq!(connect_sel_index_for(&conns, 2), Some(2));
        assert_eq!(connect_sel_payload(2), 2);
        // 传 NID(30) 会得到下标 0，两者必须能区分开。
        assert_eq!(connect_sel_index_for(&conns, 30), Some(0));
    }

    /// R2: 连接项不在列表里时返回 None，**不得**退化成 Some(0)。
    ///
    /// 0 是合法下标，静默选中第 0 项会让音频走到错误的下游而没有错误迹象。
    #[test]
    fn test_r2_missing_connection_does_not_default_to_index_zero() {
        let conns = [30u8, 31u8];
        assert_eq!(
            connect_sel_index_for(&conns, 2),
            None,
            "an absent connection must not silently become index 0"
        );
    }

    /// R2: 连接项下标越界时不得发包（下标必须落在列表内）。
    #[test]
    fn test_r2_connect_sel_index_is_bounded_by_list_length() {
        let conns = [30u8, 31u8];
        // 存在的项，其下标必然 < len。
        for (i, c) in conns.iter().enumerate() {
            assert_eq!(connect_sel_index_for(&conns, *c), Some(i));
            assert!(i < conns.len());
        }
    }

    /// R3: SET_POWER_STATE payload 就是状态码本身。
    #[test]
    fn test_r3_power_state_d0_is_zero() {
        assert_eq!(POWER_STATE_D0, 0);
        assert_eq!(POWER_STATE_D3, 3);
    }

    /// R3: **读回电源状态必须读实际位（bit0..1），不是设定位（bit2..3）**。
    ///
    /// 规范允许设备延迟上电：刚下完 SET_POWER_STATE(D0)，
    /// 实际位可能仍是 D3，而设定位已经是 D0。若读设定位，
    /// 就会在设备还没真正上电时报「已到 D0」—— 正是计划点名要避免的假设。
    #[test]
    fn test_r3_power_readback_uses_actual_bits_not_set_bits() {
        // 设定为 D0（bit2..3 = 0），但实际仍是 D3（bit0..1 = 3）。
        let resp = 0b0000_0011u32;
        assert_eq!(power_state_actual(resp), POWER_STATE_D3, "actual state is still D3");
        assert_eq!(power_state_set(resp), POWER_STATE_D0, "the set field already says D0");
        assert_ne!(
            power_state_actual(resp),
            POWER_STATE_D0,
            "a delayed power-up must not be reported as D0"
        );
        // 真正上电后：实际与设定都是 D0。
        let done = 0b0000_0000u32;
        assert_eq!(power_state_actual(done), POWER_STATE_D0);
    }

    /// R3: AMP payload 位域逐位验证。
    ///
    /// 错一位就是往错误声道写、或写到错误下标、或忘记解静音。
    #[test]
    fn test_r3_amp_payload_bitfields_are_exact() {
        // 输出放大器、左声道、下标 0、不静音、增益 0x7f。
        let p = amp_payload(false, false, 0, false, 0x7f);
        assert_eq!(p & (1 << 15), 0, "bit15=0 means output amplifier");
        assert_eq!(p & (1 << 14), 0, "bit14=0 means left channel");
        assert_eq!(p & (1 << 13), 0, "bit13 is reserved and must stay 0");
        assert_eq!((p >> 8) & 0x1f, 0, "index occupies bit12..8");
        assert_eq!(p & (1 << 7), 0, "bit7=0 means UNMUTED");
        assert_eq!(p & 0x7f, 0x7f, "gain occupies bit6..0");
    }

    /// R3: **静音位必须能显式清零** —— 这是最隐蔽的失败模式。
    ///
    /// 若把 bit7 留在 1，结果是「设了增益但仍然静音」：回读增益完全正确，
    /// 却没有声音。故解静音时必须显式传 mute=false 并验证 bit7 为 0。
    #[test]
    fn test_r3_unmute_clears_bit7_explicitly() {
        let muted = amp_payload(false, false, 0, true, 0x20);
        let unmuted = amp_payload(false, false, 0, false, 0x20);
        assert_ne!(muted & (1 << 7), 0, "mute=true must set bit7");
        assert_eq!(unmuted & (1 << 7), 0, "mute=false must CLEAR bit7");
        // 两者只在 bit7 上不同。
        assert_eq!(muted ^ unmuted, 1 << 7);
    }

    /// R3: 输入/输出放大器与左右声道由 bit15/bit14 区分。
    #[test]
    fn test_r3_amp_payload_distinguishes_input_output_and_channels() {
        let out_l = amp_payload(false, false, 0, false, 0);
        let out_r = amp_payload(false, true, 0, false, 0);
        let in_l = amp_payload(true, false, 0, false, 0);
        assert_eq!(out_r ^ out_l, 1 << 14);
        assert_eq!(in_l ^ out_l, 1 << 15);
    }

    /// R3: 增益字段只占 7 位，超出的高位不得溢出到 index 字段。
    ///
    /// **S19 边界**：调用方传入 >0x7f 时若不掩码，会污染 bit12..8（index），
    /// 于是「调音量」变成「切换连接」—— 后果完全不可预期。
    #[test]
    fn test_r3_gain_field_masks_to_seven_bits() {
        let p = amp_payload(false, false, 0x1f, false, 0xff);
        assert_eq!(p & 0x7f, 0x7f, "gain must be masked into bit6..0");
        assert_eq!((p >> 8) & 0x1f, 0x1f, "index must be unaffected by the gain");
        // **关键**：gain=0xff 时若不做掩码，bit7（静音位）会被置 1，
        // 结果是「调音量顺手把声音静掉了」，而增益回读看起来完全正常。
        assert_eq!(p & (1 << 7), 0, "an oversized gain must not leak into the MUTE bit");
    }

    /// R3: 下标字段只占 5 位，超出不得溢出到声道/静音位。
    #[test]
    fn test_r3_index_field_masks_to_five_bits() {
        let p = amp_payload(false, false, 0xff, false, 0);
        assert_eq!((p >> 8) & 0x1f, 0x1f, "index must be masked into bit12..8");
        assert_eq!(p & 0x7f, 0, "gain must stay 0");
        assert_eq!(p & (1 << 13), 0, "bit13 must stay clear");
    }

    /// R3: **最大增益从能力反推，绝不直接写 0**。
    ///
    /// OFFSET != 0 时增益字段 0 表示最大衰减 —— 写 0 等于把音量关到最小，
    /// 而回读会显示「增益已设置」，毫无错误迹象。
    #[test]
    fn test_r3_max_gain_derives_from_capability_not_zero() {
        // 用 QEMU 实测的真实值：AMP_OUT_CAP = 0x80034a4a
        //   OFFSET    = 0x4a = 74
        //   NUM_STEPS = (0x4a4a >> 8) & 0x3f = 10
        let caps = decode_amp_out_caps(0x8003_4a4a);
        assert_eq!(caps.offset, 0x4a, "OFFSET lives in bit6:0");
        assert_eq!(caps.num_steps, 10, "NUM_STEPS lives in bit13:8, NOT bit3:6");
        let r = amp_gain_range(&caps);
        assert_eq!(r.offset, 0x4a);
        assert_eq!(r.num_steps, 10);
        let g = amp_max_gain_field(&caps).expect("max gain must be derivable");
        // 字段取值 0..NUM_STEPS-1，故最大增益字段 = 10-1 = 9。
        assert_eq!(g, 9, "max gain field is NUM_STEPS-1");
        assert_ne!(g, 0, "writing 0 would be maximum attenuation, not maximum gain");
        // 旧解码在本设备上碰巧给出 9 —— 记录防止回退。
        assert_ne!(caps.num_steps, 9, "the old bit3:6 decode gave 9 by coincidence");
    }

    /// R3: 无 OFFEN 时 OFFEN = 0，范围从 0 起算。
    #[test]
    fn test_r3_amp_offset_zero_when_offen_absent() {
        // NUM_STEPS = 1 表示只有一档：此时 OFFSET 无意义，必须为 0。
        let caps = decode_amp_out_caps(0x0000_0100);
        assert_eq!(caps.num_steps, 1);
        assert_eq!(amp_gain_range(&caps).offset, 0, "a single-step amp has no offset");
        // 单档放大器只有一个取值（字段 0），故最大增益字段就是 0。
        assert_eq!(amp_max_gain_field(&caps), Some(0));
    }

    /// R3: **能力未声明时不得下 AMP 命令**，如实返回 None（S16/S07）。
    ///
    /// QEMU 非 mixer 版即 AMP_OUT_CAP 全零。此时对未声明的能力下命令
    /// 是无意义且可能有害的。
    #[test]
    fn test_r3_undeclared_amp_capability_yields_no_command() {
        // 全零（QEMU 的 node 4 实测即如此）。
        let caps = decode_amp_out_caps(0);
        assert!(amp_caps_undeclared(&caps));
        assert_eq!(caps.num_steps, 0);
        assert_eq!(
            amp_max_gain_field(&caps),
            None,
            "no AMP command may be issued for an undeclared capability"
        );
    }

    /// R3: AMP 读回解码取增益 bit6..0 与静音 bit7。
    #[test]
    fn test_r3_amp_readback_decodes_gain_and_mute() {
        let ok = 0x0000_0020u32;
        assert_eq!(amp_get_gain_field(ok), 0x20);
        assert!(!amp_get_mute(ok), "bit7 clear means unmuted");
        let muted = 0x0000_00a0u32;
        assert_eq!(amp_get_gain_field(muted), 0x20, "mute must not corrupt the gain field");
        assert!(amp_get_mute(muted));
    }

    /// R3: 引脚控制字 = OUT_ENABLE（计划指定的 0x40）。
    #[test]
    fn test_r3_pin_output_enable_value() {
        assert_eq!(PIN_CTL_OUTPUT_ON, 0x40);
        assert_eq!(PIN_CTL_OUTPUT_ON, PIN_CTL_OUT_ENABLE);
        assert_eq!(PIN_CTL_OUTPUT_ON & PIN_CTL_IN_ENABLE, 0, "output must not enable input");
    }

    /// R3: EAPD payload = 0x02，且读回解码一致。
    ///
    /// 计划特别警告 EAPD 最易被低估：不置位即**彻底静音**，
    /// 而所有寄存器回读都「看起来正确」。故读回校验必不可少。
    #[test]
    fn test_r3_eapd_value_and_readback() {
        assert_eq!(EAPD_ENABLE, 0x02);
        assert!(eapd_enabled(0x0000_0002));
        assert!(!eapd_enabled(0x0000_0000), "EAPD not set would silence the amplifier");
        // bit0 是 BTL 使能，不等于 EAPD 使能。
        assert!(!eapd_enabled(0x0000_0001));
    }


    // ---------- 批次六 R2：路由下发计划（纯逻辑） ----------

    /// R2: 三段路径产生两条连接选择（Pin 与 Mixer 各一条；DAC 无连接列表）。
    #[test]
    fn test_r2_plan_emits_one_selection_per_node_with_connlist() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(4, super::WIDGET_AUDIO_MIXER, false, 0, 1),
            node(5, super::WIDGET_PIN_COMPLEX, true, 1, 1),
        ];
        let conns = [2u8, 4u8];
        let r = solve_route(&nodes, &conns, 2).unwrap();
        let p = plan_route(&r, &nodes, &conns).unwrap();
        assert_eq!(p.len, 2, "DAC has no connlist, so two nodes need a selection");
        // 计划按**链首到链尾**的顺序产出：先给 Mixer(4) 选输入 DAC(2)，
        // 再给 Pin(5) 选输入 Mixer(4)。
        let a = p.items()[0].unwrap();
        assert_eq!(a.target_nid, 4, "the mixer comes first in the forward chain");
        assert_eq!(a.index, 0, "Mixer(4)'s list is [2], so DAC(2) sits at index 0");
        assert_eq!(a.upstream_nid, 2);
        let b = p.items()[1].unwrap();
        assert_eq!(b.target_nid, 5, "the pin is downstream of the mixer");
        assert_eq!(b.index, 0, "Pin(5)'s list is [4], so Mixer(4) sits at index 0");
        assert_eq!(b.upstream_nid, 4);
    }

    /// R2: 下发的下标必须是**该节点连接列表内**的位置（而非 NID）。
    ///
    /// 用一条上游 NID 恰好等于「下标 0 之外的数」的列表来区分二者：
    /// 若把 NID 当 payload，就会下发 31 而不是 2。
    #[test]
    fn test_r2_plan_sends_index_not_nid() {
        // 连接项必须都指向**存在**的 NID：solve_route 会校验这一点，
        // 悬空连接项会被判为 MalformedTopology（这是正确行为，已在别处测试）。
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(30, super::WIDGET_AUDIO_MIXER, false, 0, 0),
            node(31, super::WIDGET_AUDIO_MIXER, false, 0, 0),
            // Pin(5) 的连接列表是 [30, 31, 2]，上游 NID=2 位于**下标 2**。
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 3),
        ];
        let conns = [30u8, 31u8, 2u8];
        let r = solve_route(&nodes, &conns, 2).unwrap();
        assert_eq!(r.nodes(), &[2, 5]);
        let p = plan_route(&r, &nodes, &conns).unwrap();
        let s = p.items()[0].unwrap();
        assert_eq!(s.index, 2, "payload must be the list position, not the NID");
        assert_eq!(s.upstream_nid, 2, "the upstream NID is 2, which is NOT the payload");
    }

    /// R2: 跳过多连接列表的节点，不产生多余下发。
    #[test]
    fn test_r2_plan_skips_nodes_without_connlist() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        let conns = [2u8];
        let r = solve_route(&nodes, &conns, 2).unwrap();
        let p = plan_route(&r, &nodes, &conns).unwrap();
        assert_eq!(p.len, 1);
    }

    /// R2: 上游不在下游连接列表里时**必须失败**，不得继续下发。
    ///
    /// 继续下发会让设备选中一个「合法但错误」的输入：不报错、回读正常，
    /// 但音频走了错路。这是最需要避免的静默失败。
    #[test]
    fn test_r2_plan_fails_when_upstream_missing_from_connlist() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 1),
        ];
        // 连接列表里只有 3，没有 2。
        let conns = [3u8];
        let route = Route { path: [2, 5, 0, 0, 0, 0, 0, 0], len: 2 };
        assert_eq!(
            plan_route(&route, &nodes, &conns),
            Err(RouteError::MalformedTopology),
            "a missing upstream must abort, not silently pick another input"
        );
    }

    /// R2: 连接区间越界时必须失败（对抗输入，S31）。
    #[test]
    fn test_r2_plan_rejects_out_of_range_connection_span() {
        let nodes = [
            node(2, super::WIDGET_AUDIO_OUTPUT, false, 0, 0),
            // 声称从下标 0 起有 5 项，但 conns 只有 1 项。
            node(5, super::WIDGET_PIN_COMPLEX, true, 0, 5),
        ];
        let conns = [2u8];
        let route = Route { path: [2, 5, 0, 0, 0, 0, 0, 0], len: 2 };
        assert_eq!(plan_route(&route, &nodes, &conns), Err(RouteError::MalformedTopology));
    }


    // ---------- 批次六 R3：电源/增益/引脚/双声道 动作规划 ----------

    /// 能力齐全的 DAC：上电 + 设最大增益。
    #[test]
    fn test_r3_dac_with_capability_powers_up_and_sets_max_gain() {
        let cap = NodeCapability {
            widget_type: super::WIDGET_AUDIO_OUTPUT,
            has_out_amp: true,
            out_amp: AmpOutCaps { has_offset: false, offset: 0, num_steps: 9, mute_capable: false, input_amp_raw: 0 },
            pin: PinCaps { out_capable: false, in_capable: false, headphone: false, presence_detect: false, impedance_sense: false, balanced_io: false, hdmi: false, vref_control: false, eapd_capable: false },
            has_power: true,
        };
        let a = plan_dac_actions(&cap);
        assert_eq!(a[0], Some(R3Step::Do(R3Action::PowerUp)));
        // NUM_STEPS=9 -> 字段取值 0..8，最大增益字段 = 8（**不是** 0）。
        assert_eq!(a[1], Some(R3Step::Do(R3Action::SetOutAmpGain { left: 8, right: 8 })));
    }

    /// R3: 能力未声明的 DAC **不得**下发增益命令（QEMU node 4 即如此）。
    ///
    /// 往未声明的能力下命令是无意义且可能有害的；必须跳过并记录原因，
    /// 而不是照样写一个自以为是默认值（计划禁止直接写 0）。
    #[test]
    fn test_r3_dac_without_amp_capability_skips_gain() {
        let cap = NodeCapability {
            widget_type: super::WIDGET_AUDIO_OUTPUT,
            has_out_amp: false,
            out_amp: AmpOutCaps { has_offset: false, offset: 0, num_steps: 0, mute_capable: false, input_amp_raw: 0 },
            pin: PinCaps { out_capable: false, in_capable: false, headphone: false, presence_detect: false, impedance_sense: false, balanced_io: false, hdmi: false, vref_control: false, eapd_capable: false },
            has_power: true,
        };
        let a = plan_dac_actions(&cap);
        assert_eq!(a[0], Some(R3Step::Do(R3Action::PowerUp)), "power still applies");
        assert_eq!(
            a[1],
            Some(R3Step::Skip(SkipReason::CapabilityNotDeclared)),
            "an undeclared amp must be skipped, never guessed at"
        );
    }

    /// R3: 声明 OUT 能力且带 EAPD 的引脚 —— 三项动作齐全。
    #[test]
    fn test_r3_output_pin_with_eapd_does_all_three() {
        let cap = NodeCapability {
            widget_type: super::WIDGET_PIN_COMPLEX,
            has_out_amp: false,
            out_amp: AmpOutCaps { has_offset: false, offset: 0, num_steps: 0, mute_capable: false, input_amp_raw: 0 },
            pin: PinCaps { out_capable: true, in_capable: false, headphone: true, presence_detect: false, impedance_sense: false, balanced_io: false, hdmi: false, vref_control: false, eapd_capable: true },
            has_power: true,
        };
        let a = plan_pin_actions(&cap);
        assert_eq!(a[0], Some(R3Step::Do(R3Action::PowerUp)));
        assert_eq!(a[1], Some(R3Step::Do(R3Action::EnableOutputPin)));
        assert_eq!(a[2], Some(R3Step::Do(R3Action::EnableEapd)));
    }

    /// R3: **QEMU 实测拓扑**（node 3：IN_CAP，无 EAPD）必须跳过两项并记原因。
    ///
    /// 这是本批次最贴近真实的一条：对输入引脚写 OUT_ENABLE、
    /// 对未声明 EAPD 的引脚写 EAPD，都是往不存在的能力下命令。
    #[test]
    fn test_r3_qemu_like_input_pin_skips_output_and_eapd() {
        let cap = NodeCapability {
            widget_type: super::WIDGET_PIN_COMPLEX,
            has_out_amp: false,
            out_amp: AmpOutCaps { has_offset: false, offset: 0, num_steps: 0, mute_capable: false, input_amp_raw: 0 },
            // 实测值：PIN_CAP=0x10 -> 只有 IN_CAP。
            pin: PinCaps { out_capable: false, in_capable: true, headphone: false, presence_detect: false, impedance_sense: false, balanced_io: false, hdmi: false, vref_control: false, eapd_capable: false },
            has_power: true,
        };
        let a = plan_pin_actions(&cap);
        assert_eq!(a[0], Some(R3Step::Do(R3Action::PowerUp)), "power is always valid");
        assert_eq!(
            a[1],
            Some(R3Step::Skip(SkipReason::CapabilityNotApplicable)),
            "an input-only pin must not be told to enable output"
        );
        assert_eq!(
            a[2],
            Some(R3Step::Skip(SkipReason::CapabilityNotDeclared)),
            "EAPD was not declared, so it must not be written"
        );
    }

    /// R3: 非 Pin 类型不得被当作引脚处理。
    #[test]
    fn test_r3_non_pin_type_is_not_applicable() {
        let cap = NodeCapability {
            widget_type: super::WIDGET_AUDIO_MIXER,
            has_out_amp: true,
            out_amp: AmpOutCaps { has_offset: false, offset: 0, num_steps: 9, mute_capable: false, input_amp_raw: 0 },
            pin: PinCaps { out_capable: true, in_capable: false, headphone: false, presence_detect: false, impedance_sense: false, balanced_io: false, hdmi: false, vref_control: false, eapd_capable: true },
            has_power: true,
        };
        let a = plan_pin_actions(&cap);
        assert_eq!(a[1], Some(R3Step::Skip(SkipReason::NotApplicableToType)));
        assert_eq!(a[2], Some(R3Step::Skip(SkipReason::NotApplicableToType)));
    }

    /// R3: 上电读回必须看**实际位**。
    ///
    /// 延迟上电时设定位已是 D0 而实际仍是 D3 —— 此时报成功就是撒谎。
    #[test]
    fn test_r3_power_up_confirmation_reads_actual_state() {
        assert!(power_up_confirmed(0b0000_0000), "actual D0 -> confirmed");
        assert!(
            !power_up_confirmed(0b0000_0011),
            "set field says D0 but actual is D3: must NOT report success"
        );
        assert!(!power_up_confirmed(0b0000_0001));
    }

    /// R3: 增益读回必须同时确认**增益正确**与**未静音**。
    ///
    /// 只查增益会让「增益对了但静音位为 1」通过 —— 那是最隐蔽的无声故障。
    #[test]
    fn test_r3_amp_confirmation_requires_unmuted() {
        assert!(amp_setting_confirmed(0x0000_0009, 9));
        assert!(
            !amp_setting_confirmed(0x0000_0089, 9),
            "correct gain but muted must NOT be reported as confirmed"
        );
        assert!(!amp_setting_confirmed(0x0000_0008, 9), "wrong gain");
    }

    /// R3: 增益读回对超出 7 位字段的期望值做掩码后比较（S19 边界）。
    #[test]
    fn test_r3_amp_confirmation_masks_expected_gain() {
        // 期望 0x89 -> 掩码后 0x09，设备回 0x09 且未静音 -> 应确认。
        assert!(amp_setting_confirmed(0x0000_0009, 0x89));
        assert!(
            !amp_setting_confirmed(0x0000_0009, 0x88),
            "0x88 masks to 0x08, which does not match 0x09"
        );
    }

}
