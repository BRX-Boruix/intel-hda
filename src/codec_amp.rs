//! 批次六 R3：引脚/电源/增益的**设备侧**执行（上电、解静音、EAPD）。
//!
//! **为何独立成文件**（计划的代码组织要求）：与 `codec_route.rs` 同理，
//! 把「决策」（纯逻辑，在 `intel_hda::lib`）与「下发/读回」（此处）分开。
//!
//! **本批次最重要的一条纪律**：每个 `SET` 都紧跟一个 `GET` 读回。
//! 没有读回的 `SET` 只是「我以为我设了」—— 而 codec 对越界或不支持的
//! payload 常常**静默忽略**，不读回就无从发现。

use libsys::*;

use crate::HdaMmio;
use crate::codec_verb_ic;
use crate::logf;

use intel_hda::{
    AC_VERB_GET_AMP_GAIN_MUTE, AC_VERB_GET_EAPD_BTLENABLE, AC_VERB_GET_PIN_WIDGET_CONTROL,
    AC_VERB_GET_POWER_STATE,
    AC_VERB_SET_AMP_GAIN_MUTE, AC_VERB_SET_EAPD_BTLENABLE, AC_VERB_SET_PIN_WIDGET_CONTROL,
    AC_VERB_SET_POWER_STATE, EAPD_ENABLE, PIN_CTL_OUTPUT_ON, POWER_STATE_D0,
    R3Action, R3Step, SkipReason, amp_payload, amp_setting_confirmed, eapd_enabled,
    power_up_confirmed,
};

/// 一次 R3 动作的执行结果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepOutcome {
    /// 已下发**且读回确认一致**。
    Confirmed,
    /// 按能力门禁跳过，附带原因。
    Skipped(SkipReason),
    /// 下发或读回失败 —— **必须如实报错**，不得计入成功。
    Failed,
    /// 下发了但读回与期望不符。
    NotConfirmed,
}

/// 执行一条 R3 动作，并在其后读回确认。
///
/// 返回的 outcome 直接进日志，使「做了什么、跳过了什么、为什么」可追溯。
pub fn run_step(mmio: &HdaMmio, cad: u32, nid: u32, step: R3Step) -> StepOutcome {
    let action = match step {
        R3Step::Skip(r) => {
            return StepOutcome::Skipped(r);
        }
        R3Step::Do(a) => a,
    };
    match action {
        R3Action::PowerUp => {
            // 规范允许设备**延迟**上电，故不能只读一次就下结论。
            // 重试若干次并读**实际位**；重试上限是防止设备永不响应导致挂死。
            if codec_verb_ic(mmio, cad, nid, AC_VERB_SET_POWER_STATE, POWER_STATE_D0).is_err() {
                return StepOutcome::Failed;
            }
            let mut tries = 0u32;
            while tries < 16 {
                let back = match codec_verb_ic(mmio, cad, nid, AC_VERB_GET_POWER_STATE, 0) {
                    Ok(v) => v,
                    Err(_) => return StepOutcome::Failed,
                };
                if power_up_confirmed(back) {
                    return StepOutcome::Confirmed;
                }
                tries += 1;
            }
            StepOutcome::NotConfirmed
        }
        R3Action::SetOutAmpGain { left, right } => {
            // 左右声道分别下发：payload 的 bit14 区分声道。
            // 下标固定为 0（输出放大器只有一个「输入」概念，此处指第一个）。
            for (is_right, gain) in [(false, left), (true, right)] {
                let payload = amp_payload(false, is_right, 0, false, gain);
                if codec_verb_ic(mmio, cad, nid, AC_VERB_SET_AMP_GAIN_MUTE, payload).is_err() {
                    return StepOutcome::Failed;
                }
                // 读回必须带上与 SET 相同的声道/index 字段，否则读到的是别的寄存器。
                let q = amp_payload(false, is_right, 0, false, 0);
                let back = match codec_verb_ic(mmio, cad, nid, AC_VERB_GET_AMP_GAIN_MUTE, q) {
                    Ok(v) => v,
                    Err(_) => return StepOutcome::Failed,
                };
                if !amp_setting_confirmed(back, gain) {
                    logf(format_args!(
                        "[intel-hda] R3 amp nid {nid} ch {} not confirmed: back=0x{back:08x} want_gain={gain}",
                        if is_right { "R" } else { "L" }
                    ));
                    return StepOutcome::NotConfirmed;
                }
            }
            StepOutcome::Confirmed
        }
        R3Action::EnableOutputPin => {
            if codec_verb_ic(mmio, cad, nid, AC_VERB_SET_PIN_WIDGET_CONTROL, PIN_CTL_OUTPUT_ON)
                .is_err()
            {
                return StepOutcome::Failed;
            }
            // `GET_PIN_WIDGET_CONTROL` 不在本批次库常量内；用同一 verb 空间的读回。
            // 读回失败即视为未确认（不假定设备接受）。
            match codec_verb_ic(mmio, cad, nid, AC_VERB_GET_PIN_WIDGET_CONTROL, 0) {
                Ok(back) => {
                    if back & PIN_CTL_OUTPUT_ON == PIN_CTL_OUTPUT_ON {
                        StepOutcome::Confirmed
                    } else {
                        logf(format_args!(
                            "[intel-hda] R3 pin ctl nid {nid} not confirmed: back=0x{back:08x}"
                        ));
                        StepOutcome::NotConfirmed
                    }
                }
                Err(_) => StepOutcome::Failed,
            }
        }
        R3Action::EnableEapd => {
            if codec_verb_ic(mmio, cad, nid, AC_VERB_SET_EAPD_BTLENABLE, EAPD_ENABLE).is_err() {
                return StepOutcome::Failed;
            }
            match codec_verb_ic(mmio, cad, nid, AC_VERB_GET_EAPD_BTLENABLE, 0) {
                Ok(back) => {
                    if eapd_enabled(back) {
                        StepOutcome::Confirmed
                    } else {
                        // EAPD 未置位会导致**彻底静音**，而其余寄存器看起来全对。
                        logf(format_args!(
                            "[intel-hda] R3 EAPD nid {nid} NOT set (back=0x{back:08x}): this silences the amplifier"
                        ));
                        StepOutcome::NotConfirmed
                    }
                }
                Err(_) => StepOutcome::Failed,
            }
        }
    }
}

/// 执行一串动作，返回 (确认数, 跳过数, 失败数)。
pub fn run_steps(
    mmio: &HdaMmio,
    cad: u32,
    nid: u32,
    steps: &[Option<R3Step>],
    label: &str,
) -> (usize, usize, usize) {
    let (mut ok, mut skipped, mut bad) = (0usize, 0usize, 0usize);
    for s in steps.iter().flatten() {
        match run_step(mmio, cad, nid, *s) {
            StepOutcome::Confirmed => {
                ok += 1;
                logf(format_args!("[intel-hda] R3 {label} nid {nid}: {:?} OK (read-back verified)", s));
            }
            StepOutcome::Skipped(r) => {
                skipped += 1;
                logf(format_args!("[intel-hda] R3 {label} nid {nid}: {:?} SKIPPED ({r:?})", s));
            }
            StepOutcome::NotConfirmed => {
                bad += 1;
                logf(format_args!("[intel-hda] R3 {label} nid {nid}: {:?} NOT CONFIRMED", s));
            }
            StepOutcome::Failed => {
                bad += 1;
                logf(format_args!("[intel-hda] R3 {label} nid {nid}: {:?} FAILED (verb error)", s));
            }
        }
    }
    (ok, skipped, bad)
}
