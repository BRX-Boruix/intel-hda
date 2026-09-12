//! 批次六 R2：路由求解的**设备侧**（读拓扑 + 下发连接选择）。
//!
//! **为何独立成文件**（计划的代码组织要求）：`main.rs` 已经很长且承载控制器
//! 启动流程。把路由的读/写分离出来，使「求解」（纯逻辑，在 `intel_hda::lib`）
//! 与「读设备、写设备」（此处）层次分明，符合 S24 单组件专注。
//!
//! **本文件只做两件事**：
//!   1. 读 codec 拓扑（widget 类型、PIN_CAP、连接列表）填入 `RouteNode` 数组；
//!   2. 把求解结果落到硬件：逐级 `SET_CONNECT_SEL`，并用 `GET_CONNECT_SEL` 读回。
//!
//! 判据诚实：读不到就报错，不猜；读回不一致就报错，不假装成功。

use alloc::vec::Vec;
use libsys::*;

use crate::HdaMmio;
use crate::codec_verb_ic;
use crate::logf;

use intel_hda::{
    AC_VERB_GET_CONNECT_SEL, AC_VERB_SET_CONNECT_SEL, CONNLIST_ENTRIES_PER_WORD,
    CONNLIST_MAX_ENTRIES, ConnListPlan, Route, RouteError, RouteNode,
    WIDGET_PIN_COMPLEX, connect_sel_index_for, connect_sel_payload, connlist_extract,
    connlist_plan, decode_connlist_len, decode_pin_caps, decode_widget_caps,
    is_output_pin, solve_route,
};
// 参数读取 verb 与 AC_PAR_* 常量定义在 main.rs（控制器侧），故经 crate 引用。
use crate::{
    AC_PAR_AUDIO_WIDGET_CAP, AC_PAR_CONNLIST_LEN, AC_PAR_PIN_CAP,
    AC_VERB_GET_CONNECT_LIST, AC_VERB_PARAMETERS,
};

/// 读一条连接列表（按字读，每次 4 项）。
///
/// **每次只取 4 项**：响应 32 位、每项 8 位。把 4 当成 8 会读出假 NID。
/// 末字的有效项数由 `ConnListPlan` 决定，多余位（含长度字段）由
/// `connlist_extract` 丢弃 —— 两处陷阱都在库层做过穷举测试，此处只负责 I/O。
pub fn read_connlist(mmio: &HdaMmio, cad: u32, nid: u32, total: u32) -> Result<Vec<u8>, RouteError> {
    let plan: ConnListPlan = connlist_plan(total);
    if plan.words == 0 {
        return Ok(Vec::new());
    }
    let mut words: Vec<u32> = Vec::with_capacity(plan.words as usize);
    for w in 0..plan.words {
        // 连接列表是**多字**响应：规范允许用同一 verb 连续读，设备每次回下一个字。
        let resp = match codec_verb_ic(mmio, cad, nid, AC_VERB_GET_CONNECT_LIST, w) {
            Ok(v) => v,
            Err(_) => return Err(RouteError::MalformedTopology),
        };
        words.push(resp);
    }
    let mut buf = [0u8; CONNLIST_MAX_ENTRIES];
    let n = connlist_extract(&words, plan, &mut buf);
    if n != total as usize {
        // 提取数量与声明不符：说明读到的响应不是我们以为的那个列表。
        return Err(RouteError::MalformedTopology);
    }
    Ok(buf[..n].to_vec())
}

/// 全部 widget 的枚举结果。
pub struct Topology {
    /// 全部音频 widget 节点（含 Pin 与转换器）。
    pub nodes: Vec<RouteNode>,
    /// 扁平连接项数组，节点用 `conn_start`/`conn_count` 索引。
    pub conns: Vec<u8>,
    /// 枚举过程中遇到过读取失败的节点数（>0 表示拓扑不完整）。
    pub read_failures: usize,
}

/// 枚举音频函数组下的全部 widget 及其连接列表。
///
/// **如实记录读取失败数**：若某个 widget 的能力/连接列表读不到，拓扑就是
/// 残缺的，据此求出的路径不可信。调用方据此决定是否退化（不得静默）。
pub fn read_topology(
    mmio: &HdaMmio,
    cad: u32,
    fg: u32,
    wstart: u32,
    wcount: u32,
    vid: Option<u32>,
) -> Topology {
    let _ = vid;
    let mut nodes: Vec<RouteNode> = Vec::new();
    let mut conns: Vec<u8> = Vec::new();
    let mut read_failures = 0usize;

    for w in wstart..wstart + wcount {
        let capv = match codec_verb_ic(mmio, cad, w, AC_VERB_PARAMETERS, AC_PAR_AUDIO_WIDGET_CAP) {
            Ok(v) => v,
            Err(_) => {
                read_failures += 1;
                continue;
            }
        };
        let caps = decode_widget_caps(capv);
        let wtype = caps.widget_type;

        // PIN_CAP 只在 Pin Complex 上有意义；对其它类型读它没有意义。
        let mut pin_out_capable = false;
        if wtype == WIDGET_PIN_COMPLEX {
            match codec_verb_ic(mmio, cad, w, AC_VERB_PARAMETERS, AC_PAR_PIN_CAP) {
                Ok(v) => {
                    pin_out_capable = decode_pin_caps(v).out_capable;
                }
                Err(_) => read_failures += 1,
            }
        }

        // 连接列表：先问长度，再按需读取。
        let conn_start = conns.len();
        let mut conn_count = 0u8;
        if caps.has_connlist {
            let cl_raw = codec_verb_ic(mmio, cad, w, AC_VERB_PARAMETERS, AC_PAR_CONNLIST_LEN);
            match cl_raw {
                Ok(v) => {
                    let (total, _short) = decode_connlist_len(v);
                    // S19：条数上限 127，超出即为设备异常，如实计入失败。
                    if total as usize > CONNLIST_MAX_ENTRIES {
                        read_failures += 1;
                    } else {
                        match read_connlist(mmio, cad, w, total) {
                            Ok(list) => {
                                conn_count = list.len() as u8;
                                conns.extend_from_slice(&list);
                            }
                            Err(_) => read_failures += 1,
                        }
                    }
                }
                Err(_) => read_failures += 1,
            }
        }
        let _ = CONNLIST_ENTRIES_PER_WORD;

        nodes.push(RouteNode {
            nid: w as u8,
            widget_type: wtype,
            pin_out_capable,
            conn_count,
            conn_start,
        });
    }
    let _ = fg;
    Topology { nodes, conns, read_failures }
}

/// 把求解出的路径落到硬件：逐级选中下一跳。
///
/// **为何逐级下发**：规范中路由选择是**每级独立**的 —— 路径上每个有连接
/// 列表的 widget 都要选「用哪个输入」。只设一级，音频在下一级就断了。
///
/// **每级都必须读回确认**（计划验收条件）：写完 `SET_CONNECT_SEL` 后用
/// `GET_CONNECT_SEL` 读回，不一致就报错。不读回等于假设设备接受了下发 ——
/// 而 `SET_CONNECT_SEL` 的 payload 是**下标**，若我们算错了下标，
/// 设备会接受一个合法但错误的选择，回读是唯一能发现的手段。
///
/// 返回实际下发并确认成功的级数；任何一级失败则如实返回 Err。
pub fn apply_route(
    mmio: &HdaMmio,
    cad: u32,
    route: &Route,
    nodes: &[RouteNode],
    conns: &[u8],
) -> Result<usize, RouteError> {
    let path = route.nodes();
    let mut applied = 0usize;
    // 对路径上的每一对相邻节点 (cur -> next) 施加选择。
    let mut i = 0usize;
    while i + 1 < path.len() {
        let downstream = path[i];
        let upstream = path[i + 1];
        // 找到 downstream 的节点以取其连接列表。
        let node = match nodes.iter().find(|n| n.nid == downstream) {
            Some(n) => *n,
            None => return Err(RouteError::MalformedTopology),
        };
        if node.conn_count == 0 {
            // 没有连接列表就没有可选的输入，跳过（不是错误）。
            i += 1;
            continue;
        }
        let s = node.conn_start;
        let e = s + node.conn_count as usize;
        let list = &conns[s..e];
        let index = match connect_sel_index_for(list, upstream) {
            Some(x) => x,
            None => return Err(RouteError::MalformedTopology),
        };
        let payload = connect_sel_payload(index);
        if codec_verb_ic(mmio, cad, downstream as u32, AC_VERB_SET_CONNECT_SEL, payload).is_err() {
            return Err(RouteError::MalformedTopology);
        }
        // 读回确认。
        let back = match codec_verb_ic(mmio, cad, downstream as u32, AC_VERB_GET_CONNECT_SEL, 0) {
            Ok(v) => v,
            Err(_) => return Err(RouteError::MalformedTopology),
        };
        if (back & 0x3f) as usize != index {
            logf(format_args!(
                "[intel-hda] R2 FAIL: node {downstream} connect_sel readback={} want={index}",
                back & 0x3f
            ));
            return Err(RouteError::MalformedTopology);
        }
        applied += 1;
        i += 1;
    }
    Ok(applied)
}

/// 以「节点链」形式打印一条路径（计划要求：可追溯）。
pub fn log_route(route: &Route, nodes: &[RouteNode]) {
    let mut s = alloc::string::String::from("[intel-hda] R2 route: ");
    for (i, nid) in route.nodes().iter().enumerate() {
        if i > 0 {
            s.push_str(" -> ");
        }
        let ty = nodes
            .iter()
            .find(|n| n.nid == *nid)
            .map(|n| intel_hda::widget_type_name(n.widget_type))
            .unwrap_or("UNKNOWN");
        s.push_str(&alloc::format!("{nid}({ty})"));
    }
    logf(format_args!("{}", s));
}

/// 求解并打印结果；失败时**如实报出具体原因**（不退化为「假设直连」）。
pub fn solve_and_log(
    nodes: &[RouteNode],
    conns: &[u8],
    dac: u8,
) -> Option<Route> {
    match solve_route(nodes, conns, dac) {
        Ok(r) => {
            log_route(&r, nodes);
            Some(r)
        }
        Err(e) => {
            let why = match e {
                RouteError::NoOutputPin => "no output-capable pin in topology",
                RouteError::Unreachable => "no path from this DAC to any output pin",
                RouteError::StartNotFound => "start DAC is not in the topology",
                RouteError::MalformedTopology => "topology is malformed",
            };
            logf(format_args!("[intel-hda] R2 cannot solve route: {why}"));
            None
        }
    }
}

/// 该拓扑是否具备求解所需的全部信息。
///
/// 用于运行时探测：读取失败 >0 表示拓扑残缺，据此决定是否退化。
pub fn topology_is_complete(t: &Topology) -> bool {
    t.read_failures == 0 && t.nodes.iter().any(|n| is_output_pin(n))
}
