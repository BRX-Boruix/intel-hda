# intel-hda

BORUIX 的 Intel HD Audio 声卡驱动，运行在用户态。

[English](README.en.md)

## 它做什么

以用户态驱动的方式接管 QEMU 模拟的 ICH6 音频控制器（PCI `8086:2668`），完成从认领硬件到出声的
完整链路：认领控制器、映射寄存器窗口（不可缓存）、复位、枚举编解码器、验证命令链路、找到输出
转换器、配置格式与声道、填充 440 Hz 测试音、启动 DMA。

驱动进程出错只影响自身，不会拖垮内核；认领的设备由内核自动隔离并可供重新装载（见
[`userdrv`](https://github.com/BRX-Boruix/userdrv)）。

## 已知限制

- 测试音固定 440 Hz，播放外部音频数据走 [`audiod`](https://github.com/BRX-Boruix/audiod) 的混音输出
- 只覆盖 QEMU 模拟的 ICH6 控制器，未在真实硬件上验证

## 构建

```bash
cargo build --release
```

## 文件结构

```
intel-hda/
├── Cargo.toml          # 包定义
├── build.rs            # 注入链接脚本
├── linker.ld           # 用户态段布局
└── src/
    ├── main.rs         # 控制器启动流程与出音路径
    ├── lib.rs          # 寄存器定义、命令编码、路由求解等纯逻辑
    ├── codec_route.rs  # 路由的设备侧：读拓扑、下发连接选择
    └── codec_amp.rs    # 引脚、电源与增益的设备侧执行
```

纯逻辑与设备侧读写分开：前者在开发机上即可测试，不需要真实硬件。

## 相关项目

- [`userdrv`](https://github.com/BRX-Boruix/userdrv) —— 用户态驱动模型
- [`audiod`](https://github.com/BRX-Boruix/audiod) —— 把混音结果写往本驱动读取的输出设备
- [`libsys`](https://github.com/BRX-Boruix/libsys) —— 设备认领与映射接口

## 许可

MIT License，版权归 Yang Borui 所有。详见 [LICENSE](LICENSE)。
