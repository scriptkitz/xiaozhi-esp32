# SNC73200 松翰侧扩展（TOMX v3.1）

来源：TomOne-V27（MIT License, Copyright (c) 2026 TomOne-AI contributors），本仓库直接复用。
给 73200（Core0, Cortex-M3）注入 0x5361~0x5364 扩展命令，其中 ESP32 板卡 `snc73200` 使用：

| 命令 | 用途 |
| --- | --- |
| `0x5361` | TOMX 控制/遥测（PING、音量、亮度、口型、耳朵等） |
| `0x5362` | 实时 SNAUD01 扬声器 PCM（16 kHz / mono / s16le） |
| `0x5363` | 实时 SNAUD01 麦克风 PCM（16 kHz / mono / s16le） |
| `0x5364` | 双屏实时显示（待机表盘 / 信息屏 / 唱歌眼 / HTTP 投屏均走此命令；退出 live 后恢复原厂 SAVI） |

原厂 `0x4530` / `0x4540~0x4542` / `0x5330~0x5332` / `0x5340~0x5342` 命令仍由原厂固件处理（扩展只拦截 0x5361~0x5364）。

## 构建（给 73200 原厂槽打补丁）

需要 Arm 工具链 `arm-none-eabi-gcc`（或 zig，脚本会自动回退；zig 构建还需要 Python 的 `pyelftools`）。
`--base` 传本机 2 MB 原始备份（脚本校验 B 槽 SHA-256 = `bc59fa00…`，只支持与已验证底包一致的镜像），输出带扩展的本地 2 MB 镜像：

```sh
python3 -B sonix/build.py --base <原始2MB备份.bin> --out <新镜像.bin>
```

脚本会打 7 个补丁（setBrightness / SPI hook / 10 ms tick / 视频任务 hook / .mot 编译器 3 处），把 region1 size 延长到 `0x26000` 并重算 CRC。
输出仅作本地刷写使用，包含厂商底包内容，不要上传到仓库或公开分享；ESP32 的 OTA 不能使用此文件。
