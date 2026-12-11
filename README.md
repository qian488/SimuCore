# SimuCore

配置驱动的通用模拟引擎，用同一套 ECS + 调度底座承载生态、交通、物理粒子等多类场景。

## 场景

- `ecology` — 草/兔/狐食物链（ABM + 空间哈希 + 规则繁殖）
- `traffic` — 车流与信号灯排队（跟驰模型 + DES 事件）
- `physics` — 2D 刚体碰撞与 SPH/PBF 粒子
- `lod` — 多尺度 LOD 分区
- `hybrid` — 固定步长 + 事件跳转的混合时间推进
- `distributed` — 数据主权 / 时间权威 / 节点分区框架

## 核心能力

- 稀疏集 ECS、配置驱动的场景装配（YAML 子集 + 规则表达式）
- 基于 `reads/writes` 冲突检测的 DAG 分层调度
- DES 事件队列、插件注册表、确定性随机数
- CPU job system 并行与 `deterministic` 串行开关
- 世界状态 + RNG + 事件队列快照，支持逐字节一致的回放
- 多尺度 LOD、混合时间推进、分布式框架接口

## 构建与运行

依赖：C++20 编译器 + CMake。Windows 下可用 VS 2022：

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

运行：

```powershell
.\build\Release\simucore.exe --config configs/ecology.yaml --steps 600
.\build\Release\simucore.exe --config configs/traffic.yaml --steps 400 --out output/traffic.csv
.\build\Release\simucore.exe --config configs/ecology.yaml --steps 400 --snapshot output/snap.txt
.\build\Release\simucore.exe --config configs/ecology.yaml --replay output/snap.txt --steps 200 --out output/replay.csv
```

指标以 CSV 写入 `output/`。构建前若 MSBuild 报 `MSB6001`，清掉小写代理变量（`https_proxy` / `http_proxy` / `all_proxy`）。
