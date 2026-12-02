# 车端自定义脚本（drive4 全套）

这些脚本不在 ROS 包里，直接跑在 RDK X5 小车（`wheeltec@192.168.0.100`）的
`~/drive4/` 下，用 `python3` 运行。2026-12-02 从车上原样同步，**车上是唯一
运行版本**；改完记得两边同步。

## 目录 → 车上路径

| 仓库 | 车上 |
|---|---|
| `tools/car/drive4/*.py`、`*.sh` | `~/drive4/` |
| `tools/car/drive4/park/*.py` | `~/drive4/park/` |
| `tools/car/drive4/localize_scan.py` | `~/localize_scan.py` |
| `tools/car/drive4/routes/*.json` | `~/drive4/` |

## 主要脚本

- `mkpath_v5.py`：固定 `start → dock_1 → dock_2 → dock_3` 三段路线生成
- `mkpath_seq.py`：任意顺序航点路线生成（`--route start dock_1 … --align all`）
- `mkpath_direct.py`：单段路线（起点 → 泊车预备位），支持 `--start-xy/--goal-xy`
- `drive_v5.py`：自定义 pure-pursuit 巡线执行器，读 `ROUTE`/`START_LEG`/`VMAX`
  环境变量；支持中途接上（最近点吸附）
- `localize_scan.py`：雷达扫描匹配定位，`set` 发布 `/initialpose`；换场地/手搬车后必须重跑
- `park/`：相机+雷达泊车链路
  `bayprobe.py → squareup.py → strafe_fine.py → (squareup) → final_park.py`
- `go_*.sh`：现场用的串流程脚本，坐标/路径依赖当次地图

## 部署到车

```bash
# 仓库根目录执行（需要 CAR_SSH_PASSWORD）
python tools/car_file.py put tools/car/drive4/mkpath_direct.py /home/wheeltec/drive4/mkpath_direct.py
```

`car_file.py` 是本地临时工具（不在仓库里）；也可以用 `scp`。同步后建议在车上
`md5sum` 对一遍。

## 注意

- `routes/*.json` 与 `waypoints.yaml` 都是**当次场地**的产物，重新扫图后必须重录
  航点、重新生成路线；旧 JSON 不能直接复用。
- 这些脚本按实测包线调过（见 docs/实车联调手册.md 与泊车记录），改动前先看
  `drive_v5.py` 里的 `ENV_*`/`STOP_*`/`GUARD` 常量含义。
