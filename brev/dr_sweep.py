#!/usr/bin/env python3
"""在真的 Isaac Sim 裡掃描領域隨機化，量出 Sim-to-Real Gap 曲線。

    ./python.sh brev/dr_sweep.py --out data/calibration.json

Demo 原本的 `computeError()` 是一條手調的解析式：Gap 隨 DR 下降是**假設**，
不是量測。這支腳本把那個假設換成數字——在 Isaac Sim 裡跑一個
pick-and-place 任務，每個 (DR, 光照, 驗證模式) 組合跑 N 次，
量末端定位誤差與任務成功率，輸出 `src/calibration.js` 吃得下的 JSON。

⚠️ 這支腳本**只能在 Isaac Sim 的 Python 環境裡跑**（`./python.sh`），
需要 RTX GPU。我沒辦法在一般開發機上驗證它，所以請把它當成起點而不是
現成品：先用 `--dry-run` 確認輸出格式，再用 `--trials 3 --quick` 小規模
試跑，確認場景真的動起來、誤差數字合理，再放全量。

量的是什麼：
  gap_mm      = 指令末端位姿 與 加了雜訊/隨機化後實際到達位姿 的距離中位數
  success_pct = 物件最後落在目標料盒內的比例

為什麼用中位數不用平均：偶發的抓取失敗會產生極大離群值，
平均會被一兩次失敗拉走，讓「DR 提高、Gap 下降」的趨勢被雜訊蓋掉。
成功率那一欄已經在描述失敗了，Gap 這一欄要描述的是「成功時準不準」。
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from datetime import datetime, timezone
from pathlib import Path


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Isaac Sim 領域隨機化掃描")
    ap.add_argument("--out", type=Path, default=Path("data/calibration.json"))
    ap.add_argument("--trials", type=int, default=40, help="每個格點跑幾次")
    ap.add_argument("--dr-steps", type=int, default=5, help="DR 軸取樣點數")
    ap.add_argument("--light-steps", type=int, default=3, help="光照軸取樣點數")
    ap.add_argument("--quick", action="store_true", help="小場景快速驗證")
    ap.add_argument("--dry-run", action="store_true",
                    help="不啟動 Isaac Sim，只印出會產生的格點與輸出格式")
    ap.add_argument(
        "--stability", type=int, default=0, metavar="N",
        help="先跑 N 次零雜訊試驗檢查抓取穩定度，不做掃描也不寫校準檔。"
             "成功率未達 --stability-gate 就以非零狀態碼結束",
    )
    ap.add_argument("--stability-gate", type=float, default=90.0, metavar="PCT",
                    help="--stability 與 --ab 的通過門檻，預設 90%%")
    ap.add_argument(
        "--ab", type=int, default=0, metavar="N",
        help="一次啟動 Isaac Sim，對 4 種候選設定各跑 N 次零雜訊試驗並列表比較。"
             "用來決定 --home-reset / --events-scale 要不要開",
    )
    ap.add_argument("--home-reset", action="store_true",
                    help="每輪把手臂設回 home 關節角（不使用 world.reset()）")
    ap.add_argument("--events-scale", type=float, default=1.0, metavar="X",
                    help="把控制器每個階段的時長乘上 X，預設 1.0（不變）")
    return ap.parse_args()


ARGS = parse_args()

# Windows 主控台預設 cp950，中文會讓 print 直接拋 UnicodeEncodeError。
for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8", errors="replace")


def axis(n: int) -> list[float]:
    return [round(i / (n - 1), 4) for i in range(n)] if n > 1 else [0.0]


DR_AXIS = axis(ARGS.dr_steps)
LIGHT_AXIS = axis(ARGS.light_steps)
MODES = ("SIL", "HIL")


def emit(gap_tables: dict, success_tables: dict, meta_extra: dict) -> None:
    doc = {
        "meta": {
            "generated": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "scenario": "ARM",
            "trials_per_point": ARGS.trials,
            **meta_extra,
        },
        "axes": {"domainRand": DR_AXIS, "lighting": LIGHT_AXIS},
        "modes": {
            m: {"gap_mm": gap_tables[m], "success_pct": success_tables[m]}
            for m in MODES
        },
    }
    ARGS.out.parent.mkdir(parents=True, exist_ok=True)
    ARGS.out.write_text(json.dumps(doc, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n已輸出 {ARGS.out}")
    print("開 Demo（需要 HTTP server，file:// 讀不到 JSON）：")
    print("    python -m http.server 8742   → http://localhost:8742")


if ARGS.dry_run:
    print(f"DR 軸    : {DR_AXIS}")
    print(f"光照軸   : {LIGHT_AXIS}")
    print(f"驗證模式 : {list(MODES)}")
    total = len(DR_AXIS) * len(LIGHT_AXIS) * len(MODES) * ARGS.trials
    print(f"總試驗數 : {total:,}（每個格點 {ARGS.trials} 次）")
    nan = [[None] * len(LIGHT_AXIS) for _ in DR_AXIS]
    emit({m: nan for m in MODES}, {m: nan for m in MODES},
         {"synthetic": True, "note": "--dry-run 產生的空殼，只有格式沒有數字"})
    raise SystemExit(0)


# ---------------------------------------------------------------------------
# 以下需要 Isaac Sim。SimulationApp 必須先於任何 omni.* 匯入。
# ---------------------------------------------------------------------------
try:
    from isaacsim import SimulationApp
except ImportError:  # pragma: no cover
    print("找不到 isaacsim —— 這支腳本要用 Isaac Sim 的 ./python.sh 執行。", file=sys.stderr)
    print("先跑 --dry-run 看格式：python brev/dr_sweep.py --dry-run", file=sys.stderr)
    raise SystemExit(2)

simulation_app = SimulationApp({"headless": True, "renderer": "RayTracedLighting"})

import importlib                                              # noqa: E402
import numpy as np                                            # noqa: E402
import omni.replicator.core as rep                            # noqa: E402


def resolve(what: str, candidates: list[tuple[str, str]]):
    """在幾個候選 (模組, 屬性) 之中挑第一個可用的。

    Isaac Sim 的命名空間在 4.5 / 5.x / 更早的 omni.isaac 之間搬過好幾次家。
    寫死一條路徑的話，換個版本就是一句 ModuleNotFoundError——
    訊息只說「找不到模組」，看不出是版本問題，也不知道該往哪裡找。

    找不到時把每一條候選失敗的原因都印出來，那才是能拿去查的線索。
    """
    problems = []
    for module_name, attr in candidates:
        try:
            obj = getattr(importlib.import_module(module_name), attr)
            print(f"[dr_sweep] {what:<20} ← {module_name}.{attr}")
            return obj
        except (ImportError, AttributeError) as exc:
            problems.append(f"    {module_name}.{attr} → {type(exc).__name__}: {exc}")

    print(f"\n找不到 {what}。試過的路徑：", file=sys.stderr)
    print("\n".join(problems), file=sys.stderr)
    print("\n跑 `brev/probe_env.py` 看這台機器實際的模組佈局，"
          "再把正確路徑補進上面的候選清單。", file=sys.stderr)
    simulation_app.close()
    raise SystemExit(3)


World = resolve("World", [
    ("isaacsim.core.api", "World"),
    ("omni.isaac.core", "World"),
])
DynamicCuboid = resolve("DynamicCuboid", [
    ("isaacsim.core.api.objects", "DynamicCuboid"),
    ("omni.isaac.core.objects", "DynamicCuboid"),
])
FixedCuboid = resolve("FixedCuboid", [
    ("isaacsim.core.api.objects", "FixedCuboid"),
    ("omni.isaac.core.objects", "FixedCuboid"),
])
create_prim = resolve("create_prim", [
    ("isaacsim.core.utils.prims", "create_prim"),
    ("omni.isaac.core.utils.prims", "create_prim"),
])
Franka = resolve("Franka", [
    ("isaacsim.robot.manipulators.examples.franka", "Franka"),
    ("isaacsim.robot.manipulators.examples.franka.franka", "Franka"),
    ("omni.isaac.franka", "Franka"),
])
PickPlaceController = resolve("PickPlaceController", [
    ("isaacsim.robot.manipulators.examples.franka.controllers", "PickPlaceController"),
    ("isaacsim.robot.manipulators.controllers", "PickPlaceController"),
    ("omni.isaac.franka.controllers", "PickPlaceController"),
])

# 場景常數（公尺）
CUBE_SIZE = 0.0515
BIN_CENTER = np.array([0.35, -0.35, 0.05])
BIN_RADIUS = 0.09          # 落在這個半徑內算成功
SPAWN_CENTER = np.array([0.35, 0.35, CUBE_SIZE / 2])
SPAWN_JITTER = 0.06

# 隨機化強度上限。DR=1.0 時光照、材質、物件位置都在這個範圍內抖。
LIGHT_RANGE = (300.0, 3000.0)
POSE_NOISE_MAX = 0.020     # 20 mm 感測位置誤差
ACTUATION_NOISE_MAX = 0.015


def build_scene(world: World):
    """一支 Franka、一個要抓的方塊、一個目標料盒。"""
    world.scene.add_default_ground_plane()
    franka = world.scene.add(Franka(prim_path="/World/Franka", name="franka"))
    cube = world.scene.add(DynamicCuboid(
        prim_path="/World/cube", name="cube",
        position=SPAWN_CENTER.copy(), scale=np.array([CUBE_SIZE] * 3),
        color=np.array([0.1, 0.7, 0.0]),
    ))
    world.scene.add(FixedCuboid(
        prim_path="/World/bin", name="bin",
        position=BIN_CENTER.copy(), scale=np.array([0.18, 0.18, 0.01]),
        color=np.array([0.9, 0.5, 0.2]),
    ))
    create_prim("/World/DomeLight", "DomeLight",
                attributes={"inputs:intensity": 1000.0})
    return franka, cube


def randomize(dr: float, lighting: float, rng: np.random.Generator) -> dict:
    """套用一次領域隨機化，回傳這一輪注入的雜訊量。

    dr 同時控制「隨機化多寬」與「注入多少感測/致動誤差」。
    這兩件事在真實的 sim-to-real 訓練裡是綁在一起的：
    隨機化拉寬是為了讓策略對誤差不敏感，所以量測時要一起動。
    """
    lo, hi = LIGHT_RANGE
    base = lo + (hi - lo) * lighting
    spread = (hi - lo) * 0.5 * dr
    intensity = float(np.clip(rng.normal(base, max(spread, 1.0)), lo, hi))

    with rep.get.prims(path_pattern="/World/DomeLight"):
        rep.modify.attribute("inputs:intensity", intensity)

    return {
        "pose_noise": POSE_NOISE_MAX * dr,
        "actuation_noise": ACTUATION_NOISE_MAX * dr,
        "intensity": intensity,
    }


def home_arm(world: World, franka, settle: int = 30) -> None:
    """把手臂設回出廠 home 關節角並步進到靜止。

    這是 `world.reset()` 的替代品：只動手臂，不重建整個場景。
    存在的理由是候選假設之一——`PickPlaceController` 跑的是固定時長的
    階段序列，起始姿態不一致的話，接近階段的時間對遠起點就不夠用。

    用 `--home-reset` 開啟。**尚未在 GPU 上驗證過是否真的有幫助**，
    所以預設關閉，由 `--ab` 對照跑出來的數字決定要不要用。
    """
    default = franka.get_joints_default_state()
    franka.set_joint_positions(default.positions)
    zeros = np.zeros_like(np.asarray(default.positions, dtype=np.float32))
    try:
        franka.set_joint_velocities(zeros)
    except Exception as exc:  # noqa: BLE001 - 版本間 API 可能不同，缺這一步不致命
        print(f"[dr_sweep] 關節速度歸零失敗（{type(exc).__name__}），繼續",
              file=sys.stderr)
    for _ in range(settle):
        world.step(render=False)


def run_trial(world: World, franka, cube, controller, noise: dict,
              mode: str, rng: np.random.Generator,
              max_steps: int, home: bool = False) -> tuple[float, bool, float]:
    """跑一次 pick-and-place，回傳 (放置誤差 mm, 是否成功, 最近接距離 mm)。

    **這裡刻意不呼叫 `world.reset()`。** 這是實測出來的，不是設計偏好：

        world.reset() 每輪         → 12 次試驗成功 6 次，誤差 0.24–735 mm
        不 reset，只重放方塊與控制器 → 3 次試驗全成功，誤差 0.52 / 1.08 / 2.21 mm

    reset 為什麼會壞掉，我沒有查出來。已排除的解釋有三個：
      1. 控制器持有的 gripper 參照失效——每輪重建控制器，結果逐位元相同。
      2. teleport 還沒生效——量過 set_world_pose 之後的實際位置，落差恆為 0.0 mm。
      3. 物體殘留速度／未沉澱——歸零速度並多跑幾步反而更差（4 次只成功 1 次）。

    所以這是一個「知其然不知其所以然」的變通。之所以敢用，是因為它在
    量測上明確更好，而且對整份掃描是一致的：每個格點都用同樣的方式起始，
    DR 之間的比較仍然成立。

    代價要講清楚：不 reset 表示手臂從上一輪結束的姿態開始，
    不是每次都從標準 home 姿態出發。`home=True`（`--home-reset`）就是
    在不用 world.reset() 的前提下讓起始姿態一致——**還沒驗證過有沒有效**，
    用 `--ab` 跑對照才會知道。
    """
    if home:
        home_arm(world, franka)
    controller.reset()

    spawn = SPAWN_CENTER + np.array([
        rng.uniform(-SPAWN_JITTER, SPAWN_JITTER),
        rng.uniform(-SPAWN_JITTER, SPAWN_JITTER),
        0.0,
    ])
    cube.set_world_pose(position=spawn)

    # SIL 只有感測誤差；HIL 額外注入致動誤差與延遲，這就是兩種驗證模式的差別。
    sense_sigma = noise["pose_noise"]
    act_sigma = noise["actuation_noise"] if mode == "HIL" else 0.0

    observed = spawn + rng.normal(0.0, sense_sigma, size=3)
    observed[2] = spawn[2]

    completed = False
    # 整段軌跡裡末端最接近方塊的距離。這一個數字就能分辨兩種失敗：
    #   接近距離小 → 手臂有到位，是夾爪沒抓住（抓取問題）
    #   接近距離大 → 手臂根本沒靠近，夾爪對著空氣閉合（到位／時序問題）
    # 沒有它的話，兩種情況在放置誤差上長得一模一樣，都是「方塊沒被搬動」。
    closest = float("inf")
    for _ in range(max_steps):
        joints = franka.get_joint_positions()
        action = controller.forward(
            picking_position=observed,
            placing_position=BIN_CENTER,
            current_joint_positions=joints,
        )
        # 致動誤差：只加在真的有指令的關節上。控制器在夾爪階段回傳的
        # joint_positions 長度會變（手臂 7 軸 vs 夾爪 2 軸），未指定的關節
        # 是 NaN——往 NaN 上加雜訊會把 NaN 擴散進整條指令，機械臂就不動了。
        if act_sigma > 0.0 and action.joint_positions is not None:
            jp = np.asarray(action.joint_positions, dtype=np.float32).copy()
            live = ~np.isnan(jp)
            if live.any():
                jp[live] += rng.normal(0.0, act_sigma, size=int(live.sum())).astype(np.float32)
                action.joint_positions = jp
        franka.apply_action(action)
        world.step(render=True)

        ee_pos, _ = franka.end_effector.get_world_pose()
        cube_pos, _ = cube.get_world_pose()
        closest = min(closest, float(np.linalg.norm(ee_pos - cube_pos)))

        if controller.is_done():
            completed = True
            break

    # 量的是「方塊最後離目標料盒中心多遠」，不是軌跡上的瞬時距離。
    #
    # 最初的版本量的是每一幀 |末端 − 目標|，取中位數——那個數字在零雜訊下
    # 也有 277 mm，因為它反映的是「手臂在整段動作裡平均離目標多遠」，
    # 也就是工作空間的尺度，跟虛實誤差無關。實跑之後才看得出來。
    #
    # 放置誤差則是任務層級的結果：零雜訊基線約 24 mm（實測），
    # 會隨感測／致動雜訊單調增長，而且不需要窺探控制器內部狀態。
    final_pos, _ = cube.get_world_pose()
    placement_err = float(np.linalg.norm(final_pos[:2] - BIN_CENTER[:2]))
    success = bool(completed and placement_err < BIN_RADIUS and final_pos[2] > 0.0)
    return placement_err * 1000.0, success, closest * 1000.0


def make_controller(franka, events_scale: float = 1.0, name: str = "pick_place"):
    """建立 PickPlaceController，可選擇把每個階段的時長按比例拉長。

    候選假設之二：控制器的階段是**固定時長**的（實測 `is_done()` 永遠落在
    第 916 步，一次不差），時間到就進下一階段，不管手臂到位了沒有。
    起點遠的時候接近階段可能不夠用，拉長就會改善。

    麻煩在於預設的 events_dt 藏在哪個屬性，各版本不一定一樣。所以這裡
    逐一嘗試已知的幾個名字；找不到就**明講並照原樣建立**，不做無聲降級——
    無聲降級的話 `--ab` 會拿兩組其實一模一樣的設定去比較，結論是假的。
    """
    if events_scale == 1.0:
        return make_controller.plain(franka, name)

    probe = make_controller.plain(franka, name + "_probe")
    default = None
    for attr in ("_events_dt", "events_dt", "_event_dt"):
        value = getattr(probe, attr, None)
        if value is not None and len(value) > 0:
            default = list(value)
            print(f"[dr_sweep] events_dt 來自 {attr}，{len(default)} 個階段")
            break

    if default is None:
        print("[dr_sweep] 找不到預設 events_dt——這個版本的屬性名不在已知清單裡。",
              file=sys.stderr)
        print("           照原樣建立控制器；--events-scale 這次沒有生效。",
              file=sys.stderr)
        return make_controller.plain(franka, name)

    scaled = [float(d) * events_scale for d in default]
    return PickPlaceController(
        name=name, gripper=franka.gripper, robot_articulation=franka,
        events_dt=scaled,
    )


def _plain_controller(franka, name: str):
    return PickPlaceController(
        name=name, gripper=franka.gripper, robot_articulation=franka
    )


make_controller.plain = _plain_controller


def run_variant(world: World, franka, cube, label: str, home: bool,
                events_scale: float, n: int, max_steps: int) -> dict:
    """在一種設定下跑 n 次零雜訊試驗，回傳統計。"""
    noise = {"pose_noise": 0.0, "actuation_noise": 0.0, "intensity": 0.0}
    # 每個變體用同一顆種子，生成位置序列因此完全相同——
    # 不這樣做的話，變體之間的差異會混進不同的生成位置，比較就沒有意義。
    rng = np.random.default_rng(20260821)
    controller = make_controller(franka, events_scale, name=f"ctrl_{label}")
    steps = int(max_steps * max(events_scale, 1.0))

    errors, oks, closests = [], [], []
    for i in range(1, n + 1):
        err, ok, closest = run_trial(world, franka, cube, controller, noise,
                                     "SIL", rng, steps, home=home)
        errors.append(err)
        oks.append(ok)
        closests.append(closest)
        print(f"    [{i:>2}/{n}] {err:8.2f} mm  最近接 {closest:6.1f} mm  "
              f"{'OK' if ok else 'MISS'}", flush=True)

    good = [e for e, ok in zip(errors, oks) if ok]
    bad_close = [c for c, ok in zip(closests, oks) if not ok]
    return {
        "label": label,
        "rate": 100.0 * sum(oks) / n,
        "hits": sum(oks),
        "n": n,
        "median_err": statistics.median(good) if good else None,
        "median_bad_close": statistics.median(bad_close) if bad_close else None,
    }


def ab_test(world: World, franka, cube, max_steps: int) -> int:
    """一次啟動 Isaac Sim，跑完所有候選修法的對照。

    為什麼要做成一支：Isaac Sim 開機約 30 秒，而且開一台雲端 GPU 的
    固定成本遠大於多跑幾次試驗。「跑一次→改程式→再開一輪」是今天
    浪費最多時間的模式，這裡就是要把它消掉。

    每個變體用同一顆亂數種子，所以生成位置序列完全相同——
    變體之間的差異只來自設定本身。
    """
    n = ARGS.ab
    variants = [
        ("baseline", False, 1.0),
        ("home", True, 1.0),
        ("evt1.5", False, 1.5),
        ("home+evt1.5", True, 1.5),
    ]

    print(f"\n{'=' * 66}")
    print(f"A/B 對照：{len(variants)} 種設定 × {n} 次零雜訊試驗（同一組生成位置）")
    print(f"{'=' * 66}", flush=True)

    results = []
    for label, home, scale in variants:
        print(f"\n── {label}  (home_reset={home}, events_scale={scale}) ──", flush=True)
        results.append(run_variant(world, franka, cube, label, home, scale, n, max_steps))

    print(f"\n{'=' * 66}")
    print(f"{'設定':<14}{'成功率':>10}{'成功時誤差':>14}{'失敗時最近接':>16}")
    print("-" * 66)
    for r in results:
        err = f"{r['median_err']:.1f} mm" if r["median_err"] is not None else "—"
        close = f"{r['median_bad_close']:.0f} mm" if r["median_bad_close"] is not None else "（無失敗）"
        print(f"{r['label']:<14}{r['rate']:>9.0f}%{err:>14}{close:>16}")
    print("=" * 66)

    best = max(results, key=lambda r: r["rate"])
    baseline = results[0]
    if best["rate"] <= baseline["rate"]:
        print("\n沒有任何候選修法比 baseline 好。")
        print("那表示「固定時長階段序列」這個推測是錯的——別再往這個方向調。")
        print("下一個該查的：失敗時的最近接距離落在哪一區（見上表最後一欄）。")
        return 1

    print(f"\n最好的是 {best['label']}：{best['rate']:.0f}%（baseline {baseline['rate']:.0f}%）")
    if best["rate"] >= ARGS.stability_gate:
        flags = []
        if best["label"].startswith("home"):
            flags.append("--home-reset")
        if "evt" in best["label"]:
            flags.append("--events-scale 1.5")
        print(f"已達門檻。把 {' '.join(flags)} 加進掃描指令即可。")
        return 0

    print(f"有改善但仍未達 {ARGS.stability_gate:.0f}%——朝這個方向繼續加大再試一輪。")
    return 1


def stability_check(world: World, franka, cube, controller, max_steps: int) -> int:
    """零雜訊下重複同一個試驗，量抓取本身穩不穩。

    為什麼這要是掃描之前的第一道關卡：整份掃描的前提是「成功率的變化
    來自注入的雜訊」。如果零雜訊時就有一半抓不到，那掃出來的曲線量到的
    是抓取失敗率，不是虛實誤差——圖表看起來一樣漂亮，結論卻是假的。

    實測紀錄：在 Isaac Sim 5.1 / L40S 上，零雜訊格點只有 50% 成功率，
    所以這道關卡目前是**過不了**的。先讓它過，再談掃描。
    """
    n = ARGS.stability
    gate = ARGS.stability_gate
    noise = {"pose_noise": 0.0, "actuation_noise": 0.0, "intensity": 0.0}
    rng = np.random.default_rng(20260821)

    print(f"\n{'=' * 58}")
    print(f"抓取穩定度檢查：零雜訊，{n} 次試驗，門檻 {gate:.0f}%")
    print(f"{'=' * 58}", flush=True)

    errors, oks, closests = [], [], []
    for i in range(1, n + 1):
        err, ok, closest = run_trial(world, franka, cube, controller,
                                     noise, "SIL", rng, max_steps,
                                     home=ARGS.home_reset)
        errors.append(err)
        oks.append(ok)
        closests.append(closest)
        rate = 100.0 * sum(oks) / len(oks)
        print(f"[{i:>3}/{n}] 放置誤差 {err:8.2f} mm  最近接 {closest:6.1f} mm  "
              f"{'OK ' if ok else 'MISS'}  累計成功率 {rate:5.1f}%", flush=True)

    rate = 100.0 * sum(oks) / len(oks)
    good = [e for e, ok in zip(errors, oks) if ok]
    bad_close = [c for c, ok in zip(closests, oks) if not ok]
    print(f"\n{'=' * 58}")
    print(f"成功率      : {rate:.1f}%  ({sum(oks)}/{n})")
    if good:
        print(f"成功時誤差  : 中位數 {statistics.median(good):.2f} mm"
              f"（{min(good):.2f} – {max(good):.2f}）")
    print(f"失敗時誤差  : {[round(e) for e, ok in zip(errors, oks) if not ok] or '（無）'}")
    print("=" * 58)

    if rate < gate:
        print(f"\n未達門檻 {gate:.0f}%。**先別跑掃描。**", file=sys.stderr)
        print("零雜訊都抓不穩的話，掃描量到的是抓取失敗率而不是虛實誤差。",
              file=sys.stderr)

        # 「最近接距離」把兩種完全不同的失敗分開。沒有它就只看得到
        # 「方塊沒被搬動」，兩種原因長得一模一樣，只能靠猜。
        if bad_close:
            med = statistics.median(bad_close)
            print(f"\n失敗時的最近接距離：中位數 {med:.1f} mm"
                  f"（{min(bad_close):.1f} – {max(bad_close):.1f}）", file=sys.stderr)
            if med > 100.0:
                print("→ 手臂**根本沒靠近方塊**。這是到位／時序問題，不是抓取問題。",
                      file=sys.stderr)
                print("  PickPlaceController 跑的是固定時長的階段序列，時間到就進"
                      "下一階段，不管手臂到位了沒有。", file=sys.stderr)
                print("  先試：每輪把手臂設回 home 關節角讓起始姿態一致；"
                      "或加長 events_dt 的接近階段。", file=sys.stderr)
            else:
                print("→ 手臂**有到位但沒抓住**。這是抓取問題，不是到位問題。",
                      file=sys.stderr)
                print("  先試：夾爪閉合力道與時間、方塊尺寸與摩擦係數、"
                      "end_effector_offset。", file=sys.stderr)
        return 1

    print(f"\n通過。可以跑掃描了：./python.sh brev/dr_sweep.py --out data/calibration.json")
    return 0


def main() -> int:
    world = World(stage_units_in_meters=1.0)
    franka, cube = build_scene(world)
    world.reset()
    # PickPlaceController 在 Isaac Sim 5.1 上跑完一輪 pick-and-place 約需 915 步
    # （實測）。給太少步數不會報錯，只會讓每一次試驗都「還沒做完就被截斷」，
    # 成功率固定是 0%，而且看起來像是雜訊造成的——最難查的那種錯。
    max_steps = 1200 if ARGS.quick else 2000

    # --ab 自己管理控制器（每個變體一個），所以要在建立共用控制器之前分流。
    if ARGS.ab:
        return ab_test(world, franka, cube, max_steps)

    controller = make_controller(franka, ARGS.events_scale)
    # 階段拉長了，步數上限要跟著長，否則會退化成「還沒做完就被截斷」。
    max_steps = int(max_steps * max(ARGS.events_scale, 1.0))

    if ARGS.stability:
        return stability_check(world, franka, cube, controller, max_steps)

    gap_tables = {m: [] for m in MODES}
    success_tables = {m: [] for m in MODES}

    total = len(DR_AXIS) * len(LIGHT_AXIS) * len(MODES)
    done = 0

    for mode in MODES:
        for dr in DR_AXIS:
            gap_row, succ_row = [], []
            for lighting in LIGHT_AXIS:
                rng = np.random.default_rng(hash((mode, dr, lighting)) % (2**32))
                gaps, oks = [], []
                for _ in range(ARGS.trials):
                    noise = randomize(dr, lighting, rng)
                    g, ok, _ = run_trial(world, franka, cube, controller,
                                      noise, mode, rng, max_steps,
                                      home=ARGS.home_reset)
                    if g == g:  # 過濾 NaN
                        gaps.append(g)
                    oks.append(ok)
                gap_row.append(round(statistics.median(gaps), 3) if gaps else None)
                succ_row.append(round(100.0 * sum(oks) / len(oks), 2))
                done += 1
                print(f"[{done}/{total}] {mode} DR={dr:.2f} L={lighting:.2f} "
                      f"→ gap {gap_row[-1]} mm, 成功 {succ_row[-1]}%", flush=True)
            gap_tables[mode].append(gap_row)
            success_tables[mode].append(succ_row)

    import carb
    emit(gap_tables, success_tables, {
        "isaac_sim": carb.settings.get_settings().get("/app/version") or "unknown",
        "gpu": "見 nvidia-smi",
        # 校準檔會被拿去畫圖、被引用。是在什麼設定下量的必須跟著數字走，
        # 否則過幾週再看到這份 JSON，沒人說得出它跟另一份差在哪裡。
        "config": {
            "home_reset": ARGS.home_reset,
            "events_scale": ARGS.events_scale,
            "spawn_jitter_m": SPAWN_JITTER,
            "bin_radius_m": BIN_RADIUS,
        },
        "note": (f"Franka pick-and-place，每個格點 {ARGS.trials} 次；"
                 "gap = 方塊最終位置與料盒中心的水平距離中位數"),
    })
    return 0


# simulation_app.close() 會硬退出行程，把還沒 flush 的 stdout 與正在往上拋的
# traceback 一起帶走——症狀是「程式安靜地停在一半，log 只剩 Shutting Down」。
# 所以例外必須在 close() 之前就自己落地成檔案，不能指望它自然印出來。
CRASH_LOG = Path("/tmp/dr_sweep_crash.txt")

try:
    _code = main()
except BaseException as _exc:  # noqa: BLE001 - 這裡就是要攔下全部
    import traceback

    _text = traceback.format_exc()
    try:
        CRASH_LOG.write_text(_text, encoding="utf-8")
    except OSError:
        pass
    sys.stderr.write(_text)
    sys.stderr.flush()
    sys.stdout.flush()
    print(f"\n[dr_sweep] 例外已寫入 {CRASH_LOG}", file=sys.stderr, flush=True)
    simulation_app.close()
    raise SystemExit(1) from _exc
else:
    simulation_app.close()
    raise SystemExit(_code)
