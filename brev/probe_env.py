#!/usr/bin/env python3
"""探測這台機器上 Isaac Sim 的實際模組佈局。

    /root/isaacsim/python.sh brev/probe_env.py

為什麼需要這支腳本：Isaac Sim 的 `isaacsim.robot.*`、`omni.*` 都是 Kit 的
**擴充模組**，在 `SimulationApp` 實例化之前不在 import path 上。
所以在外面用 `importlib.util.find_spec()` 探測一定得到 ModuleNotFoundError，
那是「還沒載入」不是「不存在」——很容易誤判成版本不支援。

跑這支腳本會啟動一個 headless 的 SimulationApp（不開視窗、不算掃描），
在裡面問清楚 Franka 與 PickPlaceController 到底在哪，然後關掉。
第一次跑要編譯 shader，可能要幾分鐘。

輸出的那行 `建議的 _FRANKA_PATHS` 可以直接貼回 dr_sweep.py。
"""

from __future__ import annotations

import sys

for _s in (sys.stdout, sys.stderr):
    if hasattr(_s, "reconfigure"):
        _s.reconfigure(encoding="utf-8", errors="replace")

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

import importlib  # noqa: E402
import pkgutil    # noqa: E402

CANDIDATES = [
    "isaacsim.robot.manipulators.examples.franka",
    "isaacsim.robot.manipulators.examples.franka.controllers",
    "isaacsim.robot.manipulators.controllers",
    "isaacsim.robot.manipulators",
    "omni.isaac.franka",
    "omni.isaac.franka.controllers",
]

WANTED = ("Franka", "PickPlaceController")


def main() -> int:
    print("\n" + "=" * 62)
    try:
        import isaacsim
        print("isaacsim 版本 :", getattr(isaacsim, "__version__", "(未提供)"))
    except Exception as exc:
        print("import isaacsim 失敗：", exc)

    try:
        import carb
        print("app 版本      :", carb.settings.get_settings().get("/app/version"))
    except Exception:
        pass

    print("=" * 62)
    print("\n--- 候選模組 ---")
    exports: dict[str, list[str]] = {}
    for name in CANDIDATES:
        try:
            mod = importlib.import_module(name)
            has = [w for w in WANTED if hasattr(mod, w)]
            exports[name] = has
            print(f"OK    {name}")
            if has:
                print(f"        └─ 提供 {', '.join(has)}")
        except Exception as exc:
            print(f"FAIL  {name}  →  {type(exc).__name__}: {exc}")

    # 候選全滅時的後備：直接掃 isaacsim 底下有什麼跟 franka / manipulator 相關。
    print("\n--- 掃描 isaacsim 底下相關模組 ---")
    try:
        import isaacsim
        hits = [
            m.name for m in pkgutil.walk_packages(isaacsim.__path__, "isaacsim.")
            if "franka" in m.name.lower() or "manipulator" in m.name.lower()
        ]
        print("\n".join(hits[:40]) if hits else "(沒掃到)")
        if len(hits) > 40:
            print(f"…另有 {len(hits) - 40} 個")
    except Exception as exc:
        print("掃描失敗：", exc)

    # 組出可以直接貼回 dr_sweep.py 的設定
    robot_mod = next((n for n, h in exports.items() if "Franka" in h), None)
    ctrl_mod = next((n for n, h in exports.items() if "PickPlaceController" in h), None)

    print("\n" + "=" * 62)
    if robot_mod and ctrl_mod:
        print("建議的 _FRANKA_PATHS 首選：")
        print(f'    ("{robot_mod}",')
        print(f'     "{ctrl_mod}"),')
    else:
        print("找不到 Franka / PickPlaceController。")
        print("看上面「掃描」那一段，把正確的模組名補進 dr_sweep.py 的 _FRANKA_PATHS。")
    print("=" * 62)
    return 0


try:
    raise SystemExit(main())
finally:
    simulation_app.close()
