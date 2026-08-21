"""stability_check 的回歸測試——不需要 Isaac Sim 就能跑。

    python brev/test_stability.py

`dr_sweep.py` 整支匯入需要 Isaac Sim，一般開發機跑不了。但 `stability_check`
本身只依賴 run_trial、statistics、np、sys 與 ARGS，所以這裡用 AST 把那個函式
**從原始檔抽出來**單獨執行，餵它假的 run_trial。

重點是測的是 dr_sweep.py 裡的真程式碼，不是複製一份——複製一份的話，
改了程式卻忘了改測試，測試還是會過。

五種情況裡最重要的是最後兩種：失敗時的「最近接距離」要能把
「手臂根本沒靠近」與「有到位但沒抓住」分開。
這兩者在放置誤差上長得一模一樣，都是「方塊沒被搬動」。
"""
import ast
import io
import pathlib
import statistics
import sys
import types

SRC = pathlib.Path(__file__).resolve().parent / "dr_sweep.py"
tree = ast.parse(SRC.read_text(encoding="utf-8"))


def extract(name):
    """從原始檔抽出一個頂層函式，編成可執行的 code 物件。"""
    fn = next(n for n in tree.body
              if isinstance(n, ast.FunctionDef) and n.name == name)
    module = ast.Module(body=[fn], type_ignores=[])
    return compile(ast.fix_missing_locations(module), str(SRC), "exec")


code = extract("stability_check")
ab_code = extract("ab_test")


class FakeNp:
    class random:
        @staticmethod
        def default_rng(seed):
            return None


def make_ns(outcomes):
    """outcomes: [(err_mm, ok, closest_mm), ...] —— 依序回傳給 run_trial"""
    it = iter(outcomes)

    def run_trial(world, franka, cube, controller, noise, mode, rng, max_steps,
                  home=False):
        assert noise["pose_noise"] == 0.0, "穩定度檢查必須是零雜訊"
        assert noise["actuation_noise"] == 0.0
        assert mode == "SIL"
        return next(it)

    ns = {
        "run_trial": run_trial,
        "statistics": statistics,
        "np": FakeNp,
        "sys": sys,
        "World": object,
        # 假的 ARGS 要跟 parse_args() 同步。少一個欄位測試就會炸，
        # 那是刻意的：新增旗標卻忘了想它對 stability_check 的影響時，
        # 這裡會先擋下來。
        "ARGS": types.SimpleNamespace(
            stability=len(outcomes),
            stability_gate=90.0,
            home_reset=False,
            events_scale=1.0,
            ab=0,
        ),
    }
    exec(code, ns)
    return ns


def run(label, outcomes, expect_rc):
    out, err = io.StringIO(), io.StringIO()
    real_out, real_err = sys.stdout, sys.stderr
    sys.stdout, sys.stderr = out, err
    try:
        ns = make_ns(outcomes)
        rc = ns["stability_check"](None, None, None, None, 1200)
    finally:
        sys.stdout, sys.stderr = real_out, real_err
    ok = rc == expect_rc
    print(f"[{'PASS' if ok else 'FAIL'}] {label}: rc={rc} (expected {expect_rc})")
    if not ok:
        print(out.getvalue())
        print(err.getvalue())
    return ok, out.getvalue(), err.getvalue()


all_ok = True

# 1) 全部成功 -> 通過
ok, o, _ = run("10/10 成功", [(2.0 + i, True, 57.0) for i in range(10)], 0)
all_ok &= ok
assert "成功率      : 100.0%  (10/10)" in o, o
assert "（無）" in o, o

# 2) 一半成功 -> 未達門檻，rc=1（今天在 GPU 上量到的情況）
ok, o, e = run("50% 成功（實測情境）",
               [(3.0, True, 57.0), (700.0, False, 310.0)] * 5, 1)
all_ok &= ok
assert "成功率      : 50.0%  (5/10)" in o, o
assert "先別跑掃描" in e, e
assert "根本沒靠近方塊" in e, e  # 中位數 310 mm > 100 -> 應判為到位問題

# 3) 全部失敗 -> 不能因為 good 是空的就崩潰
ok, o, _ = run("0/5 成功（good 為空）", [(710.0, False, 305.0)] * 5, 1)
all_ok &= ok
assert "成功時誤差" not in o, "沒有成功樣本時不該印中位數"
assert "成功率      : 0.0%  (0/5)" in o, o

# 4) 剛好卡在門檻上 -> 90% 應該算通過（>= 而不是 >）
ok, _, _ = run("剛好 90%", [(2.0, True, 57.0)] * 9 + [(700.0, False, 300.0)], 0)
all_ok &= ok

# 5) 失敗但最近接距離很小 -> 應判為抓取問題，而不是到位問題
ok, _, e = run("失敗但有到位（抓取問題）",
               [(3.0, True, 55.0), (700.0, False, 62.0)] * 5, 1)
all_ok &= ok
assert "有到位但沒抓住" in e, e
assert "根本沒靠近方塊" not in e, "不該誤判成到位問題"


# ---------------------------------------------------------------------------
# ab_test 的決策邏輯
#
# 這段決定下次上機會得到什麼結論，所以要能單獨驗。stub 掉 run_variant，
# 直接餵四種設定的統計，看它挑得對不對、話說得對不對。
# ---------------------------------------------------------------------------

def stat(label, rate, err=3.0, bad_close=310.0):
    return {"label": label, "rate": rate, "hits": int(rate / 10), "n": 10,
            "median_err": err, "median_bad_close": bad_close}


def run_ab(label, rates, expect_rc, gate=90.0):
    """rates 依序對應 baseline / home / evt1.5 / home+evt1.5"""
    order = ["baseline", "home", "evt1.5", "home+evt1.5"]
    stats = {name: stat(name, r) for name, r in zip(order, rates)}
    calls = []

    def run_variant(world, franka, cube, lbl, home, scale, n, max_steps):
        calls.append((lbl, home, scale, n))
        return stats[lbl]

    ns = {
        "run_variant": run_variant,
        "statistics": statistics,
        "np": FakeNp,
        "sys": sys,
        "World": object,
        "make_controller": lambda *a, **k: None,
        "ARGS": types.SimpleNamespace(ab=10, stability_gate=gate),
    }
    exec(ab_code, ns)

    out, err = io.StringIO(), io.StringIO()
    real_out, real_err = sys.stdout, sys.stderr
    sys.stdout, sys.stderr = out, err
    try:
        rc = ns["ab_test"](None, None, None, 1200)
    finally:
        sys.stdout, sys.stderr = real_out, real_err

    ok = rc == expect_rc
    print(f"[{'PASS' if ok else 'FAIL'}] ab: {label}: rc={rc} (expected {expect_rc})")
    if not ok:
        print(out.getvalue())
    return ok, out.getvalue(), calls


# 6) 四種設定都被跑到，而且傳進去的參數正確
ok, o, calls = run_ab("四種設定都跑到", [50, 95, 60, 90], 0)
all_ok &= ok
assert [c[0] for c in calls] == ["baseline", "home", "evt1.5", "home+evt1.5"], calls
assert calls[0][1:3] == (False, 1.0), calls[0]
assert calls[1][1:3] == (True, 1.0), calls[1]
assert calls[2][1:3] == (False, 1.5), calls[2]
assert calls[3][1:3] == (True, 1.5), calls[3]
assert "--home-reset" in o, o          # 勝出的是 home，旗標要對
assert "--events-scale" not in o, o    # 但不該連 events-scale 一起建議

# 7) 勝出的是組合設定 -> 兩個旗標都要給
ok, o, _ = run_ab("組合設定勝出", [50, 60, 65, 95], 0)
all_ok &= ok
assert "--home-reset" in o and "--events-scale 1.5" in o, o

# 8) 有改善但沒過門檻 -> rc=1，不能說「已達門檻」
ok, o, _ = run_ab("有改善但未達門檻", [50, 70, 55, 65], 1)
all_ok &= ok
assert "有改善" in o, o
assert "已達門檻" not in o, o

# 9) 沒有任何修法比 baseline 好 -> 要明講推測是錯的，別再往那個方向調
ok, o, _ = run_ab("推測落空", [80, 70, 60, 75], 1)
all_ok &= ok
assert "推測是錯的" in o, o

# 10) 全部並列 -> 也算沒有改善（<= 而不是 <）
ok, o, _ = run_ab("全部並列", [70, 70, 70, 70], 1)
all_ok &= ok
assert "推測是錯的" in o, o

print("\n" + ("全部通過" if all_ok else "有失敗"))
sys.exit(0 if all_ok else 1)
