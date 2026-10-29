#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R4.2 后处理验收（内联合成 fixture，无外部数据依赖、不依赖 ROS master）。

覆盖：
① parse_layers 按 (节点, 层名) 取末值且双节点不混并（wave_reconstruction=36.00 / udp_receiver=41.00，
   若不区分节点会相加成 77 或相互覆盖，断言失败暴露）；
② delta(A5−A1) 与 survival_ratio=delta/K 语义（含 K=0 时 ratio 留空守卫）；
③ build_summary 双口径（lse_spectrum 末行 dc 10 值 + probe_grid 末行 dc 5 值）与
   hs_realized=名义×(1−0.148) 真值参考列；
④ dc() 脏值过滤（|x|>=1e17 纳秒时间戳风格）+ 取末 N 个可解析值的仓库惯例；
⑤ parse_layers 真实 launch 日志形态：无节点名墙钟 token→"proc"、payload 跨物理行拆行
   （续行以 `| ` 开头、无 [INFO] 前缀）且块内末值覆盖。
"""
import csv
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import postprocess_round4_2 as pp

TMP = tempfile.mkdtemp(prefix="r42_postproc_")


def _w(name, text):
    with open(os.path.join(TMP, name), "w") as f:
        f.write(text)


# ---------- fixture（全合成） ----------
# manifest 列头照抄编排脚本 run_round4_2_noise.sh
_w("manifest.csv",
   "idx,cell,n_random,n_wander,nominal_left,hs,dir,prefix,converge_sec,measure_sec,noise_k,noise_mode,filter_tag\n"
   "1,A1,0,0,36,0.5,45,r52test_A1,300,300,0,-,F0\n"
   "5,A5,24,0,12,0.5,45,r52test_A5,300,300,24,uniform,F1\n")

# lse_spectrum：行首混一个 1e17 量级纳秒时间戳脏值（dc 应过滤后取末 10 个可解析值）
# 10 字段 = dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,rss_norm,n_samples,span_sec,tp_wind_a,tp_swell_a
LSE_HDR = "t,dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,rss_norm,n_samples,span_sec,tp_wind_a,tp_swell_a\n"
_w("r52test_A1_lse_spectrum.csv",
   LSE_HDR + "1669000000123456789,45,33,0.42,7.0,6.85,900,600,600.0,5.5,3.1\n")
_w("r52test_A5_lse_spectrum.csv",
   LSE_HDR + "1669000001234567890,45,30,0.30,7.0,6.80,850,600,600.0,5.6,3.0\n")

# probe_grid：5 字段 = Hm0_m,Tp_spec_s,Tm_zc_s,n_used,n_total
PROBE_HDR = "Hm0_m,Tp_spec_s,Tm_zc_s,n_used,n_total\n"
_w("r52test_A1_probe_grid.csv", PROBE_HDR + "0.40,7.1,6.9,9,9\n")
_w("r52test_A5_probe_grid.csv", PROBE_HDR + "0.31,7.2,7.0,9,9\n")

# eval 日志 A5：同一层（L4_mad）双节点各计各的，且 wave_reconstruction 末值行覆盖早值
# （行首照抄真实 rospy 渲染 `[INFO] [墙钟] [/节点]: [LAYER] ...`，块间以行首 '[' 分界）
_w("r52test_A5_launch.log",
   "[INFO] [1669000000.123] [/wave_reconstruction]: [LAYER] L4_mad:n=100 avg=40.00 hist={100: 100} nan=0"
   " | L4_ror:n=100 avg=38.00 hist={} nan=0\n"
   "[INFO] [1669000000.456] [/udp_receiver]: [LAYER] L4_mad:n=100 avg=41.00 hist={} nan=0\n"
   "[INFO] [1669000001.789] [/wave_reconstruction]: [LAYER] L4_mad:n=200 avg=36.00 hist={} nan=0\n")

# eval 日志 A1：wave_reconstruction L4_mad 末值行 avg=12.00（供 delta(A5−A1)=36−12=24 断言）
_w("r52test_A1_launch.log",
   "[INFO] [1669000000.123] [/wave_reconstruction]: [LAYER] L4_mad:n=50 avg=14.00 hist={} nan=0"
   " | L4_ror:n=50 avg=13.00 hist={} nan=0\n"
   "[INFO] [1669000001.456] [/wave_reconstruction]: [LAYER] L4_mad:n=60 avg=12.00 hist={} nan=0\n")

# ---------- ① load_manifest ----------
rows = pp.load_manifest(os.path.join(TMP, "manifest.csv"))
assert len(rows) == 2, "manifest 应 2 行，实际 %d" % len(rows)
assert rows[0]["cell"] == "A1" and rows[0]["noise_k"] == "0" and rows[0]["filter_tag"] == "F0", \
    "A1 行字段不符：%r" % rows[0]
assert rows[1]["cell"] == "A5" and rows[1]["noise_k"] == "24" \
    and rows[1]["noise_mode"] == "uniform" and rows[1]["filter_tag"] == "F1", \
    "A5 行字段不符：%r" % rows[1]
print("[1] load_manifest OK")

# ---------- ② dc()：脏值过滤 + 末 N 个可解析值 ----------
v = pp.dc("1669000000123456789,45,33,0.42,7.0,6.85,900,600,600.0,5.5,3.1", 10)
assert len(v) == 10, "dc 应取末 10 个可解析值，实际 %r" % (v,)
assert abs(v[0] - 45.0) < 1e-9 and abs(v[2] - 0.42) < 1e-9, \
    "dc 未过滤 1e17 时间戳脏值导致首字段错位：%r" % (v,)
assert all(abs(x) < 1e17 for x in v), "dc 输出混入 1e17 级脏值：%r" % (v,)
assert pp.dc(["x", "4.0", "1e17", "6"], 2) == [4.0, 6.0], \
    "dc 列表输入/脏值过滤失败：%r" % (pp.dc(["x", "4.0", "1e17", "6"], 2),)
assert pp.dc(None, 5) == [], "dc(None) 应返回空列表"
print("[2] dc() OK")

# ---------- ③ parse_layers：双节点不混并 + 末值覆盖 ----------
la5 = pp.parse_layers(os.path.join(TMP, "r52test_A5_launch.log"))
wr_mad = la5.get(("wave_reconstruction", "L4_mad"))
udp_mad = la5.get(("udp_receiver", "L4_mad"))
assert wr_mad is not None and abs(wr_mad - 36.0) < 1e-6, \
    "wave_reconstruction.L4_mad 期望末值 36.00，实际 %r（全量 %r）" % (wr_mad, la5)
assert udp_mad is not None and abs(udp_mad - 41.0) < 1e-6, \
    "udp_receiver.L4_mad 期望 41.00，实际 %r——若与 36.00 相加成 77 或被覆盖，说明双节点混并（全量 %r）" \
    % (udp_mad, la5)
assert abs(la5.get(("wave_reconstruction", "L4_ror"), -1.0) - 38.0) < 1e-6, \
    "wave_reconstruction.L4_ror 期望 38.00，实际 %r" % (la5,)
assert len(la5) == 3, "层键应 3 个（双节点 L4_mad + L4_ror），实际 %r" % (la5,)

la1 = pp.parse_layers(os.path.join(TMP, "r52test_A1_launch.log"))
assert abs(la1.get(("wave_reconstruction", "L4_mad"), -1.0) - 12.0) < 1e-6, \
    "末值覆盖失败：期望 12.00（而非首行 14.00），实际 %r" % (la1,)
print("[3] parse_layers OK")

# ---------- ③b parse_layers 真实 launch 日志形态（无节点名 / 拆行 payload） ----------
# a) 无节点名行：真实 launch 日志 rospy 渲染为 [INFO] [墙钟时间戳]: [LAYER] ...，
#    方括号内是墙钟（纯数字/点）而非节点名 → 归一 "proc"，不得把时间戳当节点键。
_w("r52test_proc_line.log",
   "[INFO] [1793293732.677613]: [LAYER] L4_mad:n=10 avg=40.00 hist={} nan=0\n")
lproc = pp.parse_layers(os.path.join(TMP, "r52test_proc_line.log"))
assert abs(lproc.get(("proc", "L4_mad"), -1.0) - 40.0) < 1e-6, \
    "无节点名行期望键 ('proc','L4_mad')=40.0，实际 %r（若出现 ('1793293732.677613','L4_mad') 说明墙钟归一缺失）" % (lproc,)
assert ("wave_reconstruction", "L4_mad") not in lproc, \
    "无节点名行不应产生节点名键：%r" % (lproc,)

# b) 拆行 payload：块头行 + 以 `| ` 开头的续行（无 [INFO] 前缀），
#    块 regex 应把两物理行并为同一 payload，跨行配对提取且末值覆盖。
_w("r52test_proc_split.log",
   "[INFO] [1793293752.677912]: [LAYER] L1_msg:n=1 avg=36.00 hist={36: 1} nan=0\n"
   "| L4_ror:n=10 avg=38.00 hist={} nan=0 | L4_mad:n=20 avg=38.50 hist={} nan=0\n")
lsplit = pp.parse_layers(os.path.join(TMP, "r52test_proc_split.log"))
assert abs(lsplit.get(("proc", "L4_ror"), -1.0) - 38.0) < 1e-6, \
    "拆行续行 L4_ror 期望 38.00，实际 %r（全量 %r）" % (lsplit.get(("proc", "L4_ror")), lsplit)
assert abs(lsplit.get(("proc", "L4_mad"), -1.0) - 38.5) < 1e-6, \
    "拆行 payload L4_mad 期望末值 38.50，实际 %r（全量 %r）" % (lsplit.get(("proc", "L4_mad")), lsplit)
assert abs(lsplit.get(("proc", "L1_msg"), -1.0) - 36.0) < 1e-6, \
    "拆行块头行 L1_msg 期望 36.00，实际 %r" % (lsplit,)
assert len(lsplit) == 3, "拆行块应恰好 3 个 (proc,层) 键，实际 %r" % (lsplit,)
print("[3b] parse_layers 真实形态（无节点名/拆行）OK")

# ---------- ④ delta(A5−A1) 与 survival_ratio=delta/K ----------
delta = la5[("wave_reconstruction", "L4_mad")] - la1[("wave_reconstruction", "L4_mad")]
assert abs(delta - 24.0) < 1e-6, "delta(A5−A1) L4_mad 期望 36−12=24，实际 %r" % delta
ratio = delta / 24.0
assert abs(ratio - 1.0) < 1e-6, "survival_ratio=delta/K 期望 24/24=1.0，实际 %r" % ratio
print("[4] delta/ratio 语义 OK")

# build_deltas 端到端：A5(F1) 按配对表对 A2；A2 干净参考借用 A1 合成层值
row_a2 = dict(rows[1])
row_a2.update({"idx": "2", "cell": "A2", "n_random": "0", "n_wander": "0", "nominal_left": "36",
               "prefix": "r52test_A2", "noise_k": "0", "noise_mode": "-", "filter_tag": "F1"})
manifest_aug = rows + [row_a2]
layers_aug = {"A1": la1, "A5": la5, "A2": dict(la1)}
d_rows = pp.build_deltas(manifest_aug, layers_aug)
hit = [r for r in d_rows if r["cell_noise"] == "A5" and r["cell_clean"] == "A2"
       and r["node"] == "wave_reconstruction" and r["layer"] == "L4_mad"]
assert len(hit) == 1, "配对表未产出 A5 vs A2 的 L4_mad 行：%r" % (d_rows,)
r0 = hit[0]
assert abs(float(r0["delta"]) - 24.0) < 1e-6, "delta 行期望 24，实际 %r" % r0
assert abs(float(r0["survival_ratio"]) - 1.0) < 1e-6, "ratio 行期望 1.0，实际 %r" % r0

# K=0 守卫：噪点格 noise_k=0 → ratio 留空、不崩
row_k0 = dict(rows[1])
row_k0["noise_k"] = "0"
d_rows_k0 = pp.build_deltas([rows[0], row_k0, row_a2], layers_aug)
hit0 = [r for r in d_rows_k0 if r["cell_noise"] == "A5" and r["layer"] == "L4_mad"]
assert len(hit0) == 1 and hit0[0]["survival_ratio"] == "", "K=0 时 survival_ratio 应留空：%r" % (hit0,)
print("[5] build_deltas OK")

# ---------- ⑤ build_summary：双口径 + hs_realized ----------
s_rows = pp.build_summary(rows, TMP, "r52test")
assert len(s_rows) == 2, "summary 应 2 行，实际 %d" % len(s_rows)
with open(os.path.join(TMP, "r52test_denoise_summary.csv")) as f:
    s_csv = list(csv.DictReader(f))
assert len(s_csv) == 2, "summary CSV 应 2 数据行，实际 %d" % len(s_csv)
a1 = [r for r in s_csv if r["cell"] == "A1"][0]
a5 = [r for r in s_csv if r["cell"] == "A5"][0]
assert abs(float(a5["lse_hm0_m"]) - 0.30) < 1e-6, \
    "A5 lse hm0 期望 0.30（脏值已过滤取末 10 值），实际 %r" % a5["lse_hm0_m"]
assert abs(float(a1["lse_hm0_m"]) - 0.42) < 1e-6, "A1 lse hm0 期望 0.42，实际 %r" % a1["lse_hm0_m"]
assert abs(float(a5["lse_dir_deg"]) - 45.0) < 1e-6, "A5 lse dir 期望 45，实际 %r" % a5["lse_dir_deg"]
assert abs(float(a5["probe_Hm0_m"]) - 0.31) < 1e-6, "A5 probe Hm0 期望 0.31，实际 %r" % a5["probe_Hm0_m"]
assert abs(float(a1["probe_Hm0_m"]) - 0.40) < 1e-6, "A1 probe Hm0 期望 0.40，实际 %r" % a1["probe_Hm0_m"]
assert abs(float(a5["probe_n_used"]) - 9.0) < 1e-6, "A5 n_used 期望 9，实际 %r" % a5["probe_n_used"]
# R4.2 fix5 自举语义：实现场因子 = clean F0 格（A1）实测 Hm0/名义 = 0.42/0.5 = 0.84
hs_real_exp = 0.5 * 0.84
assert abs(float(a5["hs_realized_m"]) - hs_real_exp) < 1e-6, \
    "hs_realized=名义×clean F0 自举因子(0.84) 期望 %r，实际 %r" % (hs_real_exp, a5["hs_realized_m"])
print("[6] build_summary OK")

print("verify_r42_postproc OK")
