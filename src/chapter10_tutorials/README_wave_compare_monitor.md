# wave_compare_monitor 理论说明

## 作用与动机
- 校准生成端与重建端：对比 `/wave/model_params`（重建输出的单一正弦模型）、`/wave/params`（FFT 估计的方向/波高/周期）、`/wave/params_zc`（零上跨时间域估计）。
- 实时打印同一时间窗口下的三个来源，便于验证：波长/方向/周期是否与生成端设定一致，FFT 与 ZC 是否偏差、偏多少。

## 输入数据与物理量
- `/wave/model_params`: `[A, kx_cpm, ky_cpm, omega_rad, phi]`
  - `A` 振幅（m），假设波高 `H≈2A`。
  - `k_x, k_y` 单位 cycles/m（cpm），对应空间频率：$k=\sqrt{k_x^2+k_y^2}$。
  - `\omega` 角频率（rad/s），由重建端按深水色散从 $k$ 反算：$\omega = \sqrt{g k_{rad}}$，其中 $k_{rad}=2\pi k$。
  - `\phi` 相位（rad），重建端生成模型时的参考相位（默认 0 或拟合得到）。
- `/wave/params`: `[dir_deg, H, T]`
  - FFT 频域估计的浪向（度，0–360，相对 +x 顺时针）、波高（m，4σ）、周期（s，色散公式）。
- `/wave/params_zc`: `[Hs, Tz]`
  - 零上跨时间域估计的显著波高和平均周期（受时间序列采样与混频影响）。

## 换算与对比公式
- 波长：$\lambda = 1 / \sqrt{k_x^2 + k_y^2}$（`k` 为 cycles/m）。
- 方向：$\theta = \big(\operatorname{atan2}(k_y, k_x) \cdot 180/\pi + 360\big) \bmod 360$。
- 周期（由 model_params 内的 \omega 推出）：$T = 2\pi / \omega$。
- 期望一致性：
  - 若生成端 λ/T 满足深水色散 $\lambda = \tfrac{g}{2\pi}T^2$，则 `model` 的 λ/T、`FFT` 的 T/dir 应基本重合；
  - ZC 的 Tz 可能略大（时间域受混合分量和探针选择影响）。

## 使用场景
1) 单分量校准：
   - 生成端设置 λ、T 满足色散，固定相位；运行本节点观察 MODEL 与 FFT 是否一致，RMSE 是否稳定在厘米级。
2) 多分量测试：
   - 先确认主峰分量对齐，再逐步加入次要分量；观察 FFT 方向不变、周期靠近能量主峰，ZC 周期随混频变长。
3) 实验复现：
   - 通过固定 `phase_random:=false` 和记录 `/wave/model_params`，可对齐时间轴，比对多次实验的一致性。

## 运行
```bash
source ~/catkin_ws/devel/setup.bash
rosrun chapter10_tutorials wave_compare_monitor.py \
  _topic_model:=/wave/model_params \
  _topic_fft:=/wave/params \
  _topic_zc:=/wave/params_zc
```
运行后按日志查看每次消息的 MODEL/FFT/ZC 对比。

## 结果解读快速 checklist
- MODEL λ 是否≈生成端设定的 λ，dir 是否对齐；T 是否与色散匹配的期望周期一致。
- FFT H/T/dir 是否跟 MODEL 一致（单分量时应高度一致）。
- ZC Hs/Tz 相对 FFT 的偏差：多分量时 Tz 通常更大；Hs 与 FFT H 相差 <10% 为常见范围。
