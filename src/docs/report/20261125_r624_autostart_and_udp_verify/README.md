# R6.24 开机自启核查 + UDP 外发验证

日期：2026-11-25

---

## 一、开机自启：**已配置**，但此前一直失败（已修复）

| 项 | 结果 |
|---|---|
| 机制 | systemd **系统级**服务 `/etc/systemd/system/wave_autostart.service` |
| `is-enabled` | **enabled**（`WantedBy=multi-user.target`，已建软链） |
| 桌面自启 `.desktop` | **未安装**（`~/.config/autostart/` 无 `wave_autostart.desktop`），但 systemd 路径已覆盖，无需两者并存 |

### 曾经的致命问题：服务连续失败 **12801 次**

`journalctl` 显示每次都是同一原因：

```
✗ 无 /dev/ttyUSB0 读写权限（当前组：ouc adm cdrom sudo dip plugdev
  lpadmin lxd sambashare）…
Main process exited, code=exited, status=1/FAILURE
```

- `/dev/ttyUSB0` 是 `root:dialout 660`，而 `ouc` **不在 `dialout` 组**
- `Restart=on-failure` + `RestartSec=5` ⇒ 每 5 s 重试，累计 12801 次
- **结论：配置上"开机自启已开"，但实际从未成功启动过**

### 已做的三项修复

1. 立即生效：`sudo chmod a+rw /dev/ttyUSB0`（重启后会失效）
2. 永久（交互 shell）：`sudo usermod -aG dialout ouc`（需重新登录）
3. **永久（服务，最关键）**：在 unit 里加 `SupplementaryGroups=dialout`

```ini
[Service]
User=ouc
Group=ouc
# 开机自启跑在 systemd 会话里，不带登录用户的附加组。
# 不显式给 dialout 时 /dev/ttyUSB0（root:dialout 660）不可读写，
# preflight 直接 exit 1，systemd 每 5 s 重启 —— 实测累计 12801 次。
SupplementaryGroups=dialout
```

`deploy/wave_autostart.service`（仓库源）与 `/etc/systemd/system/`（已装）均已更新并 `daemon-reload`。
第 3 项不依赖用户是否登录，是唯一能保证**真正**开机自启的修法。

---

## 二、启动与 UDP 外发验证：**确认在向外发送**

### 启动方式

用 `sudo systemctl start wave_autostart.service` 启动（顺带端到端验证自启路径），
状态 `active (running)`，`SupplementaryGroups: dialout` 已生效。

### 数据链全部正常

| 话题 | 频率/内容 |
|---|---|
| `/livox/lidar` | 9.98 Hz |
| `/livox/imu` | 226.5 Hz |
| `/wit/imu` | 21.5 Hz |
| `/livox/lidar_compensated` | 9.97 Hz |
| `/wave/params_hs_ts` | `[0.128, 0.032, 120.0, 300.0]` |
| `/wave/params_udp` | `[4.141, 0.333, 0.0]` |
| `/wave/image_name` | `"2026-11-25_09-44-13.66.jpg"` |

### UDP 外发：tcpdump 实证

```
09:43:50.983885 IP 192.168.30.158.50604 > 192.168.30.151.1234: UDP, length 21
E..1.7@.@...................$WAVE,4.141,0.332,000
09:43:51.991512 IP 192.168.30.158.50604 > 192.168.30.151.1234: UDP, length 21
E..1..@.@..J................$WAVE,4.141,0.332,000
09:43:52.997666 IP 192.168.30.158.50604 > 192.168.30.151.1234: UDP, length 21
E..1.K@.@...................$WAVE,4.141,0.332,000
```

- **目标**：`192.168.30.151:1234`（launch 默认，`udp_enable=true`）
- **源**：`192.168.30.158`（本机在该网段的地址），临时端口
- **周期**：**1.0 s**（符合 `udp_send_period=1.0`）
- **载荷**：`$WAVE,{Tp:.3f},{Hs:.3f},{dir:03d}` ⇒ `$WAVE,4.141,0.332,000`
- 与 `/wave/params_udp = [4.141, 0.333, 0.0]` **完全对应**
- 日志：`[wave][udp] enabled -> 192.168.30.151:1234`；`udp send failed` 计数 **0**
- 目标地址 `ping` 可达（0% 丢包）

**结论：UDP 正在以 1 Hz 稳定向外发送波要素。**

---

## 三、顺带发现并修复的两个缺陷

### 3.1 入站相机桥接从来没工作过（已修复）

现象：`roslaunch` 报 `Cannot locate node of type [udp_camera.py]`；同时 tcpdump 可见
相机 `10.168.1.197` 持续向本机 `10.168.1.101:1234` 推送（26 字节），但**无人监听**。

两个独立问题：

| 问题 | 修复 |
|---|---|
| `scripts/udp_camera.py` **缺可执行位**（`-rw-r--r--`）⇒ 节点根本没被启动 | `chmod +x` |
| 绑定地址默认 `192.168.100.51`，**本机不存在**（本机为 `192.168.1.101`/`10.168.1.101`）⇒ 即使启动也会 `bind()` 失败 | 默认改 `0.0.0.0`（监听全网卡） |

修复后实测：

```
[udp_camera_bridge] 正在监听 0.0.0.0:1234，发布到 /wave/image_name
/wave/image_name = "2026-11-25_09-44-13.66.jpg"   ← 相机图片名已成功入站
```

### 3.2 开机自检必然误报 ⚠（已修复）

`start_wave_livox.sh` 的健康自检原来 `wait_topic /wave/params`，但：

```
self.analyze_grid_enable = bool(rospy.get_param("~analyze_grid_enable", False))
```

默认 **False**，且 launch 未覆盖 ⇒ FFT 网格重构路径不跑 ⇒ `/wave/params`
`/wave/direction_spectrum` `/wave/heave` **设计上就不出数**（现行十口径方案走
探针/LSE 路径）。所以每次开机自检必定报 `✗ /wave/params 超时无输出` + `⚠ 存在异常`。

已改为 `wait_topic /wave/params_udp`（真正对外 UDP 发送的三个量）。
注：`/wave/params` 静默**不是故障**，是配置选择。

---

## 四、遗留观察（未改动，供决策）

1. **UDP `dir` 恒为 `000`**：`/wave/params_udp = [Tp, Hs, 0.0]`。CSV 里
   `lse_dir_deg` 中位有 101°、`grad_dir_deg` 172°、`probe_dir_deg` 29°，说明方向
   各口径都有值，但进 UDP 的 `dir` 是 0。需查 `_try_send_udp_from_snapshot` 里
   `dir` 的取值来源（疑似 `snap.dir_deg` 未被填充）。
2. **UDP `Tp` 波动大**：先后观测到 2.985 s 与 4.141 s，而 `pg_tp_spec_s` 中位 15.5 s、
   `lse_tp_s` 中位 18.6 s。UDP 取 `snap.tp_spec`（ZC 探针 rFFT），与探针谱/LSE
   差异明显，值得单独核对。
3. **桌面自启未装**：如需"登录桌面后自动起"可在 `deploy/install_desktop_autostart.sh`
   安装；与 systemd 二选一即可，同时开会互相抢 `11311`。

---

## 五、验证汇总

```
is-enabled            : enabled
is-active             : active (running)
SupplementaryGroups   : dialout
数据链话题            : 全部有数据（7/7）
Traceback             : 0
stage-b 错            : 0
udp send failed       : 0
UDP 外发              : $WAVE,4.141,0.332,000 @ 1.0 Hz -> 192.168.30.151:1234
入站图片名            : 2026-11-25_09-44-13.66.jpg
```
