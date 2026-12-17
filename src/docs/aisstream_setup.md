# AISStream 船位记录配置

目标船：**CM SHANG HAI**，IMO 1052098，MMSI 477306800。
AIS 坐标为 WGS84 十进制度；SOG 单位为 knots，COG 单位为度。

## API key

工作区不保存 API key。AISStream 要求账号 key；在运行 wave 节点的同一用户下创建本地私密文件：

```bash
install -d -m 700 ~/.config/wave
umask 077
printf '%s\n' 'YOUR_AISSTREAM_KEY' > ~/.config/wave/aisstream_api_key
chmod 600 ~/.config/wave/aisstream_api_key
```

把 `YOUR_AISSTREAM_KEY` 替换成 AISStream 账户页面生成的 key。不要把真实 key 写进 launch、仓库或聊天记录。bridge 会拒绝 group/other 可读的 key 文件。若 systemd 服务以不同用户运行，需要把同一文件放到该服务用户的 home 下。

## ROS 话题

`wave_aisstream_bridge.py` 连接 `wss://stream.aisstream.io/v0/stream`，只订阅 MMSI `477306800` 的 `PositionReport`，以 permessage-deflate 压缩，发布：

`/wave/ais_target` (`std_msgs/Float64MultiArray`)，layout:

```text
mmsi,latitude_deg,longitude_deg,sog_kn,cog_deg,received_epoch_sec,ais_second
```

AIS 的 `Timestamp` 是 UTC 分钟内秒数，不是 Unix epoch；`received_epoch_sec` 是本机收到该报告的墙钟时间，CSV 用它计算报告年龄。

## CSV 字段

`wave_estimators_YYYYMMDD_HHMM_partNNN.csv` 尾部增加：

- `ais_mmsi`
- `ais_latitude_deg`, `ais_longitude_deg`
- `ais_sog_kn`, `ais_cog_deg`
- `ais_received_epoch_sec`, `ais_age_sec`
- `ais_valid`（1=fix 在 `ais_fresh_timeout_sec` 内；0=未收到/已过期）

无数据时坐标、速度和接收时间为 NaN，age 为 -1，valid 为 0。过期时保留最后值供诊断，但 valid=0 且 age 持续增长，不应当作实时值。

## 运行条件与限制

- ROS launch 参数 `aisstream_enable` 默认 true；没有 key 时 bridge 警告后退出，波浪处理和 CSV 仍正常运行。
- 当前开发机未配置 key，因此还不能验证真实 AIS 位置/航速，只能验证解析、过滤、stale 标记和无 key 行为。
- AIS 更新率由船载 transponder/接收网络决定，不保证每秒有新报告；CSV 是 1 Hz 的 latest-fix 快照。
- AIS 数据可能延迟或缺报；查看 `ais_age_sec` 与 `ais_valid` 判断新鲜度。
