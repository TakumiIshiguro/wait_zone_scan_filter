# wait_zone_scan_filter

Nav2 の BinaryFilter の待機範囲 (マスク) を使って、scan を「止まる物」と「避ける物」に分ける ROS 2 (Humble) のノード。
待機範囲の中にいる人などの背の高い物では、コストマップで避けずに collision_monitor で止まり、
低い物や範囲の外の物は今までどおり避けるために使う。

## 動き

| 出力 | 中身 | 使う側 |
|---|---|---|
| `/stop_scan` | `/high_scan` のうち、点が待機範囲の中にあるビームだけ (ほかは inf) | collision_monitor の PolygonStop |
| `/avoid_scan` | `/low_scan` から、`/stop_scan` の点の `match_radius` 以内の点を inf にしたもの | コストマップの obstacle_layer (`inf_is_valid: true`) |

- 範囲の判定はロボットの位置ではなく点の位置で行う (範囲の外から見えた、範囲の中の人も避けずに止まる)。
- マスクを受け取っていないときは、`/avoid_scan` = `/low_scan`、`/stop_scan` は全て inf。
- BinaryFilter の escape 中 (ロボットが範囲の中にいるのに `/binary_state` が `escape_detect_time` 以上 false) は分けずに通し、
  置いたままの背の高い物をコストマップで避けて抜けられるようにする。ロボットがその範囲を出るまで通し続ける。
- `/high_scan` と `/low_scan` の時刻が `high_scan_timeout` 以上離れているときや、TF が取れないときは、`/low_scan` をそのまま通す。

## 起動

Nav2 と一緒に使うときは、Nav2 の launch で起動し、パラメータは Nav2 のパラメータファイルに `wait_zone_scan_filter:` の節を書く。

```python
Node(package='wait_zone_scan_filter', executable='wait_zone_scan_filter', name='wait_zone_scan_filter',
     parameters=[params_file])
```

単体で起動する場合 (既定のパラメータ: `config/wait_zone_scan_filter.yaml`):

```bash
ros2 launch wait_zone_scan_filter wait_zone_scan_filter.launch.py [params_file:=...] [use_sim_time:=true]
```

コンポーネント (`wait_zone_scan_filter::WaitZoneScanFilter`) としてコンテナに読み込むこともできる。

## パラメータ

| 名前 | 既定 | 内容 |
|---|---|---|
| `low_scan_topic` | `/low_scan` | 低い物も映る scan |
| `high_scan_topic` | `/high_scan` | 背の高い物だけが映る scan |
| `mask_topic` | `/binary_filter_mask` | 待機範囲のマスク (`nav_msgs/OccupancyGrid`、transient_local) |
| `binary_state_topic` | `/binary_state` | BinaryFilter の状態 (`std_msgs/Bool`、transient_local) |
| `avoid_scan_topic` | `/avoid_scan` | 出力: 避ける物 |
| `stop_scan_topic` | `/stop_scan` | 出力: 止まる物 |
| `global_frame` | `map` | マスクの座標系 |
| `robot_frame` | `base_link` | ロボットの座標系 (escape の判定に使う) |
| `mask_threshold` | 50.0 | マスクの値がこれより大きい格子が範囲の中 (BinaryFilter の `flip_threshold` と同じ) |
| `match_radius` | 0.35 | `/stop_scan` の点からこの距離 [m] 以内の `/low_scan` の点を除く |
| `high_scan_timeout` | 0.3 | `/low_scan` と時刻がこれ以上 [s] 離れた `/high_scan` は使わない |
| `escape_detect_time` | 0.5 | 範囲の中で `/binary_state` が false のまま、この時間 [s] で escape とみなす |

QoS: scan の入力は SensorDataQoS、出力は reliable (depth 10)。
