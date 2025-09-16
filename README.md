# ARRnet_obstacle_avoidance_test (Nav2-Agnostic Test Tool)

Drive a robot forward at a constant speed and **stop the instant a front sensor reports any point** inside a rectangular “tripwire” polygon in `base_link`.  
Designed for **quick stopping-distance tests** without modifying your existing Nav2 setup. Includes **auto-QoS**, **start-clear hysteresis**, and **CSV logging** of time-to-stop and distance.

---

## Features

- ✅ Works alongside Nav2 (no BT or params changed)
- ✅ Uses **LaserScan _or_ PointCloud2** (auto QoS: BestEffort/Reliable)
- ✅ **Tripwire polygon** in `base_link` (rectangular)
- ✅ **Hysteresis & clear-on-start**: won’t move until the area is clear for a dwell time; avoids instant retrigger on reruns
- ✅ **CSV logging**: `t_trigger`, `t_stop`, `dt_stop`, and `dist_stop` (from `/odom`)
- ✅ **Odom auto-detect** or explicit topic; **fallback logging** if odom is absent (time only)
- ✅ Publishes **Twist** to one or more topics (e.g. `/cmd_vel`, `/cmd_vel_teleop`)

---

## Requirements

- ROS 2 **Humble** (tested)
- Python 3.10+
- Packages:
  - `rclpy`, `tf2_ros`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`
  - `sensor_msgs_py` (for PointCloud2 decoding). Install if missing:
    ```bash
    sudo apt install ros-humble-sensor-msgs-py
    ```

---

## Files

- `forward_until_obstacle_logger_hysteresis.py` — main node (auto-QoS + hysteresis + CSV)
- (optional variants you may have):  
  - simple auto-QoS version  
  - auto-QoS + CSV version without hysteresis

> Use the logger+hysteresis file for production tests unless you have a reason not to.

---

## How it works (short)

1. Subscribes to **front lidar** (`LaserScan` or `PointCloud2`).  
2. Waits until a **release (smaller) polygon** is clear for `clear_dwell_s` seconds (and after an `arming_delay_s`).  
3. Publishes forward **Twist** at `speed_mps` until any return enters the **stop polygon** → publishes zero.  
4. Watches `/odom` to detect **full stop** (velocity below `v_stop_threshold` for `stop_dwell_s`) and logs:
   - **time to stop** (`dt_stop`)
   - **distance traveled** from trigger → stop (`dist_stop`)  
   If odom is missing, logs a **fallback** row (time only).

---

## Run it

```bash
python3 forward_until_obstacle_logger_hysteresis.py --ros-args \
  -p front_topic:=/front_lidar/points -p front_type:=cloud \
  -p base_frame:=base_link -p assume_in_base:=true \
  -p cmd_vel_topics:=/cmd_vel \
  -p speed_mps:=1.0 -p max_run_time_s:=60.0 \
  -p arming_delay_s:=0.5 \
  -p poly_xmin:=0.20 -p poly_xmax:=0.80 -p poly_ymin:=-0.25 -p poly_ymax:=0.25 \
  -p release_margin_m:=0.05 -p require_clear_on_start:=true -p clear_dwell_s:=0.5 \
  -p odom_topic:=auto -p v_stop_threshold:=0.03 -p stop_dwell_s:=0.20 \
  -p csv_path:=stop_metrics.csv
```

- The above assumes a **PointCloud2** front lidar at `/front_lidar/points`.  
  For LaserScan, set `-p front_type:=scan` and `-p front_topic:=/scan` (or your topic).
- `odom_topic:=auto` tries common odom topics; set your exact topic if needed.

---

## Parameters

### Sensor & frames
| Param | Type | Default | Description |
|---|---|---:|---|
| `front_topic` | string | `/front_lidar/points` | Lidar topic (`PointCloud2` or `LaserScan`) |
| `front_type` | string | `''` | `'cloud'` or `'scan'`; auto-guessed if empty |
| `base_frame` | string | `base_link` | Frame for polygons |
| `assume_in_base` | bool | `true` | If true, treats sensor points as already in `base_link` (no TF needed) |

### Motion & output
| Param | Type | Default | Description |
|---|---|---:|---|
| `cmd_vel_topics` | string | `/cmd_vel` | Comma-separated output topics for `Twist` |
| `speed_mps` | double | `1.0` | Forward linear speed (m/s) |
| `max_run_time_s` | double | `60.0` | Safety cap on run time |
| `pub_rate_hz` | double | `20.0` | Publish rate |
| `stop_hold_s` | double | `0.5` | How long to keep publishing zeros after stopping |
| `arming_delay_s` | double | `0.5` | Ignore sensor for the first N seconds (startup wobble) |

### Tripwire polygons (in `base_link`)
| Param | Type | Default | Description |
|---|---|---:|---|
| `poly_xmin` | double | `0.20` | Stop rect min X |
| `poly_xmax` | double | `0.80` | Stop rect max X |
| `poly_ymin` | double | `-0.25` | Stop rect min Y |
| `poly_ymax` | double | `0.25` | Stop rect max Y |
| `release_margin_m` | double | `0.05` | Release rect is stop rect **inset** by this margin on all sides |
| `require_clear_on_start` | bool | `true` | Require release rect to be clear before starting |
| `clear_dwell_s` | double | `0.5` | Time the release rect must remain clear to arm |

### Logging
| Param | Type | Default | Description |
|---|---|---:|---|
| `odom_topic` | string | `auto` | Odom topic; `auto` tries several common topics |
| `v_stop_threshold` | double | `0.03` | Considered “stopped” if speed < threshold (m/s) |
| `stop_dwell_s` | double | `0.20` | Must stay below threshold this long |
| `csv_path` | string | `/tmp/stop_metrics.csv` | Output CSV path (absolute or relative) |

---

## CSV Output

Each **stop event** appends one row:

| Column | Meaning |
|---|---|
| `stamp_wall` | Wall clock (epoch seconds) when written |
| `front_topic`,`front_type` | Sensor info |
| `t_trigger` | Monotonic time when obstacle first entered stop polygon |
| `t_stop` | Monotonic time when stop confirmed |
| `dt_stop` | `t_stop - t_trigger` (s) |
| `dist_stop` | Odom distance from trigger → stop (m). `nan` in fallback mode |
| `speed_cmd` | Commanded speed (m/s) |
| `v_stop_threshold`,`stop_dwell` | Stop detection params |
| `poly_*` | Polygon bounds |
| `base_frame`,`odom_topic` | Frames/topics used |
| `stop_mode` | `odom` (normal) or `fallback` (no odom; time only) |

Quick peek:
```bash
tail -n +1 stop_metrics.csv
```

---

## Examples

**PointCloud2, single output, odom auto:**
```bash
python3 forward_until_obstacle_logger_hysteresis.py --ros-args \
  -p front_topic:=/front_lidar/points -p front_type:=cloud \
  -p cmd_vel_topics:=/cmd_vel -p speed_mps:=0.8 \
  -p csv_path:=/tmp/stop_metrics.csv
```

**LaserScan with explicit odom:**
```bash
python3 forward_until_obstacle_logger_hysteresis.py --ros-args \
  -p front_topic:=/scan -p front_type:=scan \
  -p odom_topic:=/diff_drive_controller/odom \
  -p cmd_vel_topics:=/cmd_vel
```

**Two mux inputs (comma-separated):**
```bash
-p cmd_vel_topics:=/preempt_teleop,/cmd_vel_teleop
```

---

## Troubleshooting

- **CSV stays empty**  
  - Make sure an odom topic exists (`ros2 topic list | grep odom`).  
  - Use `-p odom_topic:=auto` or set your exact odom topic.  
  - If you don’t have odom, a **fallback** row is still written (time only) once the node has been publishing zeros long enough. Check `stop_mode` column.
- **Stops instantly on rerun**  
  The obstacle is already inside the stop polygon at startup. Keep `require_clear_on_start:=true` and `clear_dwell_s>0`. Increase `release_margin_m` or shrink the stop polygon.
- **Robot doesn’t move**  
  Something else is writing zeros to your mux output (e.g., collision monitor, velocity smoother, e-stop, speed limiter). Echo `/cmd_vel` and other mux inputs to confirm. You can publish to a **different** input (e.g., `/cmd_vel_teleop`) and set your `twist_mux` priorities accordingly for the test.
- **No sensor data / “No recent FRONT data”**  
  Check the topic and QoS. This node auto-peeks publisher QoS; ensure the topic name and type (`cloud` vs `scan`) are correct. For PointCloud2 decode errors, install `ros-humble-sensor-msgs-py`.

---

## Safety

- Keep people clear. The node **commands motion** directly to your mux inputs.  
- Use conservative speeds and polygons.  
- Prefer a safe test area and a ready e-stop.

---

## License

Add your preferred license (e.g., Apache-2.0 / MIT).

---

## Acknowledgements

Built to be **Nav2-agnostic** and minimally invasive—so you can measure pure stop behavior without touching your running BT or planners.
