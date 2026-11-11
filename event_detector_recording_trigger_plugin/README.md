# event_detector_recording_trigger_plugin

Action plugin for the ROS 2 [event detector framework](https://github.com/ika-rwth-aachen/event_detector) that detects events on buffered data and triggers rosbag recordings on one or more nodes running the [`event_detector_bag_recording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording) plugin.

See the [repository README](../README.md) for an overview, quick start, and installation instructions.

## Launch Files

### [`event_detector_recording_trigger_plugin.launch.py`](launch/event_detector_recording_trigger_plugin.launch.py)

Wraps the core `event_detector.launch.py` and loads this plugin.

| Argument | Default | Description |
| --- | --- | --- |
| `name` | `event_detector_recording_trigger_plugin` | node name |
| `namespace` | `""` | node namespace |
| `startup_state` | `None` | initial lifecycle state (1: unconfigured, 2: inactive, 3: active) |
| `params` | `<share>/event_detector_recording_trigger_plugin/config/params.yml` | path to parameter file |
| `log_level` | `info` | ROS logging level (debug, info, warn, error, fatal) |

## Analysis Rules

All rules in this plugin detect an event on the buffered data and then publish [`event_detector_bag_recording_msgs/msg/StartRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/StartRecording.msg) (and, on early stop, [`EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg)) messages that an [`event_detector_bag_recording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording) node consumes. Only topics previously buffered by that node can actually be recorded.

All rule parameters below are relative to the core event detector parameter [`rule_params.<RULE_NAME>.parameters`](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters). Core event detector topics and parameters are [documented here](https://github.com/ika-rwth-aachen/event_detector?tab=readme-ov-file#parameters).

- [`BagRecordingProximityRule`](#bagrecordingproximityrule)
- [`LidarObjectDetectionRule`](#lidarobjectdetectionrule)
- [`ShadowModeEvaluatorRule`](#shadowmodeevaluatorrule)

### BagRecordingProximityRule

Triggers a recording while two tracked poses stay within a configurable distance of each other. On every evaluation cycle, the rule computes the Euclidean distance between the latest [`geometry_msgs/msg/PoseStamped`](https://docs.ros2.org/latest/api/geometry_msgs/msg/PoseStamped.html) of each pair of `trigger_topics`. It starts a recording when the distance drops below `max_distance_to_start_recording` and stops it again when the distance exceeds `min_distance_to_end_recording`, when either pose disappears from the buffer, or after `max_duration`. Distances between poses given in different frames are currently not transformed.

#### Subscribed Topics

The poses listed in `trigger_topics` are buffered by the event detector (configure them under `client_params.<CLIENT_NAME>.data_type_params.geometry_msgs__PoseStamped.topics`).

| Topic | Type | Description |
| --- | --- | --- |
| `<end_recording_topic>` | [`event_detector_bag_recording_msgs/msg/EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg) | notification that a triggered recording ended early; the recording is removed from the rule's list of active recordings |

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `<start_recording_topic>` | [`event_detector_bag_recording_msgs/msg/StartRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/StartRecording.msg) | starts a recording of `record_topics` over `[now - lead_time, now - lead_time + max_duration]` |
| `<end_recording_topic>` | [`event_detector_bag_recording_msgs/msg/EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg) | stops a running recording when the actors move apart again |

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `trigger_topics` | `string[]` | `[]` (required) | topics carrying `PoseStamped` messages; the distance is evaluated for every pair of these topics |
| `record_topics` | `string[]` | `[]` (required) | topics that are recorded when a trigger event occurs |
| `max_distance_to_start_recording` | `double` | `40.0` | maximum distance (m) between two actors that starts a recording |
| `min_distance_to_end_recording` | `double` | `60.0` | minimum distance (m) between two actors that ends a recording; must be larger than `max_distance_to_start_recording` so a recording is not stopped immediately after it starts |
| `max_duration` | `double` | `15.0` | maximum recording duration (s), including the lead time |
| `lead_time` | `double` | `0.0` | duration (s) before the event to start recording, to capture pre-event context; may be negative to start recording only some time after the event |
| `start_recording_topic` | `string` | `~/start_recording` | topic on which `StartRecording` messages are published |
| `end_recording_topic` | `string` | `~/end_recording` | topic on which `EndRecording` messages are published and received |

### LidarObjectDetectionRule

Collects cross-vehicle training samples for lidar 3D object detection. On every evaluation cycle, the rule looks for pairs of vehicles (buffer clients providing both `perception_msgs/msg/EgoData` and `perception_msgs/msg/ObjectList`) whose rectangular lidar detection areas (`x_range` × `y_range`, centered on the vehicle) overlap by at least `min_detection_area`. For each such pair it fetches the latest ego data and object lists, keeps only objects that lie within the common detection area (covered by at least `min_object_coverage`), and matches the two object lists by 2D IoU. If the lists disagree - i.e. there is at least one object that is non-matching or only barely matching (`IoU < iou_matching_threshold`) - a recording is triggered so the point clouds and object lists of both vehicles are persisted for manual labeling. Set `collect_easy_samples` to also record frames in which the two lists agree.

This rule derives from `BagRecordingTriggerRule` and requests a fixed three second pre-trigger window from the target clients.

#### Subscribed Topics

Per vehicle, the event detector must buffer `perception_msgs__EgoData` and `perception_msgs__ObjectList` (configure them under `client_params.<CLIENT_NAME>.data_type_params`). Transforms are looked up from the buffered `/tf` and `/tf_static`.

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `<start_topics.<CLIENT>>` | [`event_detector_bag_recording_msgs/msg/StartRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/StartRecording.msg) | one message per target client, requesting a recording of `target_topics.<CLIENT>` over the last 3 s |
| `<stop_topics.<CLIENT>>` | [`event_detector_bag_recording_msgs/msg/EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg) | advertised for completeness; not published by this rule |

#### Parameters

Trigger targets are configured via the `BagRecordingTriggerRule` [base parameters](#base-parameters-bagrecordingtriggerrule).

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `max_delta_t` | `double` | `0.001` | maximum allowed timestamp spread (s) between the two ego-data and the two object-list messages of a pair |
| `x_range` | `double` | `80.0` | lidar detection range along the vehicle x-axis (m), base-link-centered |
| `y_range` | `double` | `56.0` | lidar detection range along the vehicle y-axis (m), base-link-centered |
| `min_detection_area` | `double` | `10.0` | minimum overlap area (m²) of two vehicles' detection zones for the pair to be considered |
| `min_object_coverage` | `double` | `0.5` | minimum fraction of an object's 2D footprint that must lie inside the common detection area for it to count as detectable |
| `iou_matching_threshold` | `double` | `0.75` | minimum 2D IoU for two objects to count as matching |
| `collect_easy_samples` | `bool` | `false` | also trigger a recording when the two object lists fully agree |

### ShadowModeEvaluatorRule

Compares the `perception_msgs/ObjectList`s of a baseline and a candidate object detection model running on the same sensor data and decides live whether a discrepancy justifies recording raw data. No ground truth or tracks are required. Every frame pair (header stamps within `stamp_tolerance`, identical by default) runs through three stages:

1. **Quantify**: class-agnostic Hungarian association on rotated BEV IoU; every object gets a TIDE-style discrepancy category (`AGREEMENT`, `LOCALIZATION`, `CLASSIFICATION`, `DUPLICATE_SPLIT`, `MERGE`, `BASELINE_ONLY`, `CANDIDATE_ONLY`); matched pairs get signed residuals (dx / dy in the object-list frame, longitudinal / lateral w.r.t. the baseline heading, dz, relative l/w/h, yaw, confidence). The frame score `D_t` is the fraction of non-agreement objects.
2. **Confirm**: M-of-N persistence of `BASELINE_ONLY` / `CANDIDATE_ONLY` / `CLASSIFICATION` objects (point vs. persistent local discrepancy); CUSUM on `discrepancy_score`, `baseline_only_rate` and the magnitude of the scene-wide mean translation offset `mean_offset` (systematic / common-mode discrepancy). The CUSUM reference is estimated during a warm-up phase or set statically.
3. **Decide**: `ACUTE` trigger for a newly confirmed persistent discrepancy, `SYSTEMATIC` trigger on a CUSUM alarm, optional `POINT` trigger for single-frame extremes; limited by a cooldown and a token-bucket recording budget.

A `shadow_mode_detection_eval_msgs/DetectionEvalMetrics` message is published on `metrics_topic` for every evaluated frame pair. It contains the frame metrics, all non-agreement objects (`ObjectDiscrepancy`), the trigger decisions incl. suppressed ones (`TriggerEvent`) and rolling-window statistics incl. CUSUM state.

The single scalar for the compared model pair is `window.total_discrepancy_rate`: the object-pooled discrepancy rate `1 - n_AGREEMENT / N` over all frames since the rule started, i.e. the share of all objects on which the two models do not agree. `N` is the total number of objects over these frames with each matched pair counted once (= sum over all categories, per frame `N_baseline + N_candidate - n_matched`), `n_AGREEMENT` the number of objects in category `AGREEMENT`. Unlike the frame-averaged `D_t`, it does not depend on how objects are distributed over frames (empty frames, sparse traffic) and is symmetric in baseline / candidate. `window_discrepancy_rate` is the same over the rolling window, `total_category_counts` gives the breakdown per category.

This rule derives from `BagRecordingTriggerRule` and requests a `past_buffer_duration` / `future_duration` window from the target clients.

#### Subscribed Topics

The event detector must buffer `perception_msgs__ObjectList` for the configured client on both `baseline_topic` and `candidate_topic` (configure them under `client_params.<CLIENT_NAME>.data_type_params.perception_msgs__ObjectList.topics`).

#### Published Topics

| Topic | Type | Description |
| --- | --- | --- |
| `<metrics_topic>` | `shadow_mode_detection_eval_msgs/msg/DetectionEvalMetrics` | per-frame and rolling-window discrepancy metrics, model metadata, and trigger decisions (incl. suppressed ones); published for every evaluated frame pair |
| `<start_topics.<CLIENT>>` | [`event_detector_bag_recording_msgs/msg/StartRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/StartRecording.msg) | one message per target client for every trigger not suppressed by cooldown or budget, requesting a recording of `target_topics.<CLIENT>` from `past_buffer_duration` before to `future_duration` after the trigger |
| `<stop_topics.<CLIENT>>` | [`event_detector_bag_recording_msgs/msg/EndRecording`](https://github.com/ika-rwth-aachen/event_detector_bag_recording_msgs/blob/main/event_detector_bag_recording_msgs/msg/EndRecording.msg) | advertised for completeness; not published by this rule |

#### Parameters

Trigger targets are configured via the `BagRecordingTriggerRule` [base parameters](#base-parameters-bagrecordingtriggerrule).

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `client_name` | `string` | `Ego` | event detector client that provides both object lists |
| `baseline_topic` / `candidate_topic` | `string` | `""` (required) | buffered topics of the baseline / candidate object list |
| `metrics_topic` | `string` | `~/detection_eval_metrics` | topic for `DetectionEvalMetrics` |
| `baseline_model_*` / `candidate_model_*` | `string` | `""` | model metadata (`name`, `version`, `checkpoint`, `description`) copied into every message |
| `stamp_tolerance` | `double` | `0.0` | maximum stamp difference (s) of a frame pair (0 = identical stamps) |
| `iou_fg` / `iou_bg` | `double` | `0.5` / `0.1` | BEV IoU thresholds: pairs below `iou_bg` are rejected; same-class pairs below `iou_fg` are `LOCALIZATION` |
| `persistence_m` / `persistence_n` / `persistence_gate` | `int` / `int` / `double` | `3` / `5` / `1.5` | a structural discrepancy is confirmed if observed in ≥ M of the last N frames (frame-to-frame gate in m) |
| `cusum_k` / `cusum_h` | `double` | `0.5` / `5.0` | CUSUM slack and alarm threshold in units of the reference standard deviation |
| `cusum_z_clip` | `double` | `2.5` | maximum standardized sample per frame (winsorized CUSUM); with the defaults, an alarm needs at least 3 elevated frames, so single outlier frames cannot raise a `SYSTEMATIC` trigger (0 = no clipping) |
| `reference_frames` | `int` | `600` | CUSUM warm-up length in frames (no `SYSTEMATIC` triggers during warm-up) |
| `reference_mu` / `reference_sigma` | `double[]` | `[]` | optional static CUSUM reference, 3 values each (`discrepancy_score`, `baseline_only_rate`, `mean_offset`); omit to use the warm-up |
| `point_threshold` | `double` | `0.0` | `D_t` threshold for `POINT` triggers (0 = disabled) |
| `budget_seconds_per_hour` | `double` | `300.0` | raw-data recording budget (s per hour, 0 = unlimited) |
| `trigger_cooldown` | `double` | `5.0` | minimum time (s) between two recordings |
| `past_buffer_duration` / `future_duration` | `double` | `3.0` / `0.0` | recording window (s) around the trigger |
| `aggregation_window_size` | `int` | `50` | number of frames of the rolling window statistics |

### Base parameters (`BagRecordingTriggerRule`)

`LidarObjectDetectionRule` and `ShadowModeEvaluatorRule` derive from `BagRecordingTriggerRule`, which publishes the recording triggers to a configurable set of target clients. This makes it possible to record on several `event_detector_bag_recording` nodes at once, e.g. one per vehicle.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `target_clients` | `string[]` | `[]` | names of the clients / nodes that recordings are triggered on |
| `start_topics.<CLIENT>` | `string` | `""` | `StartRecording` topic for the given target client |
| `stop_topics.<CLIENT>` | `string` | `""` | `EndRecording` topic for the given target client |
| `target_topics.<CLIENT>` | `string[]` | `[]` | topics to record on the given target client |
