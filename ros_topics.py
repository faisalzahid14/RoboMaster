"""Resolve sensor topic names from the connected ROS graph without guessing."""
import json
import time
from pathlib import Path


TYPES = {"odom": "nav_msgs/msg/Odometry", "image": "sensor_msgs/msg/Image",
         "camera_info": "sensor_msgs/msg/CameraInfo", "range": "sensor_msgs/msg/Range"}


def select_topics(cfg, graph):
    """Keep exact configured topics; resolve a unique alternative by message type."""
    out = dict(cfg["topics"])
    unresolved = {}
    graph = dict(graph)
    for key, typ in TYPES.items():
        candidates = [name for name, types in graph.items() if typ in types]
        if typ in graph.get(out[key], []):
            continue
        if key == "image":
            raw = [n for n in candidates if n.endswith(("/image_color", "/image_raw"))]
            candidates = raw or candidates
        if len(candidates) == 1:
            out[key] = candidates[0]
        else:
            unresolved[key] = candidates
    # Command topic is never guessed from arbitrary Twist publishers. If a
    # unique standard cmd_vel exists, it may include the driver's namespace.
    candidates = [n for n, ts in graph.items() if n.endswith("/cmd_vel") and "geometry_msgs/msg/Twist" in ts]
    if out["cmd_vel"] not in graph and len(candidates) == 1:
        out["cmd_vel"] = candidates[0]
    return out, unresolved


def resolve_topics(node, cfg, config_path):
    import rclpy
    deadline = time.monotonic()+2.0
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    topics, unresolved = select_topics(cfg, node.get_topic_names_and_types())
    if unresolved:
        message = "Required topics missing or ambiguous: "+json.dumps(unresolved)
        raise RuntimeError(message+". Check Terminal 1 and edit topics in config.json; no movement is started.")
    if topics != cfg["topics"]:
        cfg["topics"] = topics
        cfg["setup_measured"] = False
        Path(config_path).write_text(json.dumps(cfg, indent=2)+"\n")
    node.get_logger().info("Sensor topics: "+json.dumps(topics))
    return cfg
