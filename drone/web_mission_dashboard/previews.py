"""Small, display-only samples in sensor coordinates. Never used for navigation."""
from camera_jpeg import Frame
import math
import struct


def cloud(msg):
    w, h, step = msg.width, msg.height, msg.point_step
    fields = {f.name:f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    if not all(k in fields and 0 <= fields[k] <= step-4 for k in "xyz"):
        raise ValueError("點雲需要 FLOAT32 XYZ")
    if msg.row_step < w*step or len(msg.data) < h*msg.row_step:
        raise ValueError("點雲尺寸錯誤")
    unpack = struct.Struct(">f" if msg.is_bigendian else "<f").unpack_from
    points = []
    for i in range(0, w*h, max(1, math.ceil(w*h/600))):
        start = i//w*msg.row_step + i%w*step
        p = [unpack(msg.data, start+fields[k])[0] for k in "xyz"]
        if all(map(math.isfinite, p)):
            points.append([round(v, 3) for v in p])
    return dict(points=points)


def preview(key, msg):
    try:
        if key in ("camera", "depth"):
            return Frame(msg)
        if key == "cloud":
            return cloud(msg)
        if key == "scan":
            points = []
            for i in range(0, len(msg.ranges), max(1, math.ceil(len(msg.ranges)/720))):
                r = msg.ranges[i]
                a = msg.angle_min + i*msg.angle_increment
                if math.isfinite(r) and math.isfinite(a) and msg.range_min <= r <= msg.range_max:
                    points.append([round(r*math.cos(a), 3), round(r*math.sin(a), 3)])
            return dict(points=points)
        if key == "imu":
            a = msg.linear_acceleration
            if all(map(math.isfinite, [a.x, a.y, a.z])) and msg.linear_acceleration_covariance[0] != -1:
                return dict(acc=[round(v, 3) for v in (a.x, a.y, a.z)])
            raise ValueError("無有效加速度")
        if key == "map":
            return dict(text=f"{msg.info.width} × {msg.info.height} · {msg.info.resolution:.3f} m")
        if key == "diagnostics":
            return dict(text=f"{len(msg.status)} 筆 · {sum(s.level != bytes([0]) for s in msg.status)} 筆異常")
    except ValueError as exc:
        return {"error": str(exc)}
