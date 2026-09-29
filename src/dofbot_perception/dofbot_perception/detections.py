"""YOLO results -> vision_msgs, kept free of torch so it can be unit-tested without a GPU."""
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


def to_detection_array(header, boxes_xyxy, confs, class_ids, names):
    """boxes_xyxy: [(x1, y1, x2, y2)] pixels; names: {class_id: label}. Pixel centre + size per box."""
    out = Detection2DArray(header=header)
    for (x1, y1, x2, y2), conf, cid in zip(boxes_xyxy, confs, class_ids):
        d = Detection2D(header=header)
        d.bbox.center.position.x = (x1 + x2) / 2.0
        d.bbox.center.position.y = (y1 + y2) / 2.0
        d.bbox.size_x = float(x2 - x1)
        d.bbox.size_y = float(y2 - y1)
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id = names[int(cid)]
        h.hypothesis.score = float(conf)
        d.results.append(h)
        out.detections.append(d)
    return out
