from std_msgs.msg import Header

from dofbot_perception.detections import to_detection_array


def test_box_to_centre_and_size_keeps_header():
    h = Header(frame_id="camera_link")
    h.stamp.sec = 42
    out = to_detection_array(h, [(100, 50, 300, 250)], [0.87], [46.0], {46: "banana"})
    assert out.header.stamp.sec == 42 and len(out.detections) == 1
    d = out.detections[0]
    assert (d.bbox.center.position.x, d.bbox.center.position.y) == (200.0, 150.0)
    assert (d.bbox.size_x, d.bbox.size_y) == (200.0, 200.0)
    assert d.results[0].hypothesis.class_id == "banana"
    assert abs(d.results[0].hypothesis.score - 0.87) < 1e-6


def test_no_boxes_is_empty_array():
    assert to_detection_array(Header(), [], [], [], {}).detections == []
