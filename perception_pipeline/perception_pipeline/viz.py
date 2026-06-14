"""RViz MarkerArray helpers.

vision_msgs/Detection2DArray does not render natively in RViz, so we publish:
  * one image-plane marker (LINE_STRIP rectangle) per detection, and
  * one large status marker (coloured TEXT) reflecting GO / STOP / FAILSAFE.

Markers live in the camera's image frame using pixel-ish coordinates scaled
down; this is for quick visual confirmation, not metric accuracy. For a real
3D pipeline you would back-project with depth and publish in the base frame.
"""

from visualization_msgs.msg import Marker, MarkerArray


_STATE_COLORS = {
    "GO":       (0.0, 0.8, 0.0),
    "STOP":     (0.9, 0.0, 0.0),
    "FAILSAFE": (0.95, 0.55, 0.0),
}


def detection_markers(detections, header, scale=0.005):
    """One rectangle marker per detection. `detections` is the list produced by
    the detector node: dicts with x1,y1,x2,y2 (pixels) and label."""
    arr = MarkerArray()
    for i, d in enumerate(detections):
        m = Marker()
        m.header = header
        m.ns = "detections"
        m.id = i
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.02
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.6, 1.0, 1.0
        x1, y1, x2, y2 = (d["x1"] * scale, -d["y1"] * scale,
                          d["x2"] * scale, -d["y2"] * scale)
        from geometry_msgs.msg import Point
        corners = [(x1, y1), (x2, y1), (x2, y2), (x1, y2), (x1, y1)]
        for cx, cy in corners:
            p = Point(); p.x = cx; p.y = cy; p.z = 0.0
            m.points.append(p)
        arr.markers.append(m)
    return arr


def status_marker(state: str, header):
    m = Marker()
    m.header = header
    m.ns = "safety_state"
    m.id = 9999
    m.type = Marker.TEXT_VIEW_FACING
    m.action = Marker.ADD
    m.pose.position.x = 0.0
    m.pose.position.y = 1.0
    m.pose.position.z = 0.0
    m.scale.z = 0.4
    r, g, b = _STATE_COLORS.get(state, (1.0, 1.0, 1.0))
    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
    m.text = state
    return m
