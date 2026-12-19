"""Independent OpenCV display of the controller's RGB frames (no camera re-render)."""

import math

import numpy as np


_MARKER_COLORS = {
    "Cube top": (255, 70, 255),
    "Cube side": (135, 100, 255),
    "Slide": (255, 230, 50),
    "Slide aux": (255, 170, 55),
    "Place": (75, 255, 75),
}


class CameraPreview:
    def __init__(self, camera_name, servo_mode=None):
        self.title = f"RGB camera - {camera_name}"
        if servo_mode is not None:
            self.title += f" [{servo_mode.upper()}]"
        self.show_ibvs = servo_mode == 'ibvs'
        self.cv = None
        self.is_open = False

    def __enter__(self):
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("Install opencv-python or set vision.show_preview: false") from exc
        self.cv = cv2
        try:
            cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
        except cv2.error as exc:
            raise RuntimeError("OpenCV preview requires a GUI build (opencv-python, not headless) "
                               "and a desktop session; or set vision.show_preview: false") from exc
        self.is_open = True
        return self

    def show(self, rgb, markers, feedback=None, *, frame_time=None, fovy=None):
        if not self.is_open or rgb is None:
            return
        cv = self.cv
        # Pump HighGUI events before imshow so a user-closed window is not reopened.
        if (cv.waitKey(1) & 0xFF) == 27:
            self.close()
            return
        try:
            visible = cv.getWindowProperty(self.title, cv.WND_PROP_VISIBLE)
        except cv.error:
            self.close()  # Win32 may raise instead of returning -1 after a window closes.
            return
        if visible < 1:
            self.close()
            return
        cv.imshow(self.title, self.annotated_image(rgb, markers, feedback, frame_time=frame_time, fovy=fovy))

    def annotated_image(self, rgb, markers, feedback=None, *, frame_time=None, fovy=None):
        """Draw on a copy: annotations never enter the detector's RGB image."""
        cv = self.cv
        height, width = rgb.shape[:2]
        footer = 138 if self.show_ibvs else 65
        frame = cv.copyMakeBorder(cv.cvtColor(rgb, cv.COLOR_RGB2BGR), 0, footer, 0,
                                  max(0, 576 - width), cv.BORDER_CONSTANT, value=(22, 22, 22))
        image = frame[:height, :width]
        for i, marker in enumerate(markers):
            color = _MARKER_COLORS[marker.name]
            status = "USED" if marker.used else "DECODED"
            color = color if marker.used else (190, 190, 190)
            corners = np.rint(marker.corners).astype(np.int32)
            cv.polylines(image, [corners], True, color, 2 if marker.used else 1, cv.LINE_AA)
            # Mark corner 0 so the decoded corner ordering is visible to the user.
            cv.circle(image, tuple(corners[0]), 3, color, -1, cv.LINE_AA)
            cv.putText(image, f'#{marker.tag_id}', tuple(corners[0] + [4, -5]),
                       cv.FONT_HERSHEY_SIMPLEX, .43, color, 1, cv.LINE_AA)
            cv.putText(frame, f"#{marker.tag_id} {marker.name}: {status}",
                       (8 + (i % 3) * 192, height + 17 + (i // 3) * 19),
                       cv.FONT_HERSHEY_SIMPLEX, .44, color, 1, cv.LINE_AA)
        legend = 'ArUco: USED in tracking / DECODED only' if markers else 'ArUco: no known tag decoded'
        cv.putText(frame, legend, (8, height + 56), cv.FONT_HERSHEY_SIMPLEX, .41,
                   (224, 224, 224), 1, cv.LINE_AA)
        if self.show_ibvs:
            self._annotate_ibvs(frame, image, feedback, frame_time, fovy)
        return frame

    def _annotate_ibvs(self, frame, image, feedback, frame_time, fovy):
        cv = self.cv
        height, width = image.shape[:2]
        cv.line(frame, (0, height + 64), (frame.shape[1] - 1, height + 64), (80, 80, 80), 1)

        def text(label, row, scale=.45):
            cv.putText(frame, label, (8, height + row), cv.FONT_HERSHEY_SIMPLEX,
                       scale, (235, 235, 235), 1, cv.LINE_AA)

        if feedback is None:
            text('IBVS: no active feature', 86)
            return

        f = height / (2 * math.tan(math.radians(fovy) / 2))

        def pixel(feature):
            x, y = feature[:2]
            return int(round(f*x + (width - 1)/2)), int(round(f*y + (height - 1)/2))

        def inside(p):
            return 0 <= p[0] < width and 0 <= p[1] < height

        current = [pixel(corner) for corner in feedback.current]
        desired = [pixel(corner) for corner in feedback.desired]
        fresh = feedback.observation.time == frame_time
        current_color = (255, 255, 255) if fresh else (40, 170, 255)
        desired_color = (255, 255, 65)
        shape = cv.MARKER_DIAMOND if fresh else cv.MARKER_SQUARE
        for points, color in ((current, current_color), (desired, desired_color)):
            for p, q in zip(points, points[1:] + points[:1]):
                if inside(p) and inside(q):
                    cv.line(image, p, q, color, 1, cv.LINE_AA)
        for p, goal in zip(current, desired):
            if inside(p) and inside(goal) and math.dist(p, goal) >= 10:
                cv.arrowedLine(image, p, goal, (15, 15, 15), 2, cv.LINE_AA, tipLength=.12)
                cv.arrowedLine(image, p, goal, current_color, 1, cv.LINE_AA, tipLength=.12)
            if inside(p):
                cv.drawMarker(image, p, (15, 15, 15), shape, 12, 3, cv.LINE_AA)
                cv.drawMarker(image, p, current_color, shape, 12, 1, cv.LINE_AA)
            if inside(goal):
                cv.drawMarker(image, goal, (15, 15, 15), cv.MARKER_CROSS, 8, 3, cv.LINE_AA)
                cv.drawMarker(image, goal, desired_color, cv.MARKER_CROSS, 8, 1, cv.LINE_AA)

        def scale(corners):
            return sum(math.dist(p, q) for p, q in zip(corners, corners[1:] + corners[:1])) / 4

        status = 'measured' if fresh else 'predicted (old frame)'
        rms = f * math.sqrt((feedback.error ** 2).sum() / 4)
        text(f'IBVS: {feedback.observation.marker} / {status}', 83)
        text(f'4-corner RMS {rms:.1f} px    size {scale(current):.1f} / {scale(desired):.1f} px', 103, .41)
        shape_name = 'Diamond' if fresh else 'Square'
        suffix = '   (some off-screen)' if not all(map(inside, current + desired)) else ''
        text(f'{shape_name}: current     Cross: goal{suffix}', 123, .42)

    def close(self):
        if self.is_open:
            self.is_open = False
            try:
                self.cv.destroyWindow(self.title)
            except self.cv.error:
                pass  # May already have been closed by the user.

    def __exit__(self, *_):
        self.close()
