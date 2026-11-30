import time

from face_recognition_msgr.msg import Face, FaceArray
from face_recognition_msgr.srv import Enroll
from yolo11_common.base_node import Yolo11Node, run

from face_recognition.gallery import Gallery, valid_name


class FaceRecognitionNode(Yolo11Node):
    """YOLO11 face detector -> crop -> YOLO11 embedding -> cosine match to gallery.

    Ultralytics does not ship face weights: pass a YOLO11 face model via `model`.
    Embeddings come from `embed_model` (default: a YOLO11 classifier) via model.embed().
    Service face/enroll stores the largest face of the last frame under a name.
    """

    def __init__(self):
        super().__init__('face_recognition_node', 'yolo26s-face.pt')
        self.declare_parameter('embed_model', 'yolo26n-cls.pt')
        self.declare_parameter('gallery_dir', '')
        self.declare_parameter('threshold', 0.6)
        self.declare_parameter('publish_embedding', True)    # BT ExtractFaceFeature needs it
        self.declare_parameter('enroll_max_age_sec', 2.0)
        self.declare_parameter('arm_image_topic', '')        # the arm camera (OAK, mounted upside down): face/enroll_arm uses it while the arm is tilted up at the guest
        self.declare_parameter('arm_image_rotate', 180)
        self.declare_parameter('arm_rate_hz', 3.0)
        from ultralytics import YOLO
        self.embedder = YOLO(self.get_parameter('embed_model').value)
        self.gallery = Gallery(self.get_parameter('gallery_dir').value)
        self.threshold = self.get_parameter('threshold').value
        self.pub_emb = self.get_parameter('publish_embedding').value
        self.last = None          # (monotonic time, embedding) of the largest face
        self.last_arm, self._arm_t = None, 0.0     # the same from the arm camera
        self.pub = self.create_publisher(FaceArray, 'faces', 10)
        self.create_service(Enroll, 'face/enroll', self._on_enroll)
        self.create_service(Enroll, 'face/enroll_arm', lambda req, res: self._on_enroll(req, res, arm=True))
        self.arm_pub = self.create_publisher(FaceArray, 'faces_arm', 1)     # face boxes of the arm camera (upright picture): DescribeAttributes source=arm crops the head with them
        if self.get_parameter('arm_image_topic').value:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            self.create_subscription(Image, self.get_parameter('arm_image_topic').value, self._on_arm_image, qos_profile_sensor_data)
        self.get_logger().info(f'Gallery: {len(self.gallery.names)} identities')

    def embed(self, crop):
        return self.embedder.embed(crop, verbose=False)[0].cpu().numpy()

    def _on_arm_image(self, msg):
        """Largest face of the arm camera (turned upright), at most arm_rate_hz: only to enroll from it."""
        now = time.monotonic()
        if now - self._arm_t < 1.0 / self.get_parameter('arm_rate_hz').value:
            return
        self._arm_t = now
        from yolo11_common.base_node import image_to_bgr, rotate_frame
        try:
            frame = rotate_frame(image_to_bgr(msg), self.get_parameter('arm_image_rotate').value)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        boxes = self.model.predict(frame, conf=self.conf, device=self.device, verbose=False)[0].boxes
        out = FaceArray()
        out.header = msg.header
        out.image_height, out.image_width = frame.shape[:2]
        for b in boxes:
            x1, y1, x2, y2 = (float(v) for v in b.xyxy[0])
            out.faces.append(Face(confidence=float(b.conf), x_min=x1, y_min=y1, x_max=x2, y_max=y2, identity='unknown'))
        self.arm_pub.publish(out)
        best = max(boxes, key=lambda b: float((b.xyxy[0][2] - b.xyxy[0][0]) * (b.xyxy[0][3] - b.xyxy[0][1])), default=None)
        if best is None:
            return
        x1, y1, x2, y2 = (int(v) for v in best.xyxy[0])
        crop = frame[max(0, y1):y2, max(0, x1):x2]
        if crop.size:
            self.last_arm = (now, self.embed(crop))

    def _on_enroll(self, req, res, arm=False):
        if not valid_name(req.name):
            res.ok, res.message = False, 'invalid name: use 1-40 of A-Z a-z 0-9 _ - (not "unknown")'
            return res
        last = self.last_arm if arm else self.last
        if last is None or (time.monotonic() - last[0]
                            > self.get_parameter('enroll_max_age_sec').value):
            res.ok, res.message = False, 'no face seen in the last frames' + (' of the arm camera' if arm else '')
            return res
        try:
            self.gallery.add(req.name, last[1])
        except (ValueError, OSError) as e:
            res.ok, res.message = False, str(e)
            return res
        res.ok, res.message = True, f'enrolled {req.name} ({len(self.gallery.names)} identities)'
        self.get_logger().info(res.message)
        return res

    def process(self, frame, header):
        import cv2
        result = self.model.predict(frame, conf=self.conf, device=self.device,
                                    verbose=False)[0]
        out = FaceArray()
        out.header = header
        h, w = frame.shape[:2]
        out.image_height, out.image_width = h, w
        annotated = result.plot(labels=False)      # our own identity label below; the built-in one sits on top of it
        biggest, biggest_emb = 0.0, None
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
            f = Face(confidence=float(box.conf), x_min=x1, y_min=y1, x_max=x2, y_max=y2,
                     identity='unknown')
            crop = frame[max(0, int(y1)):int(y2), max(0, int(x1)):int(x2)]
            if crop.size:
                emb = self.embed(crop)
                f.identity, f.similarity = self.gallery.match(emb, self.threshold)
                if self.pub_emb:
                    f.embedding = [float(v) for v in emb]
                if (x2 - x1) * (y2 - y1) > biggest:
                    biggest, biggest_emb = (x2 - x1) * (y2 - y1), emb
                label = f'{f.identity} {f.similarity:.2f}'
                pos = (max(0, int(x1)), min(h - 6, int(y2) + 20))     # below the box: never hidden by it
                col = (0, 255, 0) if f.identity != 'unknown' else (0, 200, 255)
                cv2.putText(annotated, label, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4)
                cv2.putText(annotated, label, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
            out.faces.append(f)
        if biggest_emb is not None:
            self.last = (time.monotonic(), biggest_emb)
        self.pub.publish(out)
        return annotated


def main(args=None):
    run(FaceRecognitionNode, args)


if __name__ == '__main__':
    main()
