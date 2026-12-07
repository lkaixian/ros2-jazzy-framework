import json
import os

from object_detection_msgr.msg import Object, ObjectArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from yolo11_common.base_node import load_yolo, run, Yolo11Node


class ObjectDetectionNode(Yolo11Node):
    def __init__(self):
        super().__init__('object_detection_node', 'yolo26s.pt')
        self.pub = self.create_publisher(ObjectArray, 'objects', 10)
        if os.environ.get('OBJECT_CONF'):      # per task: tools/start.sh sets it for the luggage tasks (a paper bag scores 0.3 as 'laptop', below the default 0.4)
            self.conf = float(os.environ['OBJECT_CONF'])
            self.get_logger().info(f'confidence threshold {self.conf} (OBJECT_CONF)')
        if os.environ.get('OBJECT_MODEL'):     # per task: tools/start.sh points the luggage tasks at models/paperbag.pt (classes paper_bag, handle); arm_eye.sh inherits it
            self.model = load_yolo(os.environ['OBJECT_MODEL'], 'detect', False, self.get_logger())
            self.get_logger().info(f'model {os.environ["OBJECT_MODEL"]} (OBJECT_MODEL)')
        self.declare_parameter('class_rename', '')      # 'old:new,old:new': the drinks model is relabelled to the final drink names; two old classes may share a new one (merged)
        self.rename = dict(kv.split(':', 1) for kv in self.get_parameter('class_rename').value.split(',') if ':' in kv)
        # A fine-tuned model has its own classes: announce them (latched) so the validator and
        # the LLM only use labels this detector can actually produce.
        self.classes = String(data=json.dumps(
            {'classes': list(dict.fromkeys(self.rename.get(str(n), str(n)) for _, n in sorted(self.model.names.items())))}))
        self.cls_pub = self.create_publisher(String, 'object_detection/classes', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cls_pub.publish(self.classes)
        self.create_timer(5.0, lambda: self.cls_pub.publish(self.classes))
        self.get_logger().info(f'{len(self.model.names)} classes: '
                               f'{", ".join(dict.fromkeys(self.rename.get(str(n), str(n)) for n in self.model.names.values()))}')

    def process(self, frame, header):
        result = self.model.predict(frame, conf=self.conf, device=self.device,
                                    verbose=False)[0]
        if self.rename:
            result.names = {k: self.rename.get(v, v) for k, v in result.names.items()}      # labels and the drawn picture use the final names
        out = ObjectArray()
        out.header = header
        out.image_height, out.image_width = frame.shape[:2]
        for i, box in enumerate(result.boxes):
            cls = int(box.cls)
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
            out.objects.append(Object(
                class_id=cls, id=i, label=result.names[cls], confidence=float(box.conf),
                x_min=x1, y_min=y1, x_max=x2, y_max=y2))
        self.pub.publish(out)
        return result.plot()


def main(args=None):
    run(ObjectDetectionNode, args)


if __name__ == '__main__':
    main()
