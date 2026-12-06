import json
import math
import os
import re
import threading
import time

import cv2
from collections import defaultdict, deque

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from bt_common.executor_node import ExtensionExecutor, port_bool, port_float, port_str, run_executor
from audio_msgr.msg import Transcript
from face_recognition_msgr.msg import FaceArray
from nav_msgs.msg import Odometry
from object_detection_msgr.msg import ObjectArray
from person_detection_msgr.msg import PersonArray
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Int32, String

from pose_extension import attributes, gestures
from pose_extension import change, people, vlm
from pose_extension.pointing_view import draw_pointing
from pose_extension.genderage import face_square, GenderAge, vote
from pose_extension.hands import five_fingers, HandModel
from pose_extension.stop import hand_raised, StopGate
from pose_extension.people import seat_distance, abs_yaw, BAGS, remember_seat, seat_order, turn_to, dominant_colour, free_spots, posture, seated_ids, prefer_near, location_phrase, PeopleBook, pointed_object, unique_description
from pose_extension.categories import load_table, pick_next


def count_confident(items, min_conf, label=None, colour=None):
    """How many detections reach min_conf (and carry `label` / a `clothes_colour`, when given)."""
    colour = (colour or '').lower().replace('gray', 'grey')          # the detector says grey (person_detection/colour.py); people say gray
    return sum(1 for i in items if i.confidence >= min_conf and (label is None or i.label == label)
               and (not colour or getattr(i, 'clothes_colour', '') == colour))


def _area(o):
    return (o.x_max - o.x_min) * (o.y_max - o.y_min)


# shortcut: size is the box area in the image, so it is only comparable for objects at about the same distance; upgrade with depth.
EXTREME = {'biggest': (_area, max), 'largest': (_area, max), 'smallest': (_area, min),
           'thinnest': (lambda o: min(o.x_max - o.x_min, o.y_max - o.y_min), min)}


def extreme_object(objects, prop, min_conf=0.5):
    """The confident detection that is the `prop` (biggest / largest / smallest / thinnest) by box size, or None."""
    key, pick = EXTREME[prop]
    cands = [o for o in objects if o.confidence >= min_conf]
    return pick(cands, key=key) if cands else None


def seat_place(label, bearing):
    """'chair on my left' from the image bearing (-1 left edge .. +1 right edge of the camera view); 'straight ahead' within +-0.25."""
    return f"{label} {'straight ahead' if abs(bearing) < 0.25 else 'on my left' if bearing < 0 else 'on my right'}"


def describe(persons, min_conf=0.5, track_id=None):
    """'a person wearing a red top' (and 'and blue bottoms' when the legs are in view) for the biggest (nearest) confident person that has
    a colour; '' if none. Only colours: shirt type, pattern and shoes are not judged (wrong information costs marks)."""
    cands = [p for p in persons if p.confidence >= min_conf and p.clothes_colour and (track_id is None or p.track_id == track_id)]
    if not cands:
        return ''
    best = max(cands, key=lambda p: (p.x_max - p.x_min) * (p.y_max - p.y_min))
    legs = getattr(best, 'legs_colour', '')
    return f'a person wearing a {best.clothes_colour} top' + (f' and {legs} bottoms' if legs else '')


class PoseExtension(ExtensionExecutor):
    def __init__(self):
        super().__init__('pose_extension')
        for k, v in dict(persons_topic='persons', objects_topic='objects', window_sec=1.5, max_age_sec=0.7,
                         faces_topic='faces', image_topic='/camera/image_raw', face_parsing_model='',
                         min_face_px=attributes.MIN_FACE_PX, candidates_topic='/arm_eye/objects', categories_file='', hfov_deg=69.0, scan_topic='scan', genderage_model='', odom_topic='odom', vlm_url='http://127.0.0.1:8080', vlm_timeout_sec=120.0, describe_features='', describe_max=0,
                         arm_image_topic='/arm_cam/rgb/image_raw', arm_image_rotate=180, vlm_warmup=True, drinks_topic='', seat_max_m=0.0, scan_yaw_offset=0.0).items():
            self.declare_parameter(k, v)
        if self.get_parameter('vlm_warmup').value:      # the first image request to llama-server took 14 s (it prepares the vision encoder on first use): do it now, in the background, so the first real look is fast
            threading.Thread(target=self._warm_vlm, daemon=True).start()
        self.hist = defaultdict(lambda: deque(maxlen=120))   # track_id -> [(t, kps)]
        self.book = PeopleBook()    # who is in the room and what each looks like (stable ids), for unique descriptions, locations and names
        self.create_subscription(PersonArray, self.get_parameter('persons_topic').value,
                                 self._on_persons, 10)
        self.last = {}     # 'persons'/'objects' -> (monotonic time, message)
        self.create_subscription(ObjectArray, self.get_parameter('objects_topic').value,
                                 lambda m: self.last.__setitem__('objects', (time.monotonic(), m)), 10)
        self._objcat, self._last_obj = None, ''
        if self.get_parameter('drinks_topic').value:      # the drinks detector (models/drinks.pt, tools/start.sh): LocateDrink reads its boxes, else asks the vision model
            self.create_subscription(ObjectArray, self.get_parameter('drinks_topic').value,
                                     lambda m: self.last.__setitem__('drinks', (time.monotonic(), m)), 10)
        self.create_subscription(ObjectArray, self.get_parameter('candidates_topic').value,
                                 lambda m: self.last.__setitem__('arm_objects', (time.monotonic(), m)), 10)
        self.parser = attributes.FaceParser(self.get_parameter('face_parsing_model').value)
        self.genderage = GenderAge(self.get_parameter('genderage_model').value)
        # the stop gate: where the followed person is (odom + depth), whether a hand is up, what was said, and who the operator is (pid_extension's FollowTarget)
        self.gate, self.operator_id, self.odom = StopGate(), None, None
        self.bearings_pub, self.bearings_t = self.create_publisher(String, 'people/bearings', 1), 0.0      # where everyone is, for ArmPoint who=<name>
        self.hands, self.hand_t = HandModel(), 0.0      # five-finger check on the operator's raised hand (models/hand/*.onnx; without them a raised hand is enough)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._on_odom, 10)
        self.create_subscription(Transcript, 'stt/transcript', lambda m: m.is_final and self.gate.heard(m.text, time.monotonic()), 10)
        self.board = (0.0, False)      # (time, True) from board_guard_node: a yellow board is in the RealSense picture
        self.create_subscription(Bool, 'safety/board_stop', lambda m: setattr(self, 'board', (time.monotonic(), m.data)), 5)
        self.create_subscription(Int32, 'follow/operator', lambda m: setattr(self, 'operator_id', m.data),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(FaceArray, self.get_parameter('faces_topic').value,
                                 lambda m: self.last.__setitem__('faces', (time.monotonic(), m)), 10)
        self.create_subscription(FaceArray, 'faces_arm', lambda m: self.last.__setitem__('arm_faces', (time.monotonic(), m)), 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 lambda m: self.last.__setitem__('image', (time.monotonic(), m)), qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('arm_image_topic').value,      # the OAK on the gripper: a head-height view once the arm looks up (ArmLook)
                                 lambda m: self.last.__setitem__('arm_image', (time.monotonic(), m)), qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 lambda m: self.last.__setitem__('scan', (time.monotonic(), m)), qos_profile_sensor_data)
        self.handlers = {'DetectDoorChange': self._door_change, 'LocateDrink': self._locate_drink, 'GetPersonPose': self._get_pose, 'IsPersonWaving': self._waving,
                         'IsPersonPointing': self._pointing, 'CountPeople': self._count_people,
                         'CountObjects': self._count_objects, 'FindExtremeObject': self._extreme_object, 'FindFreeSeat': self._find_seat,
                         'DescribePerson': self._describe, 'DescribeAttributes': self._attributes, 'NextObject': self._next_object,
                         'FindPerson': self._find_person, 'DescribeUnique': self._describe_unique, 'DescribeLocation': self._describe_location,
                         'PointedObject': self._pointed_object, 'EstimateGender': self._estimate_gender, 'WaitForStop': self._wait_stop, 'WaitForBoardClear': self._wait_board_clear,
                         'DescribeWithVLM': self._describe_vlm, 'WaitForSit': self._wait_sit, 'WaitForPickup': self._wait_pickup,
                         'RememberSeats': self._remember_seats, 'NextSeat': self._next_seat}
        self.pointing_pub = self.create_publisher(Image, 'pointing/image', 1)      # the pointing as the robot reads it (rviz: Pointing); drawn only while somebody watches
        self.create_timer(0.2, self._pointing_view)
        self.seat_mem, self.host_heading = [], None      # seats seen while looking around: [(label, heading in the odom frame)]

    def _on_persons(self, m):
        now = time.monotonic()
        self.last['persons'] = (now, m)
        if self.odom is not None:          # the stop gate: each person's place in the odom frame (depth + bearing) and whether a hand is up
            for p in m.persons:
                pos = None
                if p.distance_m > 0:
                    ex = ((p.x_min + p.x_max) / 2.0 - m.image_width / 2.0) / (m.image_width / 2.0)
                    b = -math.atan(ex * math.tan(math.radians(self.get_parameter('hfov_deg').value) / 2.0))
                    pos = (self.odom[0] + p.distance_m * math.cos(self.odom[2] + b), self.odom[1] + p.distance_m * math.sin(self.odom[2] + b))
                kp = list(zip(p.keypoints_x, p.keypoints_y, p.keypoints_conf)) if len(p.keypoints_x) >= 11 else []
                fingers = None
                if self.gate.sign == 'five' and p.track_id == self.operator_id and kp and hand_raised(kp) and now - self.hand_t >= 0.2:
                    self.hand_t, fingers = now, self._five_fingers(kp)      # at most 5 times a second, only for the operator with a hand up
                self.gate.see(p.track_id, pos, kp, now, fingers)
        f = self._fresh('faces')
        self.book.update(m.persons, f.faces if f else [], now, m.image_width, m.image_height, f.image_width if f else 0, f.image_height if f else 0,
                         pose=self.odom, hfov_deg=self.get_parameter('hfov_deg').value)
        if now - self.bearings_t >= 0.2:       # 5 Hz: the bearing (+ left of the robot's forward) of every known person, from the picture or the Kalman prediction
            self.bearings_t = now
            self.bearings_pub.publish(String(data=json.dumps(self.book.bearings(self.odom, now, max(1, m.image_width), self.get_parameter('hfov_deg').value))))
        for p in m.persons:
            if len(p.keypoints_x) == len(p.keypoints_y) == len(p.keypoints_conf) > 0:
                kps = list(zip(p.keypoints_x, p.keypoints_y, p.keypoints_conf))
                self.hist[p.track_id].append((now, kps))

    def _tracks(self, ports):
        now = time.monotonic()
        max_age = self.get_parameter('max_age_sec').value
        want = int(port_float(ports, 'track_id')) if ports.get('track_id') else None
        return [(tid, [(t, k) for t, k in h if now - t <= self.get_parameter('window_sec').value])
                for tid, h in self.hist.items()
                if (want is None or tid == want) and h and now - h[-1][0] <= max_age]

    def _fresh(self, kind, max_age=None):
        t, m = self.last.get(kind, (0.0, None))
        return m if m is not None and time.monotonic() - t <= (max_age or self.get_parameter('max_age_sec').value) else None

    def _count_people(self, ports, ctl):
        mc = port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0)
        m = self._fresh('persons')
        if m is None:    # a silent detector is not an empty room
            return False, 'no recent person detections'
        colour = port_str(ports, 'colour', '')
        n = count_confident(m.persons, mc, colour=colour)
        return True, f'{n} people' + (f' wearing {colour}' if colour else ''), {'out_count': n}

    def _count_objects(self, ports, ctl):
        mc = port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0)
        label = port_str(ports, 'label')
        m = self._fresh('objects')
        if m is None:
            return False, 'no recent object detections'
        n = count_confident(m.objects, mc, label)
        return True, f'{n} {label}', {'out_count': n}

    def _extreme_object(self, ports, ctl):
        prop = port_str(ports, 'property')
        if prop not in EXTREME:
            return False, f"I can only compare size, not {prop}: use one of {', '.join(sorted(EXTREME))}"
        m = self._fresh('objects')
        if m is None:
            return False, 'no recent object detections'
        o = extreme_object(m.objects, prop, port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0))
        if o is None:
            return False, 'no object in view'
        return True, f'the {prop} object is the {o.label}', {'out_label': o.label}

    def _describe(self, ports, ctl):
        m = self._fresh('persons')
        if m is None:
            return False, 'no recent person detections'
        want = int(port_float(ports, 'track_id')) if ports.get('track_id') else None
        text = describe(m.persons, port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0), want)
        return (True, text, {'out_text': text}) if text else (False, 'no person with a visible clothes colour')

    def _attributes(self, ports, ctl):
        """Glasses / hair colour / hat / earrings of the biggest confident face, from the latest camera frame (see attributes.py)."""
        from yolo11_common.base_node import image_to_bgr
        if port_str(ports, 'source', '') == 'arm':
            return self._attributes_arm()
        mc = port_float(ports, 'min_conf', 0.6, lo=0.0, hi=1.0)
        faces, img = self._fresh('faces'), self._fresh('image')
        if faces is None or img is None:
            return False, 'no recent face detections or camera frame'
        big = [f for f in faces.faces if f.confidence >= mc and f.x_max - f.x_min >= self.get_parameter('min_face_px').value]
        if not big:
            return False, 'no face close enough to judge'
        f = max(big, key=lambda f: (f.x_max - f.x_min) * (f.y_max - f.y_min))
        frame = image_to_bgr(img)
        sx, sy = frame.shape[1] / max(1, faces.image_width), frame.shape[0] / max(1, faces.image_height)
        box = (f.x_min * sx, f.y_min * sy, f.x_max * sx, f.y_max * sy)
        x1, y1, x2, y2 = attributes.head_crop(box, frame.shape[1], frame.shape[0])
        crop = frame[y1:y2, x1:x2]
        try:
            a = attributes.attributes(self.parser.parse(crop), crop, (box[2] - box[0]) * (box[3] - box[1]))
        except RuntimeError as e:
            return False, str(e)
        text = attributes.sentence(a)
        self.book.remember_at(((box[0] + box[2]) / 2 * self._person_scale()[0], (box[1] + box[3]) / 2 * self._person_scale()[1]),
                              hair=a['hair'], glasses=a['glasses'] if a['glasses'] == 'yes' else '')
        if not text:
            return False, 'nothing certain about this face'
        return True, text, {'out_text': text, 'out_glasses': a['glasses'], 'out_hair': a['hair']}

    def _attributes_arm(self):
        """DescribeAttributes source=arm: the fast, server-free description (tens of ms): the biggest face the arm camera sees (face_recognition publishes faces_arm), its head cropped
        from the upright arm picture and run through the face-parsing model (see attributes.py). A face narrower than min_face_px, or any attribute not certain, is left out."""
        from yolo11_common.base_node import image_to_bgr
        img, faces = self._fresh('arm_image', 3.0), self._fresh('arm_faces', 3.0)      # the face detector shares the busy GPU and answers late (0.7 s was too strict: 'no recent ... face detections' in the live run); a standing guest does not move in 3 s
        if img is None or faces is None:
            return False, 'no recent arm-camera picture or face detections'
        big = [f for f in faces.faces if f.confidence >= 0.5 and f.x_max - f.x_min >= self.get_parameter('min_face_px').value]
        if not big:
            return False, 'no face close enough in the arm camera'
        f = max(big, key=lambda f: (f.x_max - f.x_min) * (f.y_max - f.y_min))
        frame = image_to_bgr(img)
        if int(self.get_parameter('arm_image_rotate').value) == 180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        sx, sy = frame.shape[1] / max(1, faces.image_width), frame.shape[0] / max(1, faces.image_height)
        box = (f.x_min * sx, f.y_min * sy, f.x_max * sx, f.y_max * sy)
        x1, y1, x2, y2 = attributes.head_crop(box, frame.shape[1], frame.shape[0])
        crop = frame[y1:y2, x1:x2]
        try:
            a = attributes.attributes(self.parser.parse(crop), crop, (box[2] - box[0]) * (box[3] - box[1]))
        except RuntimeError as e:
            return False, str(e)
        text = attributes.sentence(a)
        if not text:
            return False, 'nothing certain about the face in the arm camera'
        return True, text, {'out_text': text, 'out_glasses': a['glasses'], 'out_hair': a['hair']}

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _wait_stop(self, ports, ctl):
        """Succeeds when the operator tells the robot to stop: the word "stop" (or one of the comma separated `words`) or a raised hand held up, and only while the
        operator being followed (follow/operator from FollowTarget) stands still. Anyone else's "stop", or one said while the operator walks, is ignored. Use in a
        Parallel next to FollowTarget. The hand sign is a raised hand, not counted fingers."""
        only = port_bool(ports, 'ask_only', False)      # the rules forbid telling the robot to stop: no word, no hand sign, only the operator standing still makes it ask
        self.gate.words = [] if only else [w for w in port_str(ports, 'words', 'stop').split(',') if w.strip()]
        sign = 'off' if only else port_str(ports, 'sign', 'five' if self.hands.available else 'raised')
        if sign not in ('five', 'raised', 'off'):
            return False, "sign must be 'five', 'raised' or 'off'"
        self.gate.sign = 'raised' if sign == 'five' and not self.hands.available else sign      # no hand models: a raised hand is enough
        self.gate.still_sec = port_float(ports, 'still_sec', 1.5, lo=0.5, hi=10.0)
        self.gate.voice_t = None
        self.gate.ask_after = port_float(ports, 'ask_after_sec', 0.0, lo=0.0, hi=60.0)      # 0 = never ask
        self.gate.ask_every = port_float(ports, 'ask_every_sec', 20.0, lo=0.0, hi=600.0)      # the cooldown between two questions
        if 'ask_every_sec' in ports:
            self.gate.asked_t = time.monotonic()      # this call starts after the last answer: the cooldown counts from there
        confirm = port_bool(ports, 'confirm', False)      # a stop word while the operator walks is reported (out_moving=yes) instead of ignored
        end = time.monotonic() + port_float(ports, 'timeout_ms', 900000.0, lo=1000.0, hi=3600000.0) / 1000.0
        while True:
            if ctl.cancelled:
                return False, 'cancelled'
            why = self.gate.check(self.operator_id, time.monotonic(), ask=confirm)
            if why == 'moving':
                return True, 'the stop word came while the operator walks: ask them', {'out_moving': 'yes', 'out_unsure': ''}
            if why == 'unsure':
                return True, 'the operator stands still but gave no signal: ask whether we have arrived', {'out_moving': '', 'out_unsure': 'yes'}
            if why:
                if confirm:
                    return True, f'stop ({"heard" if why == "voice" else "hand held up"}) while the operator stood still', {'out_moving': '', 'out_unsure': ''}
                return True, f'stop ({"heard" if why == "voice" else "hand held up"}) while the operator stood still'
            if time.monotonic() > end:
                return False, 'timeout'
            ctl.sleep(0.1)

    def _wait_board_clear(self, ports, ctl):
        """Succeeds at once when no yellow board is in view; while one is (board_guard_node: the mux holds the robot still), waits until it is taken away. Fails after timeout_ms.
        A board message that stopped coming (the guard died) counts as gone: the mux ignores a silent guard the same way."""
        end = time.monotonic() + port_float(ports, 'timeout_ms', 300000.0, lo=1000.0, hi=3600000.0) / 1000.0
        while True:
            t, up = self.board
            if not (up and time.monotonic() - t < 1.0):
                return True, 'no yellow board in view'
            if ctl.cancelled:
                return False, 'cancelled'
            if time.monotonic() > end:
                return False, 'the yellow board is still there'
            ctl.sleep(0.1)

    def _five_fingers(self, kp):
        """True / False / None: five extended fingers on the operator's raised hand, from the latest camera frame (hands.py)."""
        from yolo11_common.base_node import image_to_bgr
        img, pm = self._fresh('image'), self._fresh('persons')
        if img is None or pm is None:
            return None
        frame = image_to_bgr(img)
        sx, sy = frame.shape[1] / pm.image_width, frame.shape[0] / pm.image_height
        try:
            return five_fingers(self.hands, frame, [(x * sx, y * sy, c) for x, y, c in kp])
        except RuntimeError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=30.0)
            self.gate.sign = 'raised'
            return None

    def _person_scale(self):
        """Factor from the camera frame's pixels to the person detector's pixels (1 when they are the same image)."""
        pm, im = self._fresh('persons'), self._fresh('image')
        return (pm.image_width / max(1, im.width), pm.image_height / max(1, im.height)) if pm is not None and im is not None else (1.0, 1.0)

    def _known(self, ports):
        want = int(port_float(ports, 'track_id')) if ports.get('track_id') else None
        return self.book.people.get(want) if want is not None else self.book.nearest(time.monotonic())

    def _host_known(self):
        """The host: the first person seen sitting on a seat, then locked for the run (the host does not change; a guest who sits later is never taken for them).
        Callers check how recently the returned person was seen; None while nobody has sat yet."""
        if self.book.host_id is not None:
            return self.book.host()
        objs, pers = self._fresh('objects'), self._fresh('persons')
        if objs is None or pers is None:
            return None
        seats = [(o.label, (o.x_min, o.y_min, o.x_max, o.y_max), o.confidence) for o in objs.objects]
        people = [(p.track_id, (p.x_min, p.y_min, p.x_max, p.y_max),
                   posture(list(zip(p.keypoints_x, p.keypoints_y, p.keypoints_conf))) if len(p.keypoints_x) >= 15 else None)
                  for p in pers.persons if p.track_id in self.book.people]
        ids = seated_ids(seats, people)
        self.book.host_id = ids[0] if ids else None
        return self.book.host()

    def _find_person(self, ports, ctl):
        """The track id of the person remembered under a name (a face the gallery recognised), if they are in view now; then FollowTarget track_id
        (timeout only, no approach) turns the base to look at exactly that person."""
        name = port_str(ports, 'who')
        k = self._host_known() if name.lower() == 'host' else self.book.by_name(name)      # 'host' = the one sitting in the living room, whatever name a guest has
        if k is None or time.monotonic() - k.seen > port_float(ports, 'max_age_sec', 2.0, lo=0.1, hi=600.0):
            return False, f'{name} is not in view'
        return True, f'{name} is person {k.id}', {'out_track_id': str(k.id)}

    def _describe_unique(self, ports, ctl):
        """The fewest remembered features nobody else in the room shares (colours of the top and bottoms, hair, glasses, sitting or standing)."""
        k = self._known(ports)
        if k is None:
            return False, 'no person known'
        text, unique = unique_description(self.book, k.id, int(port_float(ports, 'min_features', 2, lo=1, hi=5)),
                                          int(port_float(ports, 'max_features', 4, lo=1, hi=5)))
        if not text:
            return False, 'nothing certain about this person yet'
        return True, text + ('' if unique else ' (not unique)'), {'out_text': text, 'out_unique': 'true' if unique else 'false', 'out_track_id': str(k.id)}

    def _describe_location(self, ports, ctl):
        """Where a person is, from the objects around them ('sitting on the couch', 'next to the tv'); fails when nothing is near enough to say."""
        k, objs, pm = self._known(ports), self._fresh('objects'), self._fresh('persons')
        if k is None or k.box is None or objs is None or pm is None:
            return False, 'no person or no recent object detections'
        sx, sy = pm.image_width / max(1, objs.image_width), pm.image_height / max(1, objs.image_height)
        things = [(o.label, (o.x_min * sx, o.y_min * sy, o.x_max * sx, o.y_max * sy)) for o in objs.objects if o.confidence >= 0.4]
        text = location_phrase(k.box, things, k.features().get('posture'))
        return (True, text, {'out_text': text, 'out_track_id': str(k.id)}) if text else (False, 'nothing near enough to name')

    def _pointing_view(self):
        """Publish the camera picture with the pointing arm, its line and the bag boxes drawn on it, so a person pointing sees that it works."""
        if self.pointing_pub.get_subscription_count() == 0:
            return
        pm, objs, img = self._fresh('persons'), self._fresh('objects'), self._fresh('image')
        if pm is None or img is None:
            return
        from yolo11_common.base_node import bgr_to_image, image_to_bgr
        frame = image_to_bgr(img)
        fx, fy = frame.shape[1] / max(1, pm.image_width), frame.shape[0] / max(1, pm.image_height)
        cands = [p for p in pm.persons if p.confidence >= 0.5 and len(p.keypoints_x) >= 11]
        arm, hit, angles, boxes = None, None, [], []
        if objs is not None:
            sx, sy = pm.image_width / max(1, objs.image_width), pm.image_height / max(1, objs.image_height)
            boxes = [(o.label, (o.x_min * sx, o.y_min * sy, o.x_max * sx, o.y_max * sy)) for o in objs.objects
                     if o.confidence >= 0.3 and o.label in ('handle', 'paper_bag', *BAGS)]
        if cands:
            p = max(cands, key=lambda p: (p.x_max - p.x_min) * (p.y_max - p.y_min))
            kps = list(zip(p.keypoints_x, p.keypoints_y, p.keypoints_conf))
            arm = people.pointing_arm(kps)
            hit = pointed_object(kps, boxes, ('handle', 'paper_bag', *BAGS), diag=angles)
        scale = lambda pt: (pt[0] * fx, pt[1] * fy)      # noqa: E731
        out = draw_pointing(frame, tuple(scale(q) for q in arm) if arm else None,
                            [(lb, (b[0] * fx, b[1] * fy, b[2] * fx, b[3] * fy)) for lb, b in boxes],
                            (hit[0], (hit[1][0] * fx, hit[1][1] * fy, hit[1][2] * fx, hit[1][3] * fy)) if hit else None, angles)
        self.pointing_pub.publish(bgr_to_image(out, img.header))

    def _pointed_object(self, ports, ctl):
        """Which bag the nearest person is pointing at: the extended arm's ray against the bag boxes (backpack, handbag, suitcase)."""
        pm, objs = self._fresh('persons'), self._fresh('objects')
        if pm is None or objs is None:
            return False, 'no recent person or object detections'
        labels = tuple(w.strip() for w in port_str(ports, 'labels', ','.join(BAGS)).split(',') if w.strip())
        cands = [p for p in pm.persons if p.confidence >= 0.5 and len(p.keypoints_x) >= 11]
        if not cands:
            return False, 'nobody with a visible arm'
        p = max(cands, key=lambda p: (p.x_max - p.x_min) * (p.y_max - p.y_min))
        sx, sy = pm.image_width / max(1, objs.image_width), pm.image_height / max(1, objs.image_height)
        things = [(o.label, (o.x_min * sx, o.y_min * sy, o.x_max * sx, o.y_max * sy)) for o in objs.objects if o.confidence >= 0.3]
        angles = []
        hit = pointed_object(list(zip(p.keypoints_x, p.keypoints_y, p.keypoints_conf)), things, labels, diag=angles)
        if hit is None:
            seen = ', '.join(sorted({o.label for o in objs.objects if o.confidence >= 0.3})) or 'nothing'
            return False, ('no bag on the line of the pointing arm (' + (f'{len(angles)} bag box(es), closest {min(angles):.0f} deg off the arm, limit 30' if angles
                           else f'no {"/".join(labels)} box seen with confidence 0.3; seen: {seen}') + ')')
        label, (x1, y1, x2, y2) = hit
        bearing = ((x1 + x2) / 2 - pm.image_width / 2) / (pm.image_width / 2)
        colour = ''
        img = self._fresh('image')
        if img is not None:
            from yolo11_common.base_node import image_to_bgr
            frame = image_to_bgr(img)
            fx, fy = frame.shape[1] / pm.image_width, frame.shape[0] / pm.image_height
            colour = dominant_colour(frame[max(0, int(y1 * fy)):int(y2 * fy), max(0, int(x1 * fx)):int(x2 * fx)])
        said = 'paper bag' if label == 'handle' else label.replace('_', ' ')      # the speech says 'paper bag', not 'paper_bag' or 'handle'
        place = seat_place(f'{colour} {said}' if colour else said, bearing)        # as the robot sees it: 'red backpack on my left'
        return True, f'pointing at the {place}', {'out_label': label, 'out_colour': colour, 'out_place': place, 'out_bbox': f'{x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f}', 'out_bearing': f'{bearing:.2f}'}

    def _warm_vlm(self):
        """Throw-away image questions to the vision server, retried until it is up (up to 5 minutes). The picture is the size and kind of a real arm-camera frame (1280x720, textured): a tiny
        blank one left the first real look stalling for 20 s or more (the server sets up its image buffers per picture size), while the second guest's look took 1.5 s."""
        import numpy as np
        rng = np.random.default_rng(0)
        end = time.monotonic() + 300.0
        done = 0
        while time.monotonic() < end and done < 2:
            frame = cv2.GaussianBlur(rng.integers(0, 255, (720, 1280, 3), dtype=np.uint8), (0, 0), 6)
            try:
                t0 = time.monotonic()
                vlm.ask(self.get_parameter('vlm_url').value, frame, 120.0)
                done += 1
                self.get_logger().info(f'vision model warmed up {done}/2 ({time.monotonic() - t0:.1f} s)')
            except RuntimeError:
                time.sleep(5.0)

    def _describe_vlm(self, ports, ctl):
        """Describe the nearest person (or track_id) with the vision-language model: clothes, hair, glasses, gender, age, in one JSON per look, voted over `looks` looks
        (default 2, 0.3 s apart; the gender must agree). The detectors' clothes colour wins over the model's when both exist. Hair and glasses go into the people book for
        unique descriptions. The server is vlm_url (llama-server with Gemma 4 E4B + mmproj)."""
        from yolo11_common.base_node import image_to_bgr
        looks_n = int(port_float(ports, 'looks', 2, lo=1, hi=4))
        self._vlm_timeout = port_float(ports, 'timeout_sec', self.get_parameter('vlm_timeout_sec').value, lo=3.0, hi=300.0)
        if port_str(ports, 'source', '') == 'arm':
            return self._describe_arm(looks_n, ctl)
        results = []
        for k in range(looks_n):
            kn, img, pm = self._known(ports), self._fresh('image'), self._fresh('persons')
            if kn is None or kn.box is None or img is None or pm is None:
                return False, 'no person or no recent camera frame'
            frame = image_to_bgr(img)
            sx, sy = frame.shape[1] / max(1, pm.image_width), frame.shape[0] / max(1, pm.image_height)
            x1, y1, x2, y2 = kn.box
            pad_x, pad_y = 0.05 * (x2 - x1), 0.05 * (y2 - y1)
            crop = frame[max(0, int((y1 - pad_y) * sy)):int((y2 + pad_y) * sy), max(0, int((x1 - pad_x) * sx)):int((x2 + pad_x) * sx)]
            if crop.size == 0:
                return False, 'the person is outside the picture'
            try:
                results.append(vlm.parse(vlm.ask(self.get_parameter('vlm_url').value, crop, self._vlm_timeout)))
            except RuntimeError as e:
                return False, str(e)
            if k < looks_n - 1:
                ctl.sleep(0.3)
        a = vlm.combine(results)
        if not a:
            return False, 'the model gave no description'
        top = kn.features().get('top') or a['top']              # the clothes colour from the detector when it has one
        a['top'] = top
        self.book.remember_at(((kn.box[0] + kn.box[2]) / 2, (kn.box[1] + kn.box[3]) / 2), hair=a['hair'], glasses='yes' if a['glasses'] == 'yes' else '')
        text = vlm.sentence(a, self._features(), self.get_parameter('describe_max').value)
        if not text:
            return False, 'nothing certain about this person'
        scene = {}
        if str(ports.get('scene', 'false')).lower() == 'true':       # one look at the whole picture, the guest boxed: where they are and who is next to them
            whole = frame.copy()
            cv2.rectangle(whole, (int(x1 * sx), int(y1 * sy)), (int(x2 * sx), int(y2 * sy)), (0, 255, 0), 3)
            try:
                scene = vlm.parse_scene(vlm.ask(self.get_parameter('vlm_url').value, whole, self.get_parameter('vlm_timeout_sec').value, vlm.SCENE_PROMPT))
            except RuntimeError:
                pass                                                  # the description stands without the surroundings
        out = {'out_where': scene.get('where', ''), 'out_with': scene.get('with', ''), 'out_text': text, 'out_gender': a['gender'], 'out_pronoun': {'man': 'he', 'woman': 'she'}.get(a['gender'], ''), 'out_age': str(a['age'] or ''),
               'out_hair': a['hair'], 'out_glasses': a['glasses'], 'out_top': top}
        return True, text, out

    def _door_change(self, ports, ctl):
        """Succeeds when the scene in front of the robot changes (the door opens: the white cardboard moves in the picture, the lidar ranges jump) after a 1.5 s baseline;
        fails after timeout_ms (default 10 min). The robot must stand still. out_how = camera | lidar. A person walking into view also counts: that is a guest too."""
        from yolo11_common.base_node import image_to_bgr
        end = time.monotonic() + port_float(ports, 'timeout_ms', 600000.0, lo=1000.0, hi=1800000.0) / 1000.0
        frac, beams = port_float(ports, 'image_frac', 0.12, lo=0.01, hi=1.0), int(port_float(ports, 'scan_beams', 15, lo=3, hi=720))
        use = port_str(ports, 'source', 'both')
        base_img, base_scan, base_n, hits, t0 = None, None, 0, 0, time.monotonic()
        while time.monotonic() < end:
            if ctl.cancelled:
                return False, 'cancelled'
            img, sc, how = self._fresh('image', 1.0), self._fresh('scan', 1.0), ''
            pers = self._fresh('persons', 1.0)
            n = sum(p.confidence >= 0.5 for p in pers.persons) if pers is not None else 0
            grey = cv2.resize(cv2.cvtColor(image_to_bgr(img), cv2.COLOR_BGR2GRAY), (80, 60), interpolation=cv2.INTER_AREA) if img is not None and use != 'lidar' else None
            if time.monotonic() - t0 < 1.5 or (base_img is None and base_scan is None):
                base_img, base_scan, base_n = (grey if grey is not None else base_img), (list(sc.ranges) if sc is not None else base_scan), max(base_n, n)
            else:
                if n > base_n:      # somebody standing IN the opened doorway returns the same range as the closed door: the lidar sees no change, a new person in the picture is the guest
                    how = 'person'
                elif grey is not None and base_img is not None and change.picture_change(base_img, grey) > frac:
                    how = 'camera'
                elif sc is not None and use != 'camera' and base_scan is not None and change.scan_change(base_scan, sc.ranges) >= beams:
                    how = 'lidar'
                hits = hits + 1 if how else 0
                if hits >= 3:      # three looks in a row (0.6 s): a flicker or one bad scan is not a door
                    return True, f'the door changed ({how})', {'out_how': how}
            ctl.sleep(0.2)
        return False, 'nothing changed'

    def _locate_drink(self, ports, ctl):
        """Where the drink labelled `item` stands, from one look of the vision model at the base camera: out_radians (+ = left, for ArmPoint) and out_pos (0 left .. 1 right).
        Fails when it is not there (also how a drink that was taken is noticed) or the model is too slow. shortcut: the position is the model's estimate of the horizontal centre,
        good to about a bottle width; upgrade with the detector's boxes if the drinks are objects it knows."""
        from yolo11_common.base_node import image_to_bgr
        item = port_str(ports, 'item', '')
        gone = str(ports.get('absent', 'false')).lower() == 'true'
        drinks = self._fresh('drinks')
        if item and drinks is not None:      # the detector sees the whole frame at once: the most confident box labelled like the drink (orange juice -> orange_juice)
            hits = [o for o in drinks.objects if o.label == re.sub(r'[\s-]+', '_', item.strip().lower())]
            if gone:
                return (True, f'{item} is gone') if not hits else (False, f'{item} is still there')
            if not hits:
                return False, f'no drink labelled {item} in view'
            o = max(hits, key=lambda o: o.confidence)
            x = (o.x_min + o.x_max) / 2 / max(1, drinks.image_width)
            rad = (0.5 - x) * math.radians(self.get_parameter('hfov_deg').value)
            best = {}      # the most confident box of each label: the drinks in a row, to say which ones it stands between
            for d in drinks.objects:
                if d.label not in best or d.confidence > best[d.label].confidence:
                    best[d.label] = d
            place = people.drink_place(o.label, [(l, (d.x_min + d.x_max) / 2) for l, d in best.items()])
            return True, f'{item} at {x:.2f}', {'out_radians': f'{rad:.3f}', 'out_pos': f'{x:.2f}', 'out_place': place}
        img = self._fresh('image')
        if not item or img is None:
            return False, 'no drink name or no recent camera frame'
        try:
            x = vlm.parse_locate(vlm.ask(self.get_parameter('vlm_url').value, image_to_bgr(img), port_float(ports, 'timeout_sec', 15.0, lo=3.0, hi=120.0), vlm.locate_prompt(item)))
        except RuntimeError as e:
            return False, str(e)
        if gone:      # succeeds when it is GONE: the guest took it
            return (True, f'{item} is gone') if x is None else (False, f'{item} is still there')
        if x is None:
            return False, f'no drink labelled {item} in view'
        rad = (0.5 - x) * math.radians(self.get_parameter('hfov_deg').value)
        return True, f'{item} at {x:.2f}', {'out_radians': f'{rad:.3f}', 'out_pos': f'{x:.2f}'}

    def _wait_sit(self, ports, ctl):
        """Succeeds when someone in view has been sitting (knees about as high as the hips, people.posture) for `hold_sec`: the guest has taken the seat that was pointed at.
        Fails after timeout_ms (default 15 s). Judged from the person's skeleton in the picture only: it does not check WHICH seat."""
        end = time.monotonic() + port_float(ports, 'timeout_ms', 15000.0, lo=1000.0, hi=120000.0) / 1000.0
        hold = port_float(ports, 'hold_sec', 1.5, lo=0.5, hi=10.0)
        since = None
        while time.monotonic() < end:
            if ctl.cancelled:
                return False, 'cancelled'
            m = self._fresh('persons')
            sitting = m is not None and people.anyone_sitting(m.persons)
            since = (since or time.monotonic()) if sitting else None
            if since is not None and time.monotonic() - since >= hold:
                return True, 'the guest is sitting'
            ctl.sleep(0.2)
        return False, 'nobody was seen sitting down'

    def _wait_pickup(self, ports, ctl):
        """Succeeds when nobody is in view for gone_sec (the customer bent down or stepped aside to take the order) and then someone is in view again for back_sec.
        Only a FRESH empty person list counts as gone (a silent detector is not an empty room). Fails after timeout_ms (default 30 s)."""
        end = time.monotonic() + port_float(ports, 'timeout_ms', 30000.0, lo=2000.0, hi=120000.0) / 1000.0
        gone_sec = port_float(ports, 'gone_sec', 0.8, lo=0.3, hi=10.0)
        back_sec = port_float(ports, 'back_sec', 0.5, lo=0.2, hi=10.0)
        gone_since = back_since = None
        while time.monotonic() < end:
            if ctl.cancelled:
                return False, 'cancelled'
            m, now = self._fresh('persons'), time.monotonic()
            if m is not None:
                seen = bool(m.persons)
                if gone_since is None or now - gone_since < gone_sec:   # still waiting for the person to leave the view
                    gone_since = None if seen else (gone_since or now)
                elif seen:                                              # gone long enough, now back
                    back_since = back_since or now
                    if now - back_since >= back_sec:
                        return True, 'the person left the view and came back'
                else:
                    back_since = None
            ctl.sleep(0.1)
        return False, 'nobody left the view and came back'

    def _describe_arm(self, looks_n, ctl):
        """DescribeWithVLM source=arm: the whole picture of the arm camera (ArmLook has tilted it up at the guest), no detector box needed. The camera is mounted upside down
        (arm_image_rotate 180). Nothing goes into the people book: no track is known from this camera."""
        from yolo11_common.base_node import image_to_bgr
        results = []
        for k in range(looks_n):
            img = self._fresh('arm_image')
            if img is None:
                return False, f'no recent picture on {self.get_parameter("arm_image_topic").value} (tools/arm/arm_eye.sh or sensors enable_oak:=true)'
            frame = image_to_bgr(img)
            if int(self.get_parameter('arm_image_rotate').value) == 180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            try:
                t0 = time.monotonic()
                results.append(vlm.parse(vlm.ask(self.get_parameter('vlm_url').value, frame, self._vlm_timeout)))
                self.get_logger().info(f'vision look took {time.monotonic() - t0:.1f} s')      # how slow the server really is under load
            except RuntimeError as e:
                return False, f'{e} (after {time.monotonic() - t0:.0f} s)'
            if k < looks_n - 1:
                ctl.sleep(0.3)
        a = vlm.combine(results)
        text = vlm.sentence(a, self._features(), self.get_parameter('describe_max').value) if a else ''
        if not text:
            return False, 'nothing certain about the person in the arm camera'
        return True, text, {'out_text': text, 'out_gender': a['gender'], 'out_pronoun': {'man': 'he', 'woman': 'she'}.get(a['gender'], ''), 'out_age': str(a['age'] or ''),
                            'out_hair': a['hair'], 'out_glasses': a['glasses'], 'out_top': a['top']}

    def _estimate_gender(self, ports, ctl):
        """Man or woman, he or she, and about how old, from the biggest face in view: three looks 0.3 s apart, voted; fails when the looks disagree or no
        face is close enough (never guesses). InsightFace genderage model, accuracy on this camera unmeasured."""
        from yolo11_common.base_node import image_to_bgr
        mc = port_float(ports, 'min_conf', 0.6, lo=0.0, hi=1.0)
        readings = []
        for k in range(3):
            faces, img = self._fresh('faces'), self._fresh('image')
            big = [f for f in (faces.faces if faces else []) if f.confidence >= mc and f.x_max - f.x_min >= self.get_parameter('min_face_px').value]
            if big and img is not None:
                f = max(big, key=lambda f: (f.x_max - f.x_min) * (f.y_max - f.y_min))
                frame = image_to_bgr(img)
                sx, sy = frame.shape[1] / max(1, faces.image_width), frame.shape[0] / max(1, faces.image_height)
                x1, y1, x2, y2 = face_square((f.x_min * sx, f.y_min * sy, f.x_max * sx, f.y_max * sy), frame.shape[1], frame.shape[0])
                try:
                    readings.append(self.genderage.read(frame[y1:y2, x1:x2]))
                except RuntimeError as e:
                    return False, str(e)
            if k < 2:
                ctl.sleep(0.3)
        if not readings:
            return False, 'no face close enough to judge'
        gender, age = vote(readings)
        if not gender:
            return False, 'the looks disagree or are unclear'
        return True, f'{gender}, about {age}', {'out_value': gender, 'out_pronoun': 'he' if gender == 'man' else 'she', 'out_age': str(age)}

    def _next_object(self, ports, ctl):
        """The next object the arm eye sees that this task handles, and where it goes (param/object_categories.yaml)."""
        task = port_str(ports, 'task')
        try:
            if self._objcat is None:
                path = self.get_parameter('categories_file').value or os.path.join(
                    get_package_share_directory('framework_bringup'), 'param', 'object_categories.yaml')
                self._objcat = load_table(path)
        except (ValueError, PackageNotFoundError) as e:
            return False, str(e)
        rows = self._objcat.get(task)
        if not rows:
            return False, f'no objects configured for task {task!r} (known: {", ".join(sorted(self._objcat))})'
        m = self._fresh('arm_objects')
        if m is None:
            return False, 'no recent arm-eye object detections (tools/arm/arm_eye.sh)'
        o, e = pick_next(m.objects, rows, self._last_obj, port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0))
        if o is None:
            return False, f'no {task} object in view'
        self._last_obj = o.label
        return True, f"{o.label} ({e['group']}) -> {e['nav']} / {e['put']}", {
            'out_label': o.label, 'out_nav': e['nav'], 'out_put': e['put'], 'out_group': e['group']}

    def _features(self):
        return [f.strip() for f in self.get_parameter('describe_features').value.split(',') if f.strip()]

    def _seat_in_room(self, o, width):
        """A seat counts only when the lidar sees something within seat_max_m in its direction: a chair at the far wall is not in this room. 0 = no limit; no scan = kept."""
        limit = self.get_parameter('seat_max_m').value
        sc = self._fresh('scan', 1.0)
        if limit <= 0 or sc is None:
            return True
        w = max(1, width)
        bearing = ((o.x_min + o.x_max) / 2 - w / 2) / (w / 2)
        rad = -math.atan(bearing * math.tan(math.radians(self.get_parameter('hfov_deg').value) / 2.0))
        d = seat_distance(sc, rad, 0.1, self.get_parameter('scan_yaw_offset').value)
        return d is not None and d <= limit

    def _find_seat(self, ports, ctl):
        mc = port_float(ports, 'min_conf', 0.4, lo=0.0, hi=1.0)
        end = time.monotonic() + 2.0      # the detector can stall for a moment while the GPU is busy with the vision model: wait a little before saying nothing is seen
        while self._fresh('objects') is None and time.monotonic() < end and not ctl.cancelled:
            ctl.sleep(0.1)
        objs, pers = self._fresh('objects'), self._fresh('persons')
        if objs is None:
            return False, 'no recent object detections'
        seats = [(o.label, (o.x_min, o.y_min, o.x_max, o.y_max), o.confidence) for o in objs.objects
                 if o.label in ('chair', 'couch', 'bench') and self._seat_in_room(o, objs.image_width)]
        spots = free_spots(seats, [(p.x_min, p.y_min, p.x_max, p.y_max) for p in (pers.persons if pers else [])], min_conf=mc)
        if not spots:
            return False, 'no free seat in view'
        anchor, host = None, port_str(ports, 'host', '').strip()      # the host's box (seen in the last 3 s) is where the guest should sit next to
        if host:
            k = self._host_known() or self.book.by_name(host)
            if k is not None and k.box is not None and time.monotonic() - k.seen <= 3.0:
                anchor = (k.box[0] + k.box[2]) / 2
        spots = prefer_near(spots, anchor)
        label, cx, _, shared, _ = spots[0]
        w = max(1, objs.image_width)
        bearing = (cx - w / 2) / (w / 2)     # -1 left edge .. +1 right edge of the image: the free spot itself, not the middle of the couch
        place = ('free part of the ' if shared else '') + seat_place(label, bearing)
        radians = -math.atan(bearing * math.tan(math.radians(self.get_parameter('hfov_deg').value) / 2.0))      # + = turn left, as RotateBy takes it
        return True, f'free {place}', {'out_label': label, 'out_bearing': f'{bearing:.2f}', 'out_place': place, 'out_radians': f'{radians:.2f}'}

    def _remember_seats(self, ports, ctl):
        """Look around: note where every chair / couch / bench in view is (its heading), and where the host is. Call it after each turn."""
        if self.odom is None:
            return False, 'no odometry'
        objs = self._fresh('objects')
        if objs is None:
            return False, 'no recent object detections'
        mc, w, hf = port_float(ports, 'min_conf', 0.4, lo=0.0, hi=1.0), max(1, objs.image_width), self.get_parameter('hfov_deg').value
        for o in objs.objects:
            if o.label in ('chair', 'couch', 'bench') and o.confidence >= mc and self._seat_in_room(o, w):
                remember_seat(self.seat_mem, o.label, abs_yaw(self.odom[2], (o.x_min + o.x_max) / 2, w, hf))
        host = port_str(ports, 'host', '').strip()
        k = (self._host_known() or self.book.by_name(host)) if host else None
        if k is not None and k.box is not None and time.monotonic() - k.seen <= 3.0:
            self.host_heading = abs_yaw(self.odom[2], (k.box[0] + k.box[2]) / 2 * self._person_scale()[0], w, hf)
        return True, f'{len(self.seat_mem)} seats remembered'

    def _next_seat(self, ports, ctl):
        """The turn (out_radians, + = left) to the rank-th remembered seat, the ones nearest the host first; fails when there are fewer."""
        if self.odom is None or not self.seat_mem:
            return False, 'no remembered seats'
        order = seat_order(self.seat_mem, self.odom[2], self.host_heading)
        r = int(port_float(ports, 'rank', 0, lo=0, hi=20))
        if r >= len(order):
            return False, f'only {len(order)} remembered seats'
        label, heading = order[r]
        return True, f'{label} {turn_to(heading, self.odom[2]):.2f} rad away', {'out_radians': f'{turn_to(heading, self.odom[2]):.2f}', 'out_label': label}

    def _get_pose(self, ports, ctl):
        mc = port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0)
        ok = any(h and gestures.has_pose(h[-1][1], mc) for _, h in self._tracks(ports))
        return ok, 'pose visible' if ok else 'no usable pose'

    def _waving(self, ports, ctl):
        mc = port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0)
        up = port_bool(ports, 'raised', False)      # a hand held up (not swinging) counts too: customers often just raise a hand
        ok = any(gestures.waving(h, mc) or (up and gestures.hand_up_held(h, hand_raised, mc)) for _, h in self._tracks(ports))
        return ok, 'waving' if ok else 'not waving'

    def _pointing(self, ports, ctl):
        mc = port_float(ports, 'min_conf', 0.5, lo=0.0, hi=1.0)
        d = port_str(ports, 'direction', '')
        if d not in ('', 'left', 'right'):
            return False, "direction must be 'left' or 'right'"
        for _, h in self._tracks(ports):
            if h and (res := gestures.pointing(h[-1][1], mc, d)):
                return True, f'pointing {res}'
        return False, 'not pointing'


def main(args=None):
    run_executor(PoseExtension, args)


if __name__ == '__main__':
    main()
