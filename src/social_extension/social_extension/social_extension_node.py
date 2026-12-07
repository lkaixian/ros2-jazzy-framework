import json
import time

from audio_msgr.msg import Transcript
from audio_msgr.srv import Speak
from bt_common.executor_node import (call_service, ExtensionExecutor, PortError, port_bool,
                                     port_float, port_str, run_executor)
from face_recognition_msgr.srv import Enroll
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from face_recognition.gallery import valid_name
from social_extension.answers import (extract_age, extract_drink, extract_gender, extract_interest, common_interest, extract_items, extract_name, extract_place, heard_any, is_no,
                                         is_yes)
from social_extension.vocab import load_vocab

MAX_TEXT = 300


def render_text(text, person='', detail='', pron=''):
    """Substitute {person} (an unknown/empty name becomes "there"), {detail} and {pron} (he / she; empty = they, and "{pron} likes" becomes "they like"). Bounded length."""
    person = (person or '').strip()
    if person.lower() in ('', 'unknown'):
        person = 'there'
    pron = (pron or '').strip().lower()
    text = text.replace('{pron} likes', 'they like') if pron not in ('he', 'she') else text
    out = text.replace('{pron}', pron or 'they').replace('{person}', person).replace('{detail}', (detail or '').strip()).strip()
    if not out:
        raise PortError('text is empty')
    if len(out) > MAX_TEXT:
        raise PortError(f'text longer than {MAX_TEXT} characters')
    return out


class SocialExtension(ExtensionExecutor):
    def __init__(self):
        super().__init__('social_extension')
        for k, v in {'speak_service': 'tts/speak', 'stop_service': 'tts/stop',
                     'enroll_service': 'face/enroll', 'enroll_arm_service': 'face/enroll_arm', 'speak_timeout_sec': 30.0,
                     'enroll_timeout_sec': 10.0, 'transcript_topic': 'stt/transcript', 'events_topic': 'audio/events',
                     'vocab_file': ''}.items():
            self.declare_parameter(k, v)
        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.vocab = load_vocab(p('vocab_file'))      # '' = param/vocab.yaml of framework_bringup: names and drinks to snap what was heard to
        self.speak = self.create_client(Speak, p('speak_service'))
        self.stop = self.create_client(Trigger, p('stop_service'))
        self.enroll = self.create_client(Enroll, p('enroll_service'))
        self.enroll_arm = self.create_client(Enroll, p('enroll_arm_service'))      # EnrollFace source=arm: the arm camera, while the arm is tilted up at the guest
        self.handlers = {'Speak': self._speak, 'EnrollFace': self._enroll, 'ExtractOrder': self._extract_order, 'IsSet': self._is_set, 'CommonInterest': self._common_interest, 'AppendText': self._append, 'IsEmpty': self._is_empty,
                         'WaitForTranscript': self._listen, 'ExtractAnswer': self._extract,
                         'DetectSound': self._detect_sound, 'WaitForPhrase': self._wait_phrase}
        # latched flag: tells transcript_to_task to keep this answer out of bt/task
        self.capture = self.create_publisher(Bool, 'stt/capture', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.capture.publish(Bool(data=False))
        self._listening, self._heard = False, None
        self._sound = []                # (monotonic time, kind) of recent audio/events
        self.create_subscription(String, p('events_topic'), self._on_sound, 10)
        self.create_subscription(Transcript, p('transcript_topic'), self._on_transcript, 10)

    def _speak(self, ports, ctl):
        if port_bool(ports, 'skip_if_unknown', False):      # a value that was never remembered must not be spoken as "there"
            raw = port_str(ports, 'text')
            if ('{person}' in raw and ports.get('person', '').strip().lower() in ('', 'unknown')) or \
                    ('{detail}' in raw and not ports.get('detail', '').strip()):
                return True, 'nothing to say'
        text = render_text(port_str(ports, 'text'), ports.get('person', ''), ports.get('detail', ''), ports.get('pron', ''))
        req = Speak.Request(text=text, voice=ports.get('voice', ''),
                            blocking=port_bool(ports, 'wait', True))
        res, err = call_service(self.speak, req, ctl, self.get_parameter('speak_timeout_sec').value)
        if res is None:
            if err in ('cancelled', 'timeout'):
                self.stop.call_async(Trigger.Request())      # silence the robot
            return False, err
        return res.ok, res.error or 'spoken'

    def _on_transcript(self, m):
        if self._listening and m.is_final and m.text.strip():
            self._heard = m.text.strip()

    def _on_sound(self, m):
        try:
            self._sound = (self._sound + [(time.monotonic(), json.loads(m.data).get('kind', ''))])[-20:]
        except ValueError:
            pass

    def _detect_sound(self, ports, ctl):
        kind = port_str(ports, 'kind', 'doorbell')
        timeout = port_float(ports, 'timeout_ms', 30000.0, lo=500.0, hi=600000.0) / 1000
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if ctl.cancelled:
                return False, 'cancelled'
            if any(t >= start and k == kind for t, k in self._sound):
                return True, f'heard a {kind}'
            time.sleep(0.05)
        return False, f'no {kind} within {timeout:.0f} s'

    def _listen(self, ports, ctl):
        timeout = port_float(ports, 'timeout_ms', default=10000.0, lo=500.0, hi=60000.0) / 1000
        self._heard, self._listening = None, True
        self.capture.publish(Bool(data=True))
        try:
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if ctl.cancelled:
                    return False, 'cancelled'
                if self._heard:
                    return True, f'heard: {self._heard}', {'out_text': self._heard}
                time.sleep(0.05)
            return False, 'nobody answered'
        finally:
            self._listening = False
            self.capture.publish(Bool(data=False))

    def _wait_phrase(self, ports, ctl):
        """Listen (default 15 min) until a final transcript contains one of the words; other speech is ignored. The capture flag keeps
        these utterances from becoming tasks."""
        words = port_str(ports, 'words')
        if not words.strip():
            return False, 'words is empty'
        timeout = port_float(ports, 'timeout_ms', default=900000.0, lo=500.0, hi=3600000.0) / 1000
        self._heard, self._listening = None, True
        self.capture.publish(Bool(data=True))
        try:
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if ctl.cancelled:
                    return False, 'cancelled'
                heard, self._heard = self._heard, None
                if heard and heard_any(heard, words):
                    return True, f'heard: {heard}', {'out_text': heard}
                time.sleep(0.05)
            return False, f'did not hear {words!r}'
        finally:
            self._listening = False
            self.capture.publish(Bool(data=False))

    def _extract(self, ports, ctl):
        kind, text = port_str(ports, 'kind'), port_str(ports, 'text')
        if kind == 'yes':      # a yes/no question: succeeds on an affirmative answer, fails on no or anything unclear
            return (True, 'yes', {'out_value': 'yes'}) if is_yes(text) else (False, f'not a yes: {text!r}')
        if kind == 'anything':     # 'Is there anything else?': succeeds on an answer that adds something, fails on no / nothing / that's all / not heard
            return (False, f'nothing more: {text!r}') if is_no(text) else (True, 'more', {'out_value': text.strip()})
        if kind not in ('name', 'drink', 'interest', 'place', 'age', 'gender'):
            return False, "kind must be 'name', 'drink', 'interest', 'place', 'age', 'gender', 'yes' or 'anything'"
        v = self.vocab
        value = {'name': lambda t: extract_name(t, v['names'], v['strict_names'], v['snap_names']), 'drink': lambda t: extract_drink(t, v['drinks'], v['snap_drinks']),
                 'interest': extract_interest, 'place': extract_place, 'age': extract_age, 'gender': extract_gender}[kind](text)
        if not value:
            return False, f'no {kind} found in {text!r}'
        return True, f'{kind}: {value}', {'out_value': value}

    def _extract_order(self, ports, ctl):
        items = extract_items(port_str(ports, 'text'), self.vocab['menu'])
        out = {f'out_item{i + 1}': items[i] if i < len(items) else '' for i in range(3)}      # all three are always written: an unused one is '' (IsSet fails on it)
        return (True, 'items: ' + ', '.join(items), out) if items else (False, f'no menu item in {port_str(ports, "text")!r}', out)

    def _append(self, ports, ctl):
        a, b = ports.get('text', '').strip(), ports.get('add', '').strip()
        joined = f'{a} and {b}' if a and b else a or b
        return True, joined, {'out_text': joined}

    def _common_interest(self, ports, ctl):
        """Succeeds with out_text = a sentence naming an interest that two or more of the people (a / b / c, each with its interest) share; fails when nobody shares one."""
        text = common_interest([(ports.get(k, '').strip(), ports.get(f'{k}_interest', '').strip()) for k in 'abc'])
        return (True, text, {'out_text': text}) if text else (False, 'no shared interest')

    def _is_empty(self, ports, ctl):
        v = ports.get('value', '')
        return not v.strip(), f'value {v!r}'

    def _is_set(self, ports, ctl):
        v = ports.get('value', '')
        return bool(v.strip()), f'value {v!r}'

    def _enroll(self, ports, ctl):
        name = port_str(ports, 'person')
        if not valid_name(name):
            return False, f'invalid name {name!r}'
        source = port_str(ports, 'source', 'base')
        if source not in ('base', 'arm'):
            return False, "source must be 'base' or 'arm'"
        res, err = call_service(self.enroll_arm if source == 'arm' else self.enroll, Enroll.Request(name=name), ctl,
                                self.get_parameter('enroll_timeout_sec').value)
        ok, msg = (False, err) if res is None else (res.ok, res.message)
        if not ok and port_bool(ports, 'best_effort', False):      # a bonus step: a missing face must not end the plan
            return True, f'skipped, not enrolled: {msg}'
        return ok, msg


def main(args=None):
    run_executor(SocialExtension, args)


if __name__ == '__main__':
    main()
