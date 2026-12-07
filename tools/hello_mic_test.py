#!/usr/bin/env python3
"""Mic check: say "hello" and the robot answers "Hi".
Needs `ros2 launch framework_bringup audio.launch.py` running (capture + stt + tts) and env.sh sourced.
Prints every transcript as "you said: ...", so it also shows what the STT heard when it does not react."""
import re

import rclpy
from audio_msgr.msg import Transcript
from rclpy.node import Node
from std_msgs.msg import String


class Hello(Node):
    def __init__(self):
        super().__init__('hello_mic_test')
        self.say = self.create_publisher(String, 'tts/say', 10)
        self.create_subscription(Transcript, 'stt/transcript', self._on, 10)

    def _on(self, m):
        print(f'you said: {m.text}   (conf {m.confidence:.2f})', flush=True)
        if re.search(r'\bhello\b', m.text.lower()):
            self.say.publish(String(data='Hi'))


def main():
    rclpy.init()
    n = Hello()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
