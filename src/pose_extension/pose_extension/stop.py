"""When may the followed person stop the robot? A voice or hand signal counts only while that person is standing still. ROS-free.

Anyone in the room can say "stop", and the operator may wave at a crowd while walking: neither is an order. The robot stops for the word "stop" (or one of the given
phrases) or for a raised hand held up for `sign_sec`, but only when the tracked operator has hardly moved for `still_sec`. Without a known operator the voice stop
is accepted (a robot that cannot be stopped is worse).
shortcut: the voice cannot be tied to a speaker. The hand sign is five extended fingers on a raised hand (sign='five', from the hand-landmark model in hands.py) or, without that
model or when asked (sign='raised'), just a hand held above the shoulder.
"""
import math
import re
from collections import deque

L_SH, R_SH, L_WR, R_WR = 5, 6, 9, 10


def hand_raised(kps, min_conf=0.4):
    """A wrist clearly above its shoulder (more than half a shoulder width) and not far out to the side: an open hand held up. kps: [(x, y, conf)] COCO-17."""
    if len(kps) <= R_WR or min(kps[L_SH][2], kps[R_SH][2]) < min_conf:
        return False
    sw = math.hypot(kps[L_SH][0] - kps[R_SH][0], kps[L_SH][1] - kps[R_SH][1])
    if sw < 1e-3:
        return False
    for sh, wr in ((L_SH, L_WR), (R_SH, R_WR)):
        if kps[wr][2] >= min_conf and kps[sh][1] - kps[wr][1] > 0.5 * sw and abs(kps[wr][0] - kps[sh][0]) < 1.5 * sw:
            return True
    return False


class StopGate:
    def __init__(self, words=('stop',), still_sec=1.5, still_m=0.3, sign_sec=1.0, voice_window=2.0, grace=0.6, ask_after=0.0, ask_every=20.0):
        self.words, self.still_sec, self.still_m, self.sign_sec, self.voice_window, self.grace = list(words), still_sec, still_m, sign_sec, voice_window, grace
        self.pos, self.raised, self.voice_t, self.ignored = {}, {}, None, 0
        self.ask_after, self.ask_every, self.asked_t = ask_after, ask_every, -1e9      # ask_after 0 = never ask "have we arrived?"
        self.five, self.five_last = {}, {}      # when five extended fingers were first seen in a row, and last seen
        self.sign = 'raised'                    # 'five' | 'raised' | 'off': what counts as the hand sign

    def see(self, pid, pos, kps, now, fingers=None):
        """One frame of one person: pos = (x, y) in the odom frame or None; kps = their keypoints (may be empty); fingers = True when five extended fingers were
        seen on their raised hand in this frame, False/None when not (or not looked at))."""
        if pos is not None:
            h = self.pos.setdefault(pid, deque())
            h.append((now, pos[0], pos[1]))
            while h and now - h[0][0] > max(2 * self.still_sec, self.ask_after) + 1.0:
                h.popleft()
        if kps and hand_raised(kps):
            self.raised.setdefault(pid, now)
        else:
            self.raised.pop(pid, None)
        if fingers:
            self.five.setdefault(pid, now)
            self.five_last[pid] = now
        elif now - self.five_last.get(pid, -9.0) > self.grace:
            self.five.pop(pid, None)

    def heard(self, text, now):
        t = re.sub(r"[^a-z' ]", ' ', text.lower())
        if any(re.search(rf'\b{re.escape(w.strip().lower())}\b', t) for w in self.words if w.strip()):
            self.voice_t = now

    def still(self, pid, now, sec=None):
        """True when the person's position over the last `sec` (default `still_sec`) stayed within `still_m`; False when it moved or there is not enough history."""
        sec = sec or self.still_sec
        h = [p for p in self.pos.get(pid, ()) if now - p[0] <= sec]
        if len(h) < 3 or now - h[0][0] < 0.7 * sec:
            return False
        xs, ys = [p[1] for p in h], [p[2] for p in h]
        return math.hypot(max(xs) - min(xs), max(ys) - min(ys)) <= self.still_m

    def check(self, pid, now, ask=False):
        """'voice', 'sign', 'moving' (ask=True only: the stop word came while the operator walks: the caller asks "are you sure?"), 'unsure' (ask=True and ask_after set: the operator has stood still that long without a signal: the caller asks "have we arrived?") or '' (keep going).
        pid = the tracked operator (None = unknown)."""
        heard = self.voice_t is not None and now - self.voice_t <= self.voice_window
        if heard and (pid is None or self.still(pid, now)):
            return 'voice'
        if heard and ask:
            self.voice_t = None
            return 'moving'
        if heard:
            self.ignored += 1            # said while the operator was walking: not an order (counted, so a test or log can see it)
            self.voice_t = None
        since = {'five': self.five, 'raised': self.raised}.get(self.sign, {}).get(pid)
        if pid is not None and since is not None and now - since >= self.sign_sec and self.still(pid, now):
            return 'sign'
        if ask and self.ask_after and pid is not None and now - self.asked_t >= self.ask_every and self.still(pid, now, self.ask_after):
            self.asked_t = now
            return 'unsure'      # standing still for a while but said nothing: the caller asks "have we arrived?"
        return ''
