from types import SimpleNamespace as N

from bt_common.cmd_vel_mux import BumpRecovery, CmdVelMux, StopLatch


def _mux(max_resets=2):
    rec = BumpRecovery()
    stop = StopLatch()
    stop.event(('bumper', 1), True, 'bumper 1')
    stop.event(('bumper', 1), False)
    P = {'bump_auto_reset': True, 'bump_auto_max': max_resets, 'bump_auto_window_sec': 60.0}
    log = []
    m = N(get_parameter=lambda k: N(value=P[k]), recovery=rec, stop=stop, auto_resets=[], log=log,
          get_logger=lambda: N(warn=log.append, error=log.append), _drop_commands=lambda: None, _publish_state=lambda: None)
    return m, rec, stop


def test_the_latch_clears_only_after_the_recovery_ran_to_the_end():
    m, rec, stop = _mux()
    CmdVelMux._auto_reset(m)
    assert stop.latched                           # recovery never ran
    rec.begin(0.0, 1)
    while rec.cmd(100.0 if rec.phase is None else rec.t0 + 100.0) is not None:
        pass
    assert rec.finished
    CmdVelMux._auto_reset(m)
    assert not stop.latched and len(m.auto_resets) == 1


def test_a_cancelled_recovery_and_a_third_hit_stay_latched():
    m, rec, stop = _mux()
    rec.begin(0.0, 1)
    rec.cancel()
    CmdVelMux._auto_reset(m)
    assert stop.latched                           # cancelled (cliff / e-stop / second hit): not finished
    m, rec, stop = _mux(max_resets=0)
    rec.finished = True
    CmdVelMux._auto_reset(m)
    assert stop.latched                           # budget used up: a human decides


def test_a_pressed_bumper_or_a_cliff_is_never_cleared():
    m, rec, stop = _mux()
    rec.finished = True
    stop.event(('bumper', 1), True, 'bumper 1')   # still pressed
    CmdVelMux._auto_reset(m)
    assert stop.latched
    m, rec, stop = _mux()
    stop.reason = 'cliff 0'
    rec.finished = True
    CmdVelMux._auto_reset(m)
    assert stop.latched
