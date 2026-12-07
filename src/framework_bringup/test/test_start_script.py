"""tools/start.sh: what it would start, and that it never switches real motion on by itself (--list starts nothing)."""
import os
import subprocess

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..')
SCRIPT = os.path.join(ROOT, 'tools', 'start.sh')


def run(*args):
    return subprocess.run(['bash', SCRIPT, *args, '--list'], capture_output=True, text=True, timeout=30)


def test_a_task_is_dry_unless_move_is_asked_for():
    assert 'gpsr.launch.py dry_run:=true' in run('task', 'gpsr').stdout
    assert 'dry_run:=false' not in run('task', 'gpsr').stdout
    assert 'gpsr.launch.py dry_run:=false' in run('task', 'gpsr', '--move').stdout


def test_the_arm_profile_starts_the_camera_detector_and_arm_extension_but_not_the_arm_driver():
    out = run('arm').stdout
    assert 'enable_camera:=true' in out and 'perception.launch.py' in out and 'enable_arm:=true' in out
    assert 'arm_up.sh' in out.split('realsense')[0]            # only as the note that says to run it yourself
    assert 'tools/arm/arm_eye.sh' not in out and 'tools/arm/arm_eye.sh' in run('arm', '--oak').stdout


def test_every_task_launch_it_names_exists_and_an_unknown_task_is_refused():
    for t in 'gpsr egpsr inspection receptionist restaurant help_me_carry storing_groceries clean_the_table give_me_a_hand robocup'.split():
        assert os.path.exists(os.path.join(ROOT, 'src', 'framework_bringup', 'launch', f'{t}.launch.py')), t
        assert f'{t}.launch.py' in run('task', t).stdout
    assert run('task', 'nope').returncode == 2


def test_the_reception_task_starts_the_arm_driver_before_the_launch():
    out = run('task', 'edu_reception', '--list', '--map', os.path.join(ROOT, 'README.md'), '--host', 'John', '--drink', 'milk').stdout
    assert out.index('arm_up    tools/arm/arm_up.sh') < out.index('edu_reception.launch.py')


def test_the_reception_task_takes_the_map_pose_and_host_facts_and_refuses_without_them(tmp_path):
    import json
    import re
    m = tmp_path / 'arena.yaml'
    m.write_text('image: a.pgm\n')
    out = run('task', 'edu_reception', '--list', '--map', str(m), '--pose', '0.5,-2.6,1.5', '--host', 'Mary Ann', '--drink', 'orange juice', '--pron', 'she')
    line = [x for x in out.stdout.splitlines() if x.startswith('edu_reception')][0]
    assert f'map:={m}' in line and 'initial_pose:=0.5,-2.6,1.5' in line and 'dry_run:=true' in line
    args = json.loads(re.search(r"start_spec:='(.*)'", line).group(1))['steps'][0]['args']
    assert args['host'] == 'Mary Ann' and args['host_drink'] == 'orange juice' and args['host_pron'] == 'she'
    assert run('task', 'edu_reception', '--list').returncode == 2                                  # no map
    assert run('task', 'edu_reception', '--list', '--map', str(m), '--host', 'x";rm', '--drink', 'b').returncode == 2


def test_find_my_mates_is_gone_from_the_start_script():
    assert run('task', 'edu_mates', '--list').returncode == 2
