"""Which parts of the auto-aim stack a run starts, resolved in one place.

autoaim_sim.launch.py passes its launch arguments to `resolve` and acts on the flags. No launch or ROS
imports here, so the rules are unit-tested without Gazebo (test/test_components.py), and each default
lives in one place. sentry_sim/components.py does the same for the Odin1 simulation.

  standalone        false: a master launch owns the Gazebo world, the robot spawn,
                    robot_state_publisher, /clock and RViz. This run then starts only its own parts and
                    passes standalone:=false down to sim.launch.py.
  enable_autoaim    false: the scene only (Gazebo, the target and the ground-truth detector); no
                    CV_Detection nodes, no gimbal emulator, no scoring. Useful for working on the
                    simulated target or on a rendered camera without the aim stack.
  detection_source  ideal (default): the ground-truth detector feeds CV_Detection's tracker, as before.
                    rendered: also spawn the Gazebo camera at camera_pose, so a rendered-image detector
                    can be developed against it. Detections still come from the ground-truth detector
                    until such a detector exists; the launch says so.
  armor_truth       publish exact armor-panel poses on /sim/armor_truth (needs vision_msgs).
  truth_eval        measure the aim solution against that truth (needs armor_truth and the aim stack).
"""
DETECTION_SOURCES = ('ideal', 'rendered')
TRUE_WORDS = ('true', '1', 'yes', 'on')
AUTO_WORDS = ('auto', '')


def as_bool(value):
    return str(value).strip().lower() in TRUE_WORDS


def is_auto(value):
    return str(value).strip().lower() in AUTO_WORDS


def resolve(standalone='true', rviz='true', headless='false', lite='auto', enable_autoaim='true',
            detection_source='ideal', camera_mode='none', armor_truth='auto', truth_eval='auto',
            lite_env=False, vision_msgs_available=True):
    """Flags for one autoaim_sim.launch.py run, plus the warnings to log.

    Returns a dict of flags and a 'warnings' list of strings: an explicit request that cannot be met
    is reported, never silently dropped.
    """
    source = str(detection_source).strip().lower()
    if source not in DETECTION_SOURCES:
        raise ValueError('detection_source must be one of ' + ', '.join(DETECTION_SOURCES))
    alone = as_bool(standalone)
    headless_on = as_bool(headless)
    lite_on = lite_env if is_auto(lite) else as_bool(lite)
    aim_stack = as_bool(enable_autoaim)
    warnings = []

    truth_on = vision_msgs_available if is_auto(armor_truth) else as_bool(armor_truth)
    if truth_on and not vision_msgs_available:
        truth_on = False
        warnings.append('armor_truth needs vision_msgs, which is not installed: no armor ground truth '
                        'on this run. Install it with: sudo apt install ros-$ROS_DISTRO-vision-msgs')
    eval_on = truth_on and aim_stack if is_auto(truth_eval) else as_bool(truth_eval)
    if eval_on and not truth_on:
        eval_on = False
        warnings.append('truth_eval needs armor_truth (the /sim/armor_truth array): not evaluating')
    if eval_on and not aim_stack:
        eval_on = False
        warnings.append('truth_eval needs the aim stack (enable_autoaim:=true): not evaluating')

    camera_gazebo = source == 'rendered' or str(camera_mode).strip().lower() == 'gazebo'
    if source == 'rendered':
        warnings.append('detection_source:=rendered spawns the Gazebo camera and publishes its '
                        'CameraInfo, but the detections still come from the ground-truth detector: no '
                        'rendered-image detector is wired up yet')
    return {
        'aim_stack': aim_stack,
        'armor_truth': truth_on,
        'truth_eval': eval_on,
        'camera_gazebo': camera_gazebo,
        'detection_source': source,
        'rviz': as_bool(rviz) and not headless_on and not lite_on and alone,
        'sim_standalone': alone,
        'lite': lite_on,
        'warnings': warnings,
    }
