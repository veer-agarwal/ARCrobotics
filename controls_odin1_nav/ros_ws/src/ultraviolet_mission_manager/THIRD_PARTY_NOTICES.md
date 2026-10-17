# Third-party reference notice

This package uses a clean-room Python implementation under Apache-2.0. Its
policy values and state branches were derived from this Team Ultraviolet
reference implementation:

- Repository: `git@gitlab.com:nyu-robomaster/nyu_rm_sentry.git`
- Branch: `cv-tensorrt-adapter`
- Commit: `11a24d8aa36d67cb55ef2d5186067a3c5facf2b4`
- Policy tree: `rm_decision_ws/rm_behavior_tree/config/center_attack_simple.xml`
- Match check: `rm_decision_ws/rm_behavior_tree/plugins/condition/is_game_time.cpp`
- Health check: `rm_decision_ws/rm_behavior_tree/plugins/condition/is_status_ok.cpp`

No BehaviorTree.CPP plugin, goal client, robot-control publisher, or motion
interface is copied into this package.
