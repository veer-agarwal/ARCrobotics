"""The Sentry's health scale: real competition HP, a whole number from 0 to SENTRY_MAX_HP.

ARCC Season 2 gives the Sentry 400 HP in both the Sentry Tournament and 3v3. The referee's
RobotStatus.current_hp carries real HP, and every consumer reads it unscaled: the XML behavior
tree, the Navigation validation mission manager and the dashboard. No x100 or /100 anywhere.

This file is the Python source of truth. The ROS packages import it; the host code (arc_sim)
and the dashboard bridge load it from the checkout. The C++ copy is kSentryMaxHp in
include/sentry_sim/strategy.hpp; tests/unit/test_hp_scale.py checks that the two agree.
"""

SENTRY_MAX_HP = 400

# The default rules' retreat boundary (sentry_rules.xml "Low health retreat": hp lt 252), given
# to the Navigation validation mission manager too: 63 % of full health, the earlier 63-of-100.
VALIDATION_MINIMUM_HP = 252
