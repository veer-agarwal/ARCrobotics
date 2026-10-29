# Dashboard demonstration

Complete [Quickstart](../../../QUICKSTART.md) before the meeting. Use `./arc` from
the repository root and keep that terminal open.

1. Select **Sentry vs opponent**, Visual / Interactive, then Start. Show the
   tactical map, robot POV and Open Gazebo.
2. Select Browser WASD in Practice controls. Drive with W/S, A/D and Q/E;
   release keys to stop. Explain that tracking uses production aim software with
   ideal armor detections. Fire requires the optional shooter build; physical
   impacts do not yet update HP/ammo/heat.
3. Stop the run. Select **Jetson autonomy**, then Start. Show the map and POV.
   Send the baseline goal `(1.2, -0.7)`, or enable Click map to navigate and choose
   observed free space. Explain: mapping builds occupancy; localization supplies
   position; Nav2 plans and drives through the production MCU adapter.
4. State the boundary: Odin pose is ideal Gazebo emulation; the real estimator
   and image detector are not running. Match controls are placeholders.
5. Stop Simulation. Show the saved run and logs in Developer mode.

Use [Current status](../../../CURRENT_STATUS.md) for evidence and pending checks;
never describe an unverified AGX or Local Development run as passed.
