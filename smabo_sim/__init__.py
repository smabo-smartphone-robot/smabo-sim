"""smabo-sim: a simulated smabo-mcu.

smabo-sim replaces smabo-mcu board one-for-one. It speaks the same protocol
over the same channels, so the server (smabo-app, or smabo_server on a PC) and
smabo-web need no changes:

  * WebSocket client to the server (``ws://<server>:9090/``),
    publishing ``/odom``, ``/joint_states`` (servos and wheels),
    ``/scan`` and receiving ``/cmd_vel``, ``/joint_trajectory``.
  * REST config API (``GET/POST /config``, ``POST /mode``) for smabo-web.

Layers (see README):

  firmware  — ports of smabo-mcu logic (drive mixing, servo follower, publish
              rates, config/modes). Same behaviour as the real board.
  engine    — the simulated hardware (wheels, encoders, lidar, servos).
              Swappable: ``kinematic`` or ``mujoco``.
  world     — walls / obstacles from a YAML file; also exported as a Nav2 map.
"""

__version__ = "0.2.0"
