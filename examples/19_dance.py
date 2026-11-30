"""Choreography.

A timed list of moves. Set BEAT to your song's beat length and edit DANCE.

Run it:
    python3 19_dance.py --preview   # no drone: plot the path
    python3 19_dance.py --sim       # PX4 simulator
    python3 19_dance.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

BEAT = 1.0  # seconds per beat (60 bpm)

DANCE = [  # (move, arguments, beats)
    ("goto", (0.4, 0), 2),
    ("goto", (-0.4, 0), 2),
    ("turn", (90,), 1),
    ("goto", (0, 0.4), 2),
    ("goto", (0, -0.4), 2),
    ("turn", (-90,), 1),
    ("goto", (0, 0, 1.4), 2),
    ("goto", (0, 0, 0.8), 2),
]

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    start = drone.time()
    for i, (move, args, beats) in enumerate(DANCE):
        getattr(drone, move)(*args)
        target = start + BEAT * sum(b for _, _, b in DANCE[:i + 1])
        wait = target - drone.time()
        if wait > 0:
            drone.hover(wait)        # wait for the next beat
    drone.return_home()
    drone.land()
