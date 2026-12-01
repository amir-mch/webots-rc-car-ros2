"""Single-process synchronized Traffic Light manager for Webots City (RoboCup Rulebook v1.2).

Controls all 20 traffic lights across all 6 intersections from ONE lightweight Webots Robot
process (avoiding 20 separate Python interpreters on startup and keeping sim FPS high).

LED naming convention inside city_mat.wbt:
  tl_<junction_idx>_<NS|EW>_<dir>_<red|yellow|green>
"""

from controller import Robot

GREEN_SEC = 10.0
YELLOW_SEC = 3.0
HALF_CYCLE = GREEN_SEC + YELLOW_SEC
FULL_CYCLE = 2.0 * HALF_CYCLE

# Must match the 6 intersections in city_mat.wbt: (junction_id, approaches, cycle_offset_s)
INTERSECTIONS = [
    ("mid_center", ("n", "s", "e", "w"), 0.0),
    ("mid_right",  ("n", "s", "e", "w"), 6.0),
    ("top_center", ("n", "e", "w"),     13.0),
    ("top_right",  ("n", "e", "w"),      4.0),
    ("mid_left",   ("n", "s", "w"),      8.0),
    ("bot_center", ("s", "e", "w"),     10.0),
]


def main() -> None:
    robot = Robot()
    timestep = max(100, int(robot.getBasicTimeStep()) * 10)

    # Bind all LED devices once at startup
    lights = []
    for jid, dirs, offset_s in INTERSECTIONS:
        for d in dirs:
            grp = "NS" if d in ("n", "s") else "EW"
            prefix = f"tl_{jid}_{d}"
            r_led = robot.getDevice(f"{prefix}_red")
            y_led = robot.getDevice(f"{prefix}_yellow")
            g_led = robot.getDevice(f"{prefix}_green")
            if r_led or y_led or g_led:
                lights.append((grp, offset_s, r_led, y_led, g_led))

    last_states = [None] * len(lights)
    while robot.step(timestep) != -1:
        sim_t = robot.getTime()
        for idx, (grp, offset_s, r_led, y_led, g_led) in enumerate(lights):
            t = (sim_t + offset_s) % FULL_CYCLE
            if grp == "EW":
                t = (t + HALF_CYCLE) % FULL_CYCLE

            if t < GREEN_SEC:
                state = "GREEN"
            elif t < HALF_CYCLE:
                state = "YELLOW"
            else:
                state = "RED"

            if state != last_states[idx]:
                if r_led:
                    r_led.set(1 if state == "RED" else 0)
                if y_led:
                    y_led.set(1 if state == "YELLOW" else 0)
                if g_led:
                    g_led.set(1 if state == "GREEN" else 0)
                last_states[idx] = state


if __name__ == "__main__":
    main()
