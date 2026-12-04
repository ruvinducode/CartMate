"""
CartMate Phase 2.5.3.7 — Offline Map-Rendering Safety Guard Tests
=================================================================
Verifies that synchronous periodic `lidar_mapper.save_map_image()` rendering in
`main.py` is skipped during active autonomous movement, obstacle recovery,
emergency stop, and any unknown/ambiguous state, while remaining available when
stationary or after destination arrival under the existing 2.0 s throttle.

Strictly offline: uses mocks and real NavigationController state transitions
without executing `main.main()` or touching hardware or disk `map.png`.
"""

import os
import threading
import unittest

import config
import main
from navigation.navigation_controller import NavigationController
from navigation.obstacle_detector import ObstacleDetector
from navigation.odometry import LidarOdometryTracker
from navigation.path_planner import PathPlanner


class _SpyMapper:
    """Mock LidarMapper recording save_map_image calls without Matplotlib/disk I/O."""

    def __init__(self) -> None:
        self.calls = []

    def save_map_image(self, file_path="map.png", cart_pose=None, waypoints=None, active_idx=0):
        self.calls.append({
            "file_path": file_path,
            "cart_pose": cart_pose,
            "waypoints": waypoints,
            "active_idx": active_idx,
        })


def _make_offline_nav_controller(*, enforce_candidate_coverage: bool = True) -> NavigationController:
    detector = ObstacleDetector(port=None, safe_distance_m=0.20)
    planner = PathPlanner(0.0, 0.0, 0.0)
    tracker = LidarOdometryTracker(0.0, 0.0, 0.0)
    return NavigationController(
        planner,
        detector,
        tracker,
        enforce_candidate_coverage=enforce_candidate_coverage,
    )


class TestMapRenderSafetyGuard(unittest.TestCase):
    """Offline tests for Phase 2.5.3.7 fail-closed map-rendering guard."""

    # ------------------------------------------------------------------ #
    # 1. Active autonomous movement skips periodic rendering              #
    # ------------------------------------------------------------------ #

    def test_active_autonomous_movement_skips_rendering(self) -> None:
        nav = _make_offline_nav_controller()
        nav.reset_target(2.0, 0.0, now=100.0)
        clear_scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        # Active forward driving via real NavigationController.compute_step()
        cmd, action, _ = nav.compute_step(
            scan=clear_scan,
            us_data=fresh_us,
            target_x=2.0,
            target_y=0.0,
            is_emergency_stop=False,
            now=100.1,
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(action, "DRIVING_FORWARD")

        mapper = _SpyMapper()
        last_t = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=105.0,
            last_map_render_time=0.0,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[{"target_x": 2.0, "target_y": 0.0}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(mapper.calls, [])
        self.assertEqual(last_t, 0.0)

        # Explicitly verify every active motion & obstacle recovery action is skipped
        active_actions = (
            "INITIAL_FORWARD",
            "DRIVING_FORWARD",
            "ALIGNING_HEADING",
            "CORRECTING_DRIFT",
            "STEERING",
            "OBSTACLE_HALT",
            "OBSTACLE_BLOCKED",
            "OBSTACLE_AVOIDING",
            "LOCALIZATION_UNCERTAINTY",
            "WAITING_FOR_SENSORS",
            "REVERSE_SAFETY_HALT",
            "CANCELLED",
        )
        for act in active_actions:
            self.assertFalse(
                main.should_render_map_image(
                    current_action=act,
                    nav_controller=nav,
                    is_moving=False,
                    estop_active=False,
                ),
                f"Expected rendering to be skipped during {act}",
            )

    # ------------------------------------------------------------------ #
    # 2. Stationary state permits rendering                               #
    # ------------------------------------------------------------------ #

    def test_stationary_waiting_for_waypoints_permits_rendering(self) -> None:
        nav = _make_offline_nav_controller()
        # Default startup controller state: IDLE / IDLE / not moving
        self.assertEqual(nav.command_in_progress, "IDLE")
        self.assertEqual(nav.obstacle_state, "IDLE")
        self.assertFalse(nav.tracker.is_moving)

        self.assertTrue(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav,
                is_moving=False,
                estop_active=False,
            )
        )

        mapper = _SpyMapper()
        new_t = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=10.0,
            last_map_render_time=0.0,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)
        self.assertEqual(new_t, 10.0)

    # ------------------------------------------------------------------ #
    # 3. Arrived / destination-complete state permits rendering           #
    # ------------------------------------------------------------------ #

    def test_arrived_and_all_goals_reached_permit_rendering(self) -> None:
        nav = _make_offline_nav_controller()
        nav.reset_target(0.10, 0.0, now=100.0)
        clear_scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        # Within reach_tolerance (0.25 m) -> REACHED / TARGET_REACHED
        cmd, action, _ = nav.compute_step(
            scan=clear_scan,
            us_data=fresh_us,
            target_x=0.10,
            target_y=0.0,
            is_emergency_stop=False,
            now=100.1,
        )
        self.assertEqual(cmd, "REACHED")
        self.assertEqual(action, "TARGET_REACHED")
        self.assertTrue(nav.arrival_reached)

        # Both TARGET_REACHED and ALL_GOALS_REACHED must permit rendering
        for arrived_action in ("TARGET_REACHED", "ALL_GOALS_REACHED"):
            mapper = _SpyMapper()
            new_t = main.maybe_save_map_image(
                lidar_mapper=mapper,
                now=105.0,
                last_map_render_time=100.0,
                cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
                waypoints=[{"target_x": 0.10, "target_y": 0.0}],
                active_idx=0,
                current_action=arrived_action,
                nav_controller=nav,
                is_moving=False,
                estop_active=False,
            )
            self.assertEqual(len(mapper.calls), 1, f"Expected render on {arrived_action}")
            self.assertEqual(new_t, 105.0)

    # ------------------------------------------------------------------ #
    # 4. Unknown, ambiguous, or inconsistent states fail closed           #
    # ------------------------------------------------------------------ #

    def test_unknown_or_ambiguous_states_fail_closed(self) -> None:
        nav = _make_offline_nav_controller()

        # Unknown / None / empty actions
        for bad_action in (None, "", "IDLE", "UNKNOWN_STATE", "CUSTOM_MOVING", 123):
            self.assertFalse(
                main.should_render_map_image(
                    current_action=bad_action,
                    nav_controller=nav,
                    is_moving=False,
                    estop_active=False,
                )
            )

        # Missing controller
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=None,
                is_moving=False,
                estop_active=False,
            )
        )

        # Ambiguous non-bool is_moving or estop_active
        for ambiguous in (None, 0, "false", True):
            self.assertFalse(
                main.should_render_map_image(
                    current_action="WAITING_FOR_WAYPOINTS",
                    nav_controller=nav,
                    is_moving=ambiguous,
                    estop_active=False,
                )
            )
            self.assertFalse(
                main.should_render_map_image(
                    current_action="WAITING_FOR_WAYPOINTS",
                    nav_controller=nav,
                    is_moving=False,
                    estop_active=ambiguous,
                )
            )

        # Missing waypoints while controller still commands movement -> MUST NOT assume stationary
        nav_moving_cmd = _make_offline_nav_controller()
        nav_moving_cmd.command_in_progress = "MOVE_FORWARD"
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_moving_cmd,
                is_moving=False,
                estop_active=False,
            )
        )

        # Non-IDLE obstacle state -> MUST NOT render
        nav_obs = _make_offline_nav_controller()
        nav_obs.obstacle_state = "STOPPED"
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_obs,
                is_moving=False,
                estop_active=False,
            )
        )

        # Odometry tracker still reporting is_moving=True -> MUST NOT render
        nav_trk = _make_offline_nav_controller()
        nav_trk.tracker.is_moving = True
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_trk,
                is_moving=False,
                estop_active=False,
            )
        )

        # Arrived action string without nav_controller.arrival_reached == True -> MUST NOT render
        nav_unconfirmed = _make_offline_nav_controller()
        nav_unconfirmed.command_in_progress = "REACHED"
        nav_unconfirmed.arrival_reached = False
        self.assertFalse(
            main.should_render_map_image(
                current_action="ALL_GOALS_REACHED",
                nav_controller=nav_unconfirmed,
                is_moving=False,
                estop_active=False,
            )
        )

    # ------------------------------------------------------------------ #
    # 5. Existing 2.0 s throttle respected                                #
    # ------------------------------------------------------------------ #

    def test_existing_two_second_throttle_respected(self) -> None:
        nav = _make_offline_nav_controller()
        mapper = _SpyMapper()

        # First call at t=10.0 renders
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=10.0,
            last_map_render_time=0.0,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)
        self.assertEqual(t_last, 10.0)

        # Call at t=11.9 (< 2.0s elapsed) -> throttled
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=11.9,
            last_map_render_time=t_last,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)
        self.assertEqual(t_last, 10.0)

        # Call at t=12.0 (>= 2.0s elapsed) -> renders again
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=12.0,
            last_map_render_time=t_last,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 2)
        self.assertEqual(t_last, 12.0)

    # ------------------------------------------------------------------ #
    # 6. Emergency stop, Shadow default-off & zero background threads     #
    # ------------------------------------------------------------------ #

    def test_estop_blocks_rendering_and_no_extra_threads_or_shadow_default_change(self) -> None:
        nav = _make_offline_nav_controller()
        mapper = _SpyMapper()
        threads_before = threading.active_count()

        # E-stop active must never trigger synchronous rendering
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=10.0,
            last_map_render_time=0.0,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="EMERGENCY_STOP",
            nav_controller=nav,
            is_moving=False,
            estop_active=True,
        )
        self.assertEqual(mapper.calls, [])
        self.assertEqual(t_last, 0.0)

        # Even if action were stationary, estop_active=True still blocks rendering
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav,
                is_moving=False,
                estop_active=True,
            )
        )

        # Shadow Mode remains disabled by default unless env opts in
        if "CARTMATE_SHADOW_MODE" not in os.environ:
            self.assertFalse(config.SHADOW_MODE_ENABLED)

        # Zero background threads spawned by guard/helper
        self.assertEqual(threading.active_count(), threads_before)

    # ------------------------------------------------------------------ #
    # 7. Strict tracker state validation (Phase 2.5.3.9 — L1)             #
    # ------------------------------------------------------------------ #

    def test_strict_tracker_state_validation(self) -> None:
        class _DummyControllerNoTracker:
            command_in_progress = "IDLE"
            obstacle_state = "IDLE"
            arrival_reached = False

        class _DummyTrackerNoAttr:
            pass

        class _DummyTrackerWithValue:
            def __init__(self, val) -> None:
                self.is_moving = val

        # 7a. Missing nav_controller -> rejected
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=None,
                is_moving=False,
                estop_active=False,
            )
        )

        # 7b. Missing nav_controller.tracker attribute -> rejected
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=_DummyControllerNoTracker(),
                is_moving=False,
                estop_active=False,
            )
        )

        # 7c. nav_controller.tracker is None -> rejected
        nav_none_tracker = _make_offline_nav_controller()
        nav_none_tracker.tracker = None  # type: ignore[assignment]
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_none_tracker,
                is_moving=False,
                estop_active=False,
            )
        )

        # 7d. tracker.is_moving attribute missing -> rejected
        nav_missing_attr = _make_offline_nav_controller()
        nav_missing_attr.tracker = _DummyTrackerNoAttr()  # type: ignore[assignment]
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_missing_attr,
                is_moving=False,
                estop_active=False,
            )
        )

        # 7e. tracker.is_moving is None, non-bool (0, 1, "", "false", []), or True -> rejected
        for invalid_val in (None, 0, 1, "", "false", [], True):
            nav_bad = _make_offline_nav_controller()
            nav_bad.tracker = _DummyTrackerWithValue(invalid_val)  # type: ignore[assignment]
            self.assertFalse(
                main.should_render_map_image(
                    current_action="WAITING_FOR_WAYPOINTS",
                    nav_controller=nav_bad,
                    is_moving=False,
                    estop_active=False,
                ),
                f"Expected rejection for tracker.is_moving={invalid_val!r}",
            )

        # 7f. tracker.is_moving is strictly False -> permitted when all other checks hold
        nav_ok = _make_offline_nav_controller()
        self.assertIs(nav_ok.tracker.is_moving, False)
        self.assertTrue(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_ok,
                is_moving=False,
                estop_active=False,
            )
        )

    # ------------------------------------------------------------------ #
    # 8. Sequential navigation lifecycle transitions (Phase 2.5.3.9 — L4) #
    # ------------------------------------------------------------------ #

    def test_sequential_navigation_lifecycle_transitions(self) -> None:
        # Disable candidate coverage solely in this synthetic single-ray obstacle
        # lifecycle test so OBSTACLE_AVOIDING is exercised for map-render gating.
        nav = _make_offline_nav_controller(enforce_candidate_coverage=False)
        mapper = _SpyMapper()
        clear_scan_1 = [(15, float(i * 5), 3000.0) for i in range(72)]
        # Shifted front returns simulating real forward motion between ticks
        clear_scan_2 = [
            (15, float(i * 5), 2920.0 if (i * 5 <= 30 or i * 5 >= 330) else 3000.0)
            for i in range(72)
        ]
        blocked_scan = [
            (15, float(i * 5), 150.0 if (i * 5 == 0) else 3000.0)
            for i in range(72)
        ]
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        # Step 1: Stationary waiting state -> rendering permitted (and throttled within 2.0 s)
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=10.0,
            last_map_render_time=0.0,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)
        self.assertEqual(t_last, 10.0)

        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=11.0,
            last_map_render_time=t_last,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)

        # Step 2: Movement begins (initial forward launch) -> rendering blocked even past 2.0 s
        nav.reset_target(2.0, 0.0, now=15.0)
        cmd, action, _ = nav.compute_step(
            scan=clear_scan_1, us_data=fresh_us, target_x=2.0, target_y=0.0, now=15.1
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(action, "DRIVING_FORWARD")
        _, is_moving, pose = nav.update_odometry(
            scan=clear_scan_1, cmd=cmd, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1
        )
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=15.1,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": 2.0, "target_y": 0.0}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=bool(is_moving),
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)

        # Step 3: Movement acknowledged & tracker actively reports moving -> rendering blocked
        cmd, action, _ = nav.compute_step(
            scan=clear_scan_2, us_data=fresh_us, target_x=2.0, target_y=0.0, now=15.2
        )
        _, is_moving, pose = nav.update_odometry(
            scan=clear_scan_2, cmd=cmd, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1
        )
        self.assertTrue(bool(is_moving))
        self.assertTrue(bool(nav.tracker.is_moving))
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=15.2,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": 2.0, "target_y": 0.0}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=bool(is_moving),
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)

        # Step 4: Obstacle halt (STOP / OBSTACLE_HALT) -> rendering blocked
        cmd, action, _ = nav.compute_step(
            scan=blocked_scan, us_data=fresh_us, target_x=2.0, target_y=0.0, now=15.5
        )
        self.assertEqual(cmd, "STOP")
        self.assertEqual(action, "OBSTACLE_HALT")
        self.assertEqual(nav.obstacle_state, "STOPPED")
        _, is_moving, pose = nav.update_odometry(
            scan=blocked_scan, cmd=cmd, ack="ACK:STOP", dt=0.1
        )
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=15.5,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": 2.0, "target_y": 0.0}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=bool(is_moving),
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)

        # Step 5: Obstacle recovery / avoidance turn -> rendering blocked
        cmd, action, _ = nav.compute_step(
            scan=blocked_scan, us_data=fresh_us, target_x=2.0, target_y=0.0, now=16.0
        )
        self.assertIn(cmd, ("TURN_LEFT", "TURN_RIGHT"))
        self.assertEqual(action, "OBSTACLE_AVOIDING")
        self.assertEqual(nav.obstacle_state, "AVOIDING")
        _, is_moving, pose = nav.update_odometry(
            scan=blocked_scan, cmd=cmd, ack=f"ACK: EXECUTING_{cmd}", dt=0.1
        )
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=16.0,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": 2.0, "target_y": 0.0}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=bool(is_moving),
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)

        # Step 5b: Obstacle clears & forward driving resumes -> rendering blocked
        cmd, action, _ = nav.compute_step(
            scan=clear_scan_1, us_data=fresh_us, target_x=2.0, target_y=0.0, now=17.2
        )
        self.assertEqual(cmd, "MOVE_FORWARD")
        self.assertEqual(action, "DRIVING_FORWARD")
        _, is_moving, pose = nav.update_odometry(
            scan=clear_scan_1, cmd=cmd, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1
        )
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=17.2,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": 2.0, "target_y": 0.0}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=bool(is_moving),
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 1)

        # Step 6: Target reached with authoritative arrival & stationary signals -> permitted
        cur_pose = nav.tracker.get_pose()
        cmd, action, _ = nav.compute_step(
            scan=clear_scan_1,
            us_data=fresh_us,
            target_x=cur_pose["x"] + 0.05,
            target_y=cur_pose["y"],
            now=18.0,
        )
        self.assertEqual(cmd, "REACHED")
        self.assertEqual(action, "TARGET_REACHED")
        self.assertTrue(nav.arrival_reached)
        _, is_moving, pose = nav.update_odometry(
            scan=clear_scan_1, cmd=cmd, ack="ACK:REACHED", dt=0.1
        )
        self.assertIs(is_moving, False)
        self.assertIs(nav.tracker.is_moving, False)

        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=18.0,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": cur_pose["x"] + 0.05, "target_y": cur_pose["y"]}],
            active_idx=0,
            current_action=action,
            nav_controller=nav,
            is_moving=bool(is_moving),
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 2)
        self.assertEqual(t_last, 18.0)

        # Throttled at t=19.0 (< 2.0 s), permitted again on ALL_GOALS_REACHED at t=20.1
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=19.0,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": cur_pose["x"] + 0.05, "target_y": cur_pose["y"]}],
            active_idx=1,
            current_action="ALL_GOALS_REACHED",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 2)

        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=20.1,
            last_map_render_time=t_last,
            cart_pose=pose,
            waypoints=[{"target_x": cur_pose["x"] + 0.05, "target_y": cur_pose["y"]}],
            active_idx=1,
            current_action="ALL_GOALS_REACHED",
            nav_controller=nav,
            is_moving=False,
            estop_active=False,
        )
        self.assertEqual(len(mapper.calls), 3)
        self.assertEqual(t_last, 20.1)

    # ------------------------------------------------------------------ #
    # 9. Contradictory arrival signals (Phase 2.5.3.9 — L4)               #
    # ------------------------------------------------------------------ #

    def test_contradictory_arrival_signals_block_rendering(self) -> None:
        clear_scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        def make_arrived_nav() -> NavigationController:
            nav = _make_offline_nav_controller()
            nav.reset_target(0.05, 0.0, now=100.0)
            cmd, action, _ = nav.compute_step(
                scan=clear_scan, us_data=fresh_us, target_x=0.05, target_y=0.0, now=100.1
            )
            self.assertEqual(cmd, "REACHED")
            self.assertEqual(action, "TARGET_REACHED")
            nav.update_odometry(scan=clear_scan, cmd=cmd, ack="ACK:REACHED", dt=0.1)
            return nav

        for arrived_action in ("TARGET_REACHED", "ALL_GOALS_REACHED"):
            # Baseline arrived controller qualifies
            nav_ok = make_arrived_nav()
            self.assertTrue(
                main.should_render_map_image(
                    current_action=arrived_action,
                    nav_controller=nav_ok,
                    is_moving=False,
                    estop_active=False,
                )
            )

            # 9a. is_moving is True
            self.assertFalse(
                main.should_render_map_image(
                    current_action=arrived_action,
                    nav_controller=make_arrived_nav(),
                    is_moving=True,
                    estop_active=False,
                )
            )

            # 9b. tracker.is_moving is True
            nav_trk = make_arrived_nav()
            nav_trk.tracker.is_moving = True
            self.assertFalse(
                main.should_render_map_image(
                    current_action=arrived_action,
                    nav_controller=nav_trk,
                    is_moving=False,
                    estop_active=False,
                )
            )

            # 9c. Active movement command_in_progress
            for active_cmd in ("MOVE_FORWARD", "MOVE_BACKWARD", "TURN_LEFT", "TURN_RIGHT"):
                nav_cmd = make_arrived_nav()
                nav_cmd.command_in_progress = active_cmd
                self.assertFalse(
                    main.should_render_map_image(
                        current_action=arrived_action,
                        nav_controller=nav_cmd,
                        is_moving=False,
                        estop_active=False,
                    ),
                    f"Expected block for {arrived_action} with {active_cmd}",
                )

            # 9d. obstacle_state != IDLE
            for obs_state in ("STOPPED", "AVOIDING", "REVERSING", None):
                nav_obs = make_arrived_nav()
                nav_obs.obstacle_state = obs_state  # type: ignore[assignment]
                self.assertFalse(
                    main.should_render_map_image(
                        current_action=arrived_action,
                        nav_controller=nav_obs,
                        is_moving=False,
                        estop_active=False,
                    ),
                    f"Expected block for {arrived_action} with obstacle_state={obs_state!r}",
                )

            # 9e. arrival_reached is not True
            for bad_arr in (False, None, 1, "yes"):
                nav_arr = make_arrived_nav()
                nav_arr.arrival_reached = bad_arr  # type: ignore[assignment]
                self.assertFalse(
                    main.should_render_map_image(
                        current_action=arrived_action,
                        nav_controller=nav_arr,
                        is_moving=False,
                        estop_active=False,
                    ),
                    f"Expected block for {arrived_action} with arrival_reached={bad_arr!r}",
                )

            # 9f. E-stop active
            self.assertFalse(
                main.should_render_map_image(
                    current_action=arrived_action,
                    nav_controller=make_arrived_nav(),
                    is_moving=False,
                    estop_active=True,
                )
            )

    # ------------------------------------------------------------------ #
    # 10. Interrupted movement / stale tracker (Phase 2.5.3.9 — L4)       #
    # ------------------------------------------------------------------ #

    def test_interrupted_movement_with_stale_tracker_blocks_waiting_state(self) -> None:
        nav = _make_offline_nav_controller()
        nav.reset_target(2.0, 0.0, now=100.0)
        scan_1 = [(15, float(i * 5), 3000.0) for i in range(72)]
        scan_2 = [
            (15, float(i * 5), 2920.0 if (i * 5 <= 30 or i * 5 >= 330) else 3000.0)
            for i in range(72)
        ]
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        # Drive two ticks so tracker.is_moving genuinely becomes True via real update_odometry()
        cmd1, _, _ = nav.compute_step(scan=scan_1, us_data=fresh_us, target_x=2.0, target_y=0.0, now=100.1)
        nav.update_odometry(scan=scan_1, cmd=cmd1, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1)
        cmd2, _, _ = nav.compute_step(scan=scan_2, us_data=fresh_us, target_x=2.0, target_y=0.0, now=100.2)
        nav.update_odometry(scan=scan_2, cmd=cmd2, ack="ACK: EXECUTING_MOVE_FORWARD", dt=0.1)
        self.assertTrue(bool(nav.tracker.is_moving))

        # Simulate interruption/cancellation: waypoints cleared, main loop resets local is_moving=False
        # and enters CANCELLED or subsequently WAITING_FOR_WAYPOINTS without resetting tracker
        mapper = _SpyMapper()
        for post_interrupt_action in ("CANCELLED", "WAITING_FOR_WAYPOINTS"):
            t_last = main.maybe_save_map_image(
                lidar_mapper=mapper,
                now=110.0,
                last_map_render_time=0.0,
                cart_pose=nav.tracker.get_pose(),
                waypoints=[],
                active_idx=0,
                current_action=post_interrupt_action,
                nav_controller=nav,
                is_moving=False,
                estop_active=False,
            )
            self.assertEqual(mapper.calls, [])
            self.assertEqual(t_last, 0.0)

        # Even if command_in_progress were reset to STOP while tracker.is_moving stayed True -> STILL blocked
        nav.command_in_progress = "STOP"
        nav.obstacle_state = "IDLE"
        self.assertFalse(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav,
                is_moving=False,
                estop_active=False,
            )
        )

    # ------------------------------------------------------------------ #
    # 11. Mid-iteration E-stop blocks otherwise qualified states          #
    # ------------------------------------------------------------------ #

    def test_mid_iteration_estop_blocks_otherwise_qualified_states(self) -> None:
        clear_scan = [(15, float(i * 5), 3000.0) for i in range(72)]
        fresh_us = {"F": 200.0, "B": 200.0, "L": 200.0, "R": 200.0, "is_fresh": True}

        # Case 1: Qualified stationary state -> mid-iteration E-stop activates right before render
        nav_idle = _make_offline_nav_controller()
        self.assertTrue(
            main.should_render_map_image(
                current_action="WAITING_FOR_WAYPOINTS",
                nav_controller=nav_idle,
                is_moving=False,
                estop_active=False,
            )
        )
        mapper = _SpyMapper()
        t_last = main.maybe_save_map_image(
            lidar_mapper=mapper,
            now=20.0,
            last_map_render_time=0.0,
            cart_pose={"x": 0.0, "y": 0.0, "theta": 0.0},
            waypoints=[],
            active_idx=0,
            current_action="WAITING_FOR_WAYPOINTS",
            nav_controller=nav_idle,
            is_moving=False,
            estop_active=True,
        )
        self.assertEqual(mapper.calls, [])
        self.assertEqual(t_last, 0.0)

        # Case 2: compute_step() returned TARGET_REACHED, then E-stop fires before render guard
        nav_arr = _make_offline_nav_controller()
        nav_arr.reset_target(0.05, 0.0, now=100.0)
        cmd, action, _ = nav_arr.compute_step(
            scan=clear_scan, us_data=fresh_us, target_x=0.05, target_y=0.0, now=100.1
        )
        self.assertEqual(cmd, "REACHED")
        self.assertEqual(action, "TARGET_REACHED")
        _, is_moving, pose = nav_arr.update_odometry(
            scan=clear_scan, cmd=cmd, ack="ACK:REACHED", dt=0.1
        )
        # Without E-stop it qualifies
        self.assertTrue(
            main.should_render_map_image(
                current_action=action,
                nav_controller=nav_arr,
                is_moving=bool(is_moving),
                estop_active=False,
            )
        )
        # With mid-iteration E-stop active -> strictly blocked
        for qualified_action in ("TARGET_REACHED", "ALL_GOALS_REACHED"):
            t_last = main.maybe_save_map_image(
                lidar_mapper=mapper,
                now=110.0,
                last_map_render_time=0.0,
                cart_pose=pose,
                waypoints=[{"target_x": 0.05, "target_y": 0.0}],
                active_idx=0,
                current_action=qualified_action,
                nav_controller=nav_arr,
                is_moving=bool(is_moving),
                estop_active=True,
            )
            self.assertEqual(mapper.calls, [])
            self.assertEqual(t_last, 0.0)


if __name__ == "__main__":
    unittest.main()
