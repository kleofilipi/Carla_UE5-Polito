#!/usr/bin/env python3
"""
Client script that spawns multiple vehicles and streams their positions
to BP_DashboardManager through the obstacle pipeline.

Cue modes:
  --cue digital_shadow   BP_DigitalShadow_Car
  --cue car              BP_BB_Car
  --cue mixed            alternates digital_shadow and car
"""

import argparse
import logging
import math
import sys
import carla

log = logging.getLogger("digital_shadow")


def is_four_wheeler(bp):
    if bp.has_attribute("number_of_wheels"):
        return int(bp.get_attribute("number_of_wheels")) == 4
    return True


def select_clustered_spawn_points(spawn_points, count):
    if not spawn_points:
        return []
    anchor = spawn_points[0].location
    ordered = sorted(
        spawn_points,
        key=lambda sp: sp.location.distance(anchor),
    )
    return ordered[: max(count * 2, count)]


def main():
    parser = argparse.ArgumentParser(
        description="Spawn vehicles and stream Digital Shadow / Bounding Box cues."
    )
    parser.add_argument("--host", default="127.0.0.1", help="CARLA server host")
    parser.add_argument("--port", type=int, default=2000, help="CARLA server port")
    parser.add_argument("--tm-port", type=int, default=8000, help="Traffic Manager port")
    parser.add_argument("--timeout", type=float, default=15.0, help="Client timeout (s)")
    parser.add_argument(
        "-n", "--num-vehicles", type=int, default=10, help="Number of vehicles to spawn"
    )
    parser.add_argument(
        "--cue",
        choices=["digital_shadow", "car", "mixed"],
        default="digital_shadow",
        help="Visual cue to select through the obstacle pipeline",
    )
    parser.add_argument(
        "--danger-dist",
        type=float,
        default=15.0,
        help="Distance threshold (m) to flag a vehicle as dangerous",
    )
    parser.add_argument(
        "--z-offset",
        type=float,
        default=0.06,
        help="Vertical offset (m) above ground for the digital shadow disk",
    )
    parser.add_argument(
        "--scale",
        type=float,
        default=100.0,
        help="Metres-to-centimetres scale factor (default 100.0)",
    )
    parser.add_argument(
        "--no-spectator",
        action="store_true",
        help="Do not move the spectator camera on startup",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)-5s | %(message)s",
        datefmt="%H:%M:%S",
    )

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    log.info(
        "Connected | Server %s | Client %s | Map %s",
        client.get_server_version(),
        client.get_client_version(),
        world.get_map().name,
    )

    if not hasattr(world, "update_obstacle_dashboard"):
        log.error("carla.World is missing update_obstacle_dashboard - rebuild PythonAPI.")
        return 1

    bp_lib = world.get_blueprint_library()
    car_bps = [bp for bp in bp_lib.filter("vehicle.*") if is_four_wheeler(bp)]
    if not car_bps:
        log.error("No 4-wheel vehicle blueprints found.")
        return 2

    spawn_points = select_clustered_spawn_points(
        world.get_map().get_spawn_points(), args.num_vehicles
    )

    tm = client.get_trafficmanager(args.tm_port)
    tm.set_global_distance_to_leading_vehicle(3.0)

    vehicles = []
    try:
        for idx, sp in enumerate(spawn_points):
            if len(vehicles) >= args.num_vehicles:
                break
            bp = car_bps[idx % len(car_bps)]
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", "autopilot")
            actor = world.try_spawn_actor(bp, sp)
            if actor is not None:
                actor.set_autopilot(True, tm.get_port())
                vehicles.append(actor)

        if not vehicles:
            log.error("Failed to spawn any vehicles.")
            return 3

        log.info(
            "Spawned %d vehicles | Cue mode: '%s' | Danger threshold: %.1f m",
            len(vehicles),
            args.cue,
            args.danger_dist,
        )

        # Move spectator once to an angled view of the spawned vehicles
        if not args.no_spectator:
            first_tf = vehicles[0].get_transform()
            fwd = first_tf.get_forward_vector()
            cam_loc = carla.Location(
                x=first_tf.location.x - fwd.x * 16.0,
                y=first_tf.location.y - fwd.y * 16.0,
                z=first_tf.location.z + 12.0,
            )
            cam_rot = carla.Rotation(pitch=-32.0, yaw=first_tf.rotation.yaw, roll=0.0)
            world.get_spectator().set_transform(carla.Transform(cam_loc, cam_rot))

        world.set_type_string_dashboard("ARHUD")
        log.info("Streaming vehicle positions to BP_DashboardManager... Press Ctrl+C to stop.")

        S = args.scale
        while True:
            world.wait_for_tick()

            transforms = []
            for v in vehicles:
                if v.is_alive:
                    transforms.append((v, v.get_transform()))

            for idx, (v, tf) in enumerate(transforms):
                loc = tf.location
                rot = tf.rotation
                vel = v.get_velocity()
                speed_kmh = 3.6 * math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)

                # Mark as dangerous if another vehicle is closer than danger_dist
                is_danger = False
                for other_v, other_tf in transforms:
                    if other_v.id != v.id and loc.distance(other_tf.location) < args.danger_dist:
                        is_danger = True
                        break

                if args.cue == "mixed":
                    cue_type = "digital_shadow" if (idx % 2 == 0) else "car"
                else:
                    cue_type = args.cue

                # Small ground offset for disk, centered height for bounding box
                if cue_type == "digital_shadow":
                    z_m = loc.z + args.z_offset
                else:
                    z_m = loc.z + v.bounding_box.extent.z

                pos_cm = carla.Vector3D(loc.x * S, loc.y * S, z_m * S)
                rot_deg = carla.Vector3D(rot.roll, rot.pitch, rot.yaw)

                world.update_obstacle_dashboard(
                    idx + 1,
                    cue_type,
                    is_danger,
                    pos_cm,
                    rot_deg,
                    speed_kmh,
                    0.0,
                )

            world.update_dashboard()

    except KeyboardInterrupt:
        log.info("Stopping - cleaning up spawned vehicles...")
    finally:
        for v in vehicles:
            if v.is_alive:
                v.destroy()
        log.info("Destroyed %d vehicles. Done.", len(vehicles))

    return 0


if __name__ == "__main__":
    sys.exit(main())
