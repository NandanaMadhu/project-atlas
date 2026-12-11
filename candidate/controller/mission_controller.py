
"""
PROJECT ATLAS - LEVEL 1
Fault-Resilient Mission Controller

Mission:
1. Inspect environment
2. Pick Energy Module
3. Lift and verify
4. Plan obstacle-aware transport
5. Place and release module
6. Verify mission completion
"""

import sys
import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient


# ======================================================
# HELPER 1: PLAN A COLLISION-FREE JOINT MOVEMENT
# ======================================================


def plan_position(client, position, yaw, seed_joints):

    pose = client.create_top_down_pose(position, yaw)

    ik_result = client.solve_ik(
        pose,
        {"seedJoints": seed_joints}
    )

    if not ik_result["ok"]:
        print("IK failed for:", position)
        print(json.dumps(ik_result, indent=2))
        return None

    target_joints = ik_result["data"]["joints"]

    collision_result = client.check_collision({
        "fromJoints": seed_joints,
        "toJoints": target_joints
    })

    print("\n--- COLLISION DIAGNOSTIC ---")
    print("Target position:", position)
    print("Collision result:")
    print(json.dumps(collision_result, indent=2))

    if not collision_result["ok"]:
        print("Collision check API failed.")
        return None

    if collision_result["data"]["colliding"]:
        print("Collision detected. Rejecting this waypoint.")
        return None

    return target_joints



# ======================================================
# HELPER 2: PLAN A COMPLETE SEQUENCE BEFORE MOVING
# ======================================================

def plan_route(client, waypoints, yaw):

    state_result = client.get_robot_state()

    if not state_result["ok"]:
        print("Could not read robot state.")
        return None

    current_joints = state_result["data"]["joints"]
    planned_joints = []

    for waypoint in waypoints:

        target_joints = plan_position(
            client,
            waypoint,
            yaw,
            current_joints
        )

        if target_joints is None:
            print("Route planning failed at:", waypoint)
            return None

        planned_joints.append(target_joints)
        current_joints = target_joints

    return planned_joints


# ======================================================
# HELPER 3: EXECUTE A VALIDATED ROUTE
# ======================================================

def execute_route(client, waypoints, planned_joints, speed=0.2):

    for index, joints in enumerate(planned_joints):

        print("Executing waypoint:", waypoints[index])

        movement = client.move_joints(
            joints,
            {"speedScale": speed}
        )

        if not movement["ok"]:
            print("Movement failed:", movement)
            return False

    return True


# ======================================================
# HELPER 4: MOVE TO A SINGLE CHECKED POSITION
# ======================================================

def move_to_checked_position(client, position, yaw, speed=0.2):

    waypoints = [position]

    planned_joints = plan_route(
        client,
        waypoints,
        yaw
    )

    if planned_joints is None:
        return False

    return execute_route(
        client,
        waypoints,
        planned_joints,
        speed
    )


# ======================================================
# HELPER 5: CALCULATE CYLINDER DETOUR
# ======================================================


def plan_cylinder_detour(
    client,
    obstacle,
    source_position,
    destination_position,
    object_size,
    yaw,
    seed_joints
):
    center = obstacle["position"]
    radius = obstacle["radius"]

    # Keep the carried object farther away from the cylinder.
    object_half_width = max(object_size[0], object_size[1]) / 2
    clearance = 0.12

    # Try progressively wider routes on the left side.
    candidate_x_values = [
        center[0] - (radius + object_half_width + clearance),
        center[0] - (radius + object_half_width + clearance + 0.05),
        center[0] - (radius + object_half_width + clearance + 0.10)
    ]

    source_y = source_position[1]
    destination_y = destination_position[1]

    travel_z = max(source_position[2], destination_position[2])

    # Divide the Y movement into smaller segments.
    number_of_segments = 8

    for side_x in candidate_x_values:

        print("\nTrying wider cylinder detour at X =", side_x)

        waypoints = []

        # First move sideways, away from the obstacle.
        waypoints.append([
            side_x,
            source_y,
            travel_z
        ])

        # Then move around the cylinder in small increments.
        for i in range(1, number_of_segments + 1):

            fraction = i / number_of_segments

            current_y = (
                source_y
                + fraction * (destination_y - source_y)
            )

            waypoints.append([
                side_x,
                current_y,
                travel_z
            ])

        # Finally approach the destination X coordinate.
        waypoints.append([
            destination_position[0],
            destination_y,
            travel_z
        ])

        # Check every individual movement before execution.
        planned_joints = plan_route(
            client,
            waypoints,
            yaw
        )

        if planned_joints is not None:

            print("SUCCESS: Safe cylinder route found!")
            print("Selected detour X:", side_x)

            return waypoints, planned_joints

        print("This route is not collision-free. Trying another.")

    print("No valid wider cylinder detour found.")

    return None, None


# ======================================================
# MAIN MISSION
# ======================================================

def run_mission(client):

    # ==================================================
    # STEP 1: ENVIRONMENT INSPECTION
    # ==================================================

    print("\n========== STEP 1: ENVIRONMENT INSPECTION ==========")

    result = client.scan_environment()

    if not result["ok"]:
        print("Environment scan failed:", result)
        return

    env = result["data"]

    print("Scenario:", env["scenarioId"])
    print("Workspace:", json.dumps(env["workspace"], indent=2))

    destination = env["destination"]
    obstacles = env["obstacles"]

    print("\n--- DESTINATION ---")
    print(json.dumps(destination, indent=2))

    print("\n--- OBSTACLES ---")
    print("Total obstacles:", len(obstacles))

    for obstacle in obstacles:
        print(json.dumps(obstacle, indent=2))

    target_id = destination["targetObjectId"]

    target = next(
        (obj for obj in env["objects"] if obj["id"] == target_id),
        None
    )

    if target is None:
        print("Target object not found.")
        return

    object_position = target["position"]
    object_yaw = target["yaw"]
    object_size = target["size"]

    destination_position = destination["position"]

    # ==================================================
    # STEP 2: PICK PLANNING
    # ==================================================

    print("\n========== STEP 2: PICK PLANNING ==========")

    approach_position = [
        object_position[0],
        object_position[1],
        object_position[2] + 0.16
    ]

    approach_pose = client.create_top_down_pose(
        approach_position,
        object_yaw
    )

    grasp_pose = client.create_top_down_pose(
        object_position,
        object_yaw
    )

    state_result = client.get_robot_state()

    if not state_result["ok"]:
        print("Robot state failed:", state_result)
        return

    current_joints = state_result["data"]["joints"]

    approach_ik = client.solve_ik(
        approach_pose,
        {"seedJoints": current_joints}
    )

    if not approach_ik["ok"]:
        print("Approach IK failed:", approach_ik)
        return

    approach_joints = approach_ik["data"]["joints"]

    grasp_ik = client.solve_ik(
        grasp_pose,
        {"seedJoints": approach_joints}
    )

    if not grasp_ik["ok"]:
        print("Grasp IK failed:", grasp_ik)
        return

    grasp_joints = grasp_ik["data"]["joints"]

    print("Approach IK: SUCCESS")
    print("Grasp IK: SUCCESS")

    # ==================================================
    # STEP 3: PICK COLLISION CHECKING
    # ==================================================

    print("\n========== STEP 3: PICK COLLISION CHECKING ==========")

    first_check = client.check_collision({
        "fromJoints": current_joints,
        "toJoints": approach_joints
    })

    second_check = client.check_collision({
        "fromJoints": approach_joints,
        "toJoints": grasp_joints
    })

    if not first_check["ok"] or not second_check["ok"]:
        print("Pick collision checking failed.")
        return

    if (
        first_check["data"]["colliding"]
        or second_check["data"]["colliding"]
    ):
        print("Unsafe pick path. Mission stopped.")
        return

    # ==================================================
    # STEP 4: PICK THE MODULE
    # ==================================================

    print("\n========== STEP 4: PICKING MODULE ==========")

    movement = client.move_joints(
        approach_joints,
        {"speedScale": 0.3}
    )

    if not movement["ok"]:
        print("Approach movement failed:", movement)
        return

    print("Reached object approach position.")

    descent = client.move_joints(
        grasp_joints,
        {"speedScale": 0.2}
    )

    if not descent["ok"]:
        print("Descent failed:", descent)
        return

    print("Reached grasp position.")

    # ==================================================
    # STEP 5: GRASP AND SLIP RECOVERY
    # ==================================================

    print("\n========== STEP 5: GRASPING MODULE ==========")

    picked = False

    for attempt in range(2):

        print("Gripper attempt:", attempt + 1)

        grasp_result = client.close_gripper()

        if not grasp_result["ok"]:

            print("Gripper operation failed:", grasp_result)

            if grasp_result.get("code") == "GRIPPER_SLIP_FAULT":

                print("Transient slip detected. Reopening gripper.")

                open_result = client.open_gripper()

                if not open_result["ok"]:
                    print("Gripper reopening failed:", open_result)
                    return

                continue

            return

        gripper_status = client.inspect_gripper()

        if not gripper_status["ok"]:
            print("Gripper inspection failed:", gripper_status)
            return

        gripper_data = gripper_status["data"]

        print("Gripper state:", gripper_data["state"])
        print("Holding object:", gripper_data["holdingObjectId"])
        print("Grasp quality:", gripper_data["graspQuality"])

        if gripper_data["holdingObjectId"] == target_id:
            picked = True
            break

        print("Object not detected. Retrying.")

        open_result = client.open_gripper()

        if not open_result["ok"]:
            print("Could not reopen gripper:", open_result)
            return

    if not picked:
        print("Pickup failed after retry.")
        return

    print("SUCCESS: Module picked!")

    # ==================================================
    # STEP 6: LIFT THE MODULE
    # ==================================================

    print("\n========== STEP 6: LIFTING MODULE ==========")

    lift_position = [
        object_position[0],
        object_position[1],
        object_position[2] + 0.16
    ]

    if not move_to_checked_position(
        client,
        lift_position,
        object_yaw,
        0.2
    ):
        print("Lifting failed.")
        return

    gripper_status = client.inspect_gripper()

    if (
        not gripper_status["ok"]
        or gripper_status["data"]["holdingObjectId"] != target_id
    ):
        print("Module lost during lifting.")
        return

    print("Module lifted and verified!")

    # ==================================================
    # STEP 7: CLASSIFY OBSTACLES
    # ==================================================

    print("\n========== STEP 7: OBSTACLE CLASSIFICATION ==========")

    box_obstacles = []
    cylinder_obstacles = []

    for obstacle in obstacles:

        obstacle_type = obstacle.get("type")

        if obstacle_type == "box":
            box_obstacles.append(obstacle)

        elif obstacle_type == "cylinder":
            cylinder_obstacles.append(obstacle)

        else:
            print("Unsupported obstacle type:", obstacle_type)
            return

    # ==================================================
    # STEP 8: BOX OBSTACLE HEIGHT CALCULATION
    # ==================================================

    print("\n========== STEP 8: SAFE HEIGHT CALCULATION ==========")

    safe_z = max(
        lift_position[2],
        destination_position[2] + 0.16
    )

    for obstacle in box_obstacles:

        obstacle_position = obstacle.get("position")
        obstacle_size = obstacle.get("size")

        if obstacle_position is None or obstacle_size is None:
            print("Box geometry missing:", obstacle)
            return

        obstacle_top = (
            obstacle_position[2] + obstacle_size[2] / 2
        )

        required_height = obstacle_top + 0.16

        safe_z = max(safe_z, required_height)

        print(
            "Box:",
            obstacle["id"],
            "| Top:",
            obstacle_top,
            "| Required height:",
            required_height
        )

    if safe_z > env["workspace"]["zMax"]:
        print("Required height exceeds workspace.")
        return

    # ==================================================
    # STEP 9: PLAN AND EXECUTE TRANSPORT ROUTE
    # ==================================================

    print("\n========== STEP 9: TRANSPORT PLANNING ==========")

    if cylinder_obstacles:

        if len(cylinder_obstacles) > 1:
            print("Multiple cylinders detected.")
            print("This controller currently plans one cylinder detour.")
            return

        # For a tall cylinder, use a lateral detour.
        # Do not try to climb above an unreachable cylinder.

        obstacle = cylinder_obstacles[0]

        detour = plan_cylinder_detour(
            client,
            obstacle,
            lift_position,
            destination_position,
            object_size,
            object_yaw,
            env["workspace"]
        )

        if detour is None:
            print("Could not find a safe cylinder route.")
            return

        waypoints, planned_joints = detour

        print("Executing cylinder avoidance route.")

        if not execute_route(
            client,
            waypoints,
            planned_joints,
            0.2
        ):
            print("Cylinder detour movement failed.")
            return

    else:

        # For box obstacles, travel above their highest point.
        print("Calculated safe travel height:", safe_z)

        source_transit = [
            object_position[0],
            object_position[1],
            safe_z
        ]

        destination_transit = [
            destination_position[0],
            destination_position[1],
            safe_z
        ]

        waypoints = [
            source_transit,
            destination_transit
        ]

        planned_joints = plan_route(
            client,
            waypoints,
            object_yaw
        )

        if planned_joints is None:
            print("Could not plan overhead route.")
            return

        if not execute_route(
            client,
            waypoints,
            planned_joints,
            0.2
        ):
            print("Overhead transport failed.")
            return

    # ==================================================
    # STEP 10: VERIFY MODULE AFTER TRANSPORT
    # ==================================================

    print("\n========== STEP 10: VERIFYING TRANSPORT ==========")

    gripper_status = client.inspect_gripper()

    if (
        not gripper_status["ok"]
        or gripper_status["data"]["holdingObjectId"] != target_id
    ):
        print("Module lost during transport.")
        return

    print("Module transported successfully!")

    # ==================================================
    # STEP 11: DESTINATION APPROACH
    # ==================================================

    print("\n========== STEP 11: DESTINATION APPROACH ==========")

    destination_approach = [
        destination_position[0],
        destination_position[1],
        destination_position[2] + 0.16
    ]

    if not move_to_checked_position(
        client,
        destination_approach,
        object_yaw,
        0.2
    ):
        print("Destination approach failed.")
        return

    print("Reached destination approach position.")

    # ==================================================
    # STEP 12: PLACE THE MODULE
    # ==================================================

    print("\n========== STEP 12: PLACING MODULE ==========")

    if not move_to_checked_position(
        client,
        destination_position,
        object_yaw,
        0.15
    ):
        print("Placement movement failed.")
        return

    print("Reached placement position.")

    # ==================================================
    # STEP 13: RELEASE AND VERIFY
    # ==================================================

    print("\n========== STEP 13: RELEASING MODULE ==========")

    release_result = client.open_gripper()

    if not release_result["ok"]:
        print("Gripper release failed:", release_result)
        return

    final_gripper = client.inspect_gripper()

    if not final_gripper["ok"]:
        print("Final gripper inspection failed:", final_gripper)
        return

    if final_gripper["data"]["holdingObjectId"] is not None:
        print("Module is still held. Release unsuccessful.")
        return

    print("Gripper released the module successfully!")

    print("\n========== MISSION COMPLETED ==========")


# ======================================================
# PROGRAM ENTRY POINT
# ======================================================

if __name__ == "__main__":

    with AtlasClient() as client:
        run_mission(client)
