# Level 1 Engineering Answers

## 1. Language & Routing Approach

I chose Python for implementing the mission controller using the provided Atlas Python SDK. The controller dynamically reads the object pose, destination pose, and environment obstacles instead of relying on fixed scenario coordinates. It uses inverse kinematics and collision checks to plan safe joint configurations, with different routing strategies for box-shaped and cylindrical obstacles.

## 2. Physical Limits & Swept Collisions

Swept collision checking was one of the most important simulator rules. A movement must be checked for collisions involving the robot links, gripper, and carried object, not just the end-effector position. I used inverse kinematics and collision checks before executing planned movements to maintain safe motion.

## 3. Fault & Uncertainty Recovery

In the soak test, the first grasp attempt could return GRIPPER_SLIP_FAULT. My controller handles this by opening the gripper and retrying the grasp, then checking the gripper state to confirm that the object is held. For bounded sensor uncertainty, I used the reported object pose directly without adding an artificial XY correction.

## 4. Custom Scenario & Verification

I created a custom scenario named obstacle_side_offset by shifting the equipment barrier sideways and changing its dimensions to 0.16 m × 0.10 m × 0.36 m. I tested it using the Python controller with seed 42, and the simulation passed with zero collisions, zero constraint violations, and a placement error of 0.00 mm. A layout with multiple closely spaced obstacles that block the available detour paths could still challenge my current routing approach. I personally checked the simulation report and confirmed that all mission criteria passed instead of relying only on the controller's success message.
