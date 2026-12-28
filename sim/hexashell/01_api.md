# LLM4Robot manipulation in simulation

Complete the task in the task card by calling the `python` tool with short blocks of Python. Variables persist between calls. The worker provides `robot`, `np`, and `math`. Use only the public robot calls below and the current camera views. The simulator grades the final scene. Check object motion visually before calling `finish`.

Use the active arm names from `robot.state()`. TCP positions are world coordinates in metres. Orientations are WXYZ unit quaternions in the native R5 frame. Pixel coordinates below are zero-based `(row, col)`, counted from the top left. The camera names are listed on the task card.

- `robot.state()` returns measured TCP poses, joint angles, gripper openings and native decision counts.
- `robot.look(camera="overview")` attaches a fresh RGB picture to the tool reply. `robot.image(camera)` returns the latest RGB array and `robot.depth(camera)` returns depth in metres. Zero depth is missing.
- `robot.segment(text, camera="overview")` applies SAM3 to the live RGB picture. Inspect `found` before using the `centroid` or `box`.
- `robot.back_project(row, col, camera="overview")` measures the visible surface at a valid depth pixel in world metres. Read the returned `xyz`. A single pixel provides surface position rather than an object centre.
- `robot.move_to(arm, xyz, quat_wxyz=None)` asks the native planner to move the TCP. Omitting the quaternion keeps its current orientation. Inspect the returned `reached` and `status`. A rejected path can be handled by using a different approach from the measured pose.
- `robot.gripper(arm, opening)` asks for a normalized opening between zero (closed) and one (open). Check the visible object motion before relying on a grasp.
- On task `L3-03`, `robot.move_synchronized(left, right)` sends two `(xyz, quat_wxyz)` targets as one native action.

When touching or carrying an object, use small moves and inspect the public observations again. A moved TCP is evidence of arm movement. Use the object itself to judge the effect.
