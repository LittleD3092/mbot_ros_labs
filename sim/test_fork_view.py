"""Self-check, physics sim: at which fork heights (no crate on it) the camera still sees a tag 0.40 m ahead,
and that the lidar gets no reading where the raised rack, closer than its 0.15 m, is in the way.
python3 sim/test_fork_view.py"""
import math, os, sys, tempfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco, numpy as np, rclpy
import fake_camera, physics_mbot, warehouse

d = tempfile.mkdtemp()
warehouse.write(d)
x, y, yaw, tag = warehouse.in_front(2)
rclpy.init(args=['--ros-args', '-p', f'map_yaml:={d}/world.yaml', '-p', f'tags_yaml:={d}/boxes.yaml',
                 '-p', f'start_x:={x}', '-p', f'start_y:={y}', '-p', f'start_theta:={yaw}'])
node = physics_mbot.PhysicsMBot()
r, seen = node.robot, {}
for mm in range(0, 141, 5):
    r.d.qpos[r.lift_adr] = mm / 1000
    mujoco.mj_forward(r.m, r.d)
    tags = fake_camera.visible_tags(node.boxes, node.world, *fake_camera.camera_pose(r.x, r.y, r.theta))
    corners = next(c for t, _, _, c in tags if t == tag)
    seen[mm] = not node.fork_hides(corners)
print('tag hidden with the fork at', [mm for mm, ok in seen.items() if not ok], 'mm')
assert seen[0] and not seen[65] and seen[125]      # down; in front of the camera; above its view
beam = np.array([r.theta + math.atan2(sum(physics_mbot.POST_Y), sum(physics_mbot.PLATE_X))])     # at the rack
for mm, reads in ((0, True), (95, False)):
    r.d.qpos[r.lift_adr] = mm / 1000
    far = physics_mbot.WithCrates(node.world, r).cast(r.x, r.y, beam, 0.15, 12.0)[0]
    assert np.isfinite(far) == reads, (mm, far)
print('fork_view self-check OK')
