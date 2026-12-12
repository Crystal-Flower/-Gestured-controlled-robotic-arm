"""
Generates the 5-DOF arm URDF at runtime.

Written as a generator rather than a static file so link lengths, masses and
torque limits stay in one place — when you measure your real servos, you edit
LINKS and DYNAMICS here and both the sim and your IK solver update together.
"""

# Link lengths in metres. Set these to your actual printed/laser-cut parts.
LINKS = {
    "base_height":     0.22,
    "shoulder_offset": 0.04,
    "upper_arm":       0.13,
    "forearm":         0.11,
    "wrist":           0.05,
    "gripper":         0.090,
}

# Typical hobby-servo envelope. MG996R stalls near 1.0 N*m at 6V; derate hard
# because stall torque is not continuous torque.
DYNAMICS = {
    "effort":   1.2,    # N*m
    "velocity": 6.0,    # rad/s  (~57 deg per 0.1s, matches a fast hobby servo)
    "damping":  0.05,
    "friction": 0.02,
}


def _inertial(mass, size):
    """Box inertia about the centroid. Rough but dimensionally honest — far
    better than the unit-inertia placeholder most tutorials leave in."""
    x, y, z = size
    ixx = mass * (y * y + z * z) / 12.0
    iyy = mass * (x * x + z * z) / 12.0
    izz = mass * (x * x + y * y) / 12.0
    return f"""
      <inertial>
        <mass value="{mass}"/>
        <inertia ixx="{ixx:.6f}" ixy="0" ixz="0" iyy="{iyy:.6f}" iyz="0" izz="{izz:.6f}"/>
      </inertial>"""


def _box_link(name, size, mass, rgba, origin_z=None):
    x, y, z = size
    oz = origin_z if origin_z is not None else z / 2.0
    return f"""
  <link name="{name}">{_inertial(mass, size)}
    <visual>
      <origin xyz="0 0 {oz}"/>
      <geometry><box size="{x} {y} {z}"/></geometry>
      <material name="{name}_mat"><color rgba="{rgba}"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 {oz}"/>
      <geometry><box size="{x} {y} {z}"/></geometry>
    </collision>
  </link>"""


def _joint(name, parent, child, xyz, axis, lower, upper, jtype="revolute"):
    d = DYNAMICS
    return f"""
  <joint name="{name}" type="{jtype}">
    <parent link="{parent}"/>
    <child link="{child}"/>
    <origin xyz="{xyz}"/>
    <axis xyz="{axis}"/>
    <limit lower="{lower}" upper="{upper}" effort="{d['effort']}" velocity="{d['velocity']}"/>
    <dynamics damping="{d['damping']}" friction="{d['friction']}"/>
  </joint>"""


def build_urdf():
    L = LINKS
    steel = "0.25 0.27 0.32 1"
    accent = "0.85 0.45 0.15 1"
    grip = "0.15 0.55 0.75 1"

    urdf = ['<?xml version="1.0"?>', '<robot name="arm5dof">']

    # Pedestal is heavy so the arm doesn't tip itself over under load.
    urdf.append(_box_link("base", (0.14, 0.14, L["base_height"]), 2.0, steel))
    urdf.append(_box_link("shoulder", (0.07, 0.07, L["shoulder_offset"]), 0.30, accent))
    urdf.append(_box_link("upper_arm", (0.05, 0.05, L["upper_arm"]), 0.35, steel))
    urdf.append(_box_link("forearm", (0.045, 0.045, L["forearm"]), 0.25, steel))
    urdf.append(_box_link("wrist", (0.04, 0.04, L["wrist"]), 0.15, accent))
    urdf.append(_box_link("palm", (0.05, 0.02, 0.03), 0.08, grip))

    # Fingers hang DOWNWARD from the palm (negative origin_z). The whole
    # kinematic chain builds upward, so the gripper is the one link that has
    # to be flipped — otherwise the jaws point at the ceiling and the arm
    # physically cannot pick anything off a table.
    for side in ("left", "right"):
        urdf.append(_box_link(f"{side}_finger", (0.012, 0.012, L["gripper"]),
                              0.02, grip, origin_z=-L["gripper"] / 2.0))

    # Massless frame at the point where the jaws actually close. IK should
    # target THIS, not the wrist — otherwise every grasp is off by the length
    # of the gripper and you spend days chasing a "calibration" problem.
    urdf.append(f"""
  <link name="tool_tip">{_inertial(1e-4, (0.001, 0.001, 0.001))}</link>""")
    urdf.append(_joint("j_tool", "palm", "tool_tip",
                       f"0 0 {-L['gripper']}", "0 0 1", 0, 0, "fixed"))

    urdf.append(_joint("j0_base_yaw", "base", "shoulder",
                       f"0 0 {L['base_height']}", "0 0 1", -3.14, 3.14))
    # Shoulder needs travel past horizontal so the arm can fold DOWN toward
    # the table. A symmetric +/-90 limit looks tidy but makes low targets
    # unreachable no matter how long the links are.
    urdf.append(_joint("j1_shoulder", "shoulder", "upper_arm",
                       f"0 0 {L['shoulder_offset']}", "0 1 0", -1.57, 2.70))
    urdf.append(_joint("j2_elbow", "upper_arm", "forearm",
                       f"0 0 {L['upper_arm']}", "0 1 0", -2.35, 2.35))
    urdf.append(_joint("j3_wrist_pitch", "forearm", "wrist",
                       f"0 0 {L['forearm']}", "0 1 0", -2.80, 2.80))
    urdf.append(_joint("j4_wrist_roll", "wrist", "palm",
                       f"0 0 {L['wrist']}", "0 0 1", -3.14, 3.14))

    urdf.append(_joint("jg_left", "palm", "left_finger",
                       "0 0.012 0.0", "0 1 0", 0.0, 0.03, "prismatic"))
    urdf.append(_joint("jg_right", "palm", "right_finger",
                       "0 -0.012 0.0", "0 -1 0", 0.0, 0.03, "prismatic"))

    urdf.append("</robot>")
    return "\n".join(urdf)


ARM_JOINTS = ["j0_base_yaw", "j1_shoulder", "j2_elbow",
              "j3_wrist_pitch", "j4_wrist_roll"]
GRIPPER_JOINTS = ["jg_left", "jg_right"]


if __name__ == "__main__":
    print(build_urdf())
