//! URDF descriptions used by examples, tests and benchmarks.

/// A generic 6-DOF arm with a spherical wrist (axes z, y, y, z, y, z) and a
/// box gripper; about 0.9 m reach from the shoulder at 0.25 m height.
/// All lengths in metres. Planning group: `base_link` to `tool0`.
pub const ARM6_URDF: &str = r#"<?xml version="1.0"?>
<robot name="arm6">
  <link name="base_link">
    <collision><origin xyz="0 0 0.075"/><geometry><cylinder radius="0.08" length="0.15"/></geometry></collision>
  </link>
  <link name="link1">
    <collision><origin xyz="0 0 0.05"/><geometry><cylinder radius="0.06" length="0.1"/></geometry></collision>
  </link>
  <link name="link2">
    <collision><origin xyz="0 0 0.2"/><geometry><cylinder radius="0.05" length="0.4"/></geometry></collision>
  </link>
  <link name="link3">
    <collision><origin xyz="0 0 0.075"/><geometry><cylinder radius="0.045" length="0.15"/></geometry></collision>
  </link>
  <link name="link4">
    <collision><origin xyz="0 0 0.07"/><geometry><cylinder radius="0.04" length="0.14"/></geometry></collision>
  </link>
  <link name="link5">
    <collision><geometry><sphere radius="0.045"/></geometry></collision>
  </link>
  <link name="link6">
    <collision><origin xyz="0 0 0.025"/><geometry><cylinder radius="0.035" length="0.05"/></geometry></collision>
  </link>
  <link name="gripper">
    <collision><origin xyz="0 0 0.04"/><geometry><box size="0.1 0.04 0.08"/></geometry></collision>
  </link>
  <link name="tool0"/>

  <joint name="shoulder_pan" type="revolute">
    <parent link="base_link"/><child link="link1"/><origin xyz="0 0 0.15"/>
    <axis xyz="0 0 1"/><limit lower="-3.05" upper="3.05" velocity="2.0" effort="150"/>
  </joint>
  <joint name="shoulder_lift" type="revolute">
    <parent link="link1"/><child link="link2"/><origin xyz="0 0 0.1"/>
    <axis xyz="0 1 0"/><limit lower="-2.2" upper="2.2" velocity="2.0" effort="150"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="link2"/><child link="link3"/><origin xyz="0 0 0.4"/>
    <axis xyz="0 1 0"/><limit lower="-2.6" upper="2.6" velocity="2.5" effort="100"/>
  </joint>
  <joint name="wrist_1" type="revolute">
    <parent link="link3"/><child link="link4"/><origin xyz="0 0 0.15"/>
    <axis xyz="0 0 1"/><limit lower="-3.05" upper="3.05" velocity="3.0" effort="30"/>
  </joint>
  <joint name="wrist_2" type="revolute">
    <parent link="link4"/><child link="link5"/><origin xyz="0 0 0.2"/>
    <axis xyz="0 1 0"/><limit lower="-2.1" upper="2.1" velocity="3.0" effort="30"/>
  </joint>
  <joint name="wrist_3" type="revolute">
    <parent link="link5"/><child link="link6"/><origin xyz="0 0 0.05"/>
    <axis xyz="0 0 1"/><limit lower="-3.05" upper="3.05" velocity="3.0" effort="30"/>
  </joint>
  <joint name="gripper_mount" type="fixed">
    <parent link="link6"/><child link="gripper"/><origin xyz="0 0 0.05"/>
  </joint>
  <joint name="tool_frame" type="fixed">
    <parent link="gripper"/><child link="tool0"/><origin xyz="0 0 0.1"/>
  </joint>
</robot>
"#;

/// The arm of [`ARM6_URDF`] with a hand of two fingers that slide along the x
/// axis of the tool. The joint `finger` opens them from 0 to 4.5 cm each, and
/// `finger_too` follows it.
pub fn arm6_with_fingers() -> String {
    let palm = r#"<origin xyz="0 0 0.02"/><geometry><box size="0.1 0.04 0.04"/></geometry>"#;
    let closed = r#"<origin xyz="0 0 0.04"/><geometry><box size="0.1 0.04 0.08"/></geometry>"#;
    let finger = |name: &str, joint: &str, way: i32, mimic: &str| {
        format!(
            r#"  <link name="{name}"><collision><origin xyz="{} 0 0.075"/><geometry><box size="0.01 0.02 0.07"/></geometry></collision></link>
  <joint name="{joint}" type="prismatic"><parent link="gripper"/><child link="{name}"/>
    <axis xyz="{way} 0 0"/><limit lower="0" upper="0.045" velocity="0.2" effort="20"/>{mimic}</joint>
"#,
            0.005 * f64::from(way)
        )
    };
    let left = finger("left_finger", "finger", 1, "");
    let mimic = r#"<mimic joint="finger"/>"#;
    let right = finger("right_finger", "finger_too", -1, mimic);
    let end = format!("{left}{right}</robot>");
    ARM6_URDF.replace(closed, palm).replace("</robot>", &end)
}

/// A robot on four legs, 0.66 m long, with an arm of six joints and a hand of two fingers
/// on its back, which reaches 0.8 m. `body` is on the ground below its middle. The legs
/// are only a block here: where the feet go is not a matter of the arm. The joint `finger`
/// opens the fingers from 0 to 3.5 cm each.
pub const DOG_WITH_ARM_URDF: &str = r#"<?xml version="1.0"?>
<robot name="dog_with_arm">
  <link name="body">
    <collision><origin xyz="0 0 0.385"/><geometry><box size="0.66 0.24 0.13"/></geometry></collision>
    <collision><origin xyz="0 0 0.19"/><geometry><box size="0.62 0.38 0.26"/></geometry></collision>
  </link>
  <link name="shoulder">
    <collision><origin xyz="0 0 0.035"/><geometry><cylinder radius="0.05" length="0.07"/></geometry></collision>
  </link>
  <link name="upper_arm">
    <collision><origin xyz="0 0 0.18"/><geometry><cylinder radius="0.032" length="0.36"/></geometry></collision>
  </link>
  <link name="forearm">
    <collision><origin xyz="0 0 0.09"/><geometry><cylinder radius="0.028" length="0.18"/></geometry></collision>
  </link>
  <link name="roll">
    <collision><origin xyz="0 0 0.06"/><geometry><cylinder radius="0.026" length="0.12"/></geometry></collision>
  </link>
  <link name="wrist">
    <collision><geometry><sphere radius="0.03"/></geometry></collision>
  </link>
  <link name="hand">
    <collision><origin xyz="0 0 0.055"/><geometry><box size="0.09 0.05 0.05"/></geometry></collision>
  </link>
  <link name="left_finger">
    <collision><origin xyz="0.005 0 0.11"/><geometry><box size="0.01 0.024 0.06"/></geometry></collision>
  </link>
  <link name="right_finger">
    <collision><origin xyz="-0.005 0 0.11"/><geometry><box size="0.01 0.024 0.06"/></geometry></collision>
  </link>
  <link name="tool0"/>

  <joint name="arm_turn" type="revolute">
    <parent link="body"/><child link="shoulder"/><origin xyz="0.24 0 0.45"/>
    <axis xyz="0 0 1"/><limit lower="-2.8" upper="2.8" velocity="2.0" effort="30"/>
  </joint>
  <joint name="arm_lift" type="revolute">
    <parent link="shoulder"/><child link="upper_arm"/><origin xyz="0 0 0.07"/>
    <axis xyz="0 1 0"/><limit lower="-1.6" upper="1.9" velocity="2.0" effort="30"/>
  </joint>
  <joint name="arm_elbow" type="revolute">
    <parent link="upper_arm"/><child link="forearm"/><origin xyz="0 0 0.36"/>
    <axis xyz="0 1 0"/><limit lower="0" upper="2.75" velocity="2.5" effort="30"/>
  </joint>
  <joint name="arm_roll" type="revolute">
    <parent link="forearm"/><child link="roll"/><origin xyz="0 0 0.18"/>
    <axis xyz="0 0 1"/><limit lower="-2.9" upper="2.9" velocity="3.0" effort="10"/>
  </joint>
  <joint name="arm_bend" type="revolute">
    <parent link="roll"/><child link="wrist"/><origin xyz="0 0 0.15"/>
    <axis xyz="0 1 0"/><limit lower="-1.9" upper="1.9" velocity="3.0" effort="10"/>
  </joint>
  <joint name="arm_twist" type="revolute">
    <parent link="wrist"/><child link="hand"/><origin xyz="0 0 0"/>
    <axis xyz="0 0 1"/><limit lower="-2.9" upper="2.9" velocity="3.0" effort="10"/>
  </joint>
  <joint name="finger" type="prismatic">
    <parent link="hand"/><child link="left_finger"/>
    <axis xyz="1 0 0"/><limit lower="0" upper="0.035" velocity="0.2" effort="20"/>
  </joint>
  <joint name="finger_too" type="prismatic">
    <parent link="hand"/><child link="right_finger"/>
    <axis xyz="-1 0 0"/><limit lower="0" upper="0.035" velocity="0.2" effort="20"/><mimic joint="finger"/>
  </joint>
  <joint name="tool_frame" type="fixed">
    <parent link="hand"/><child link="tool0"/><origin xyz="0 0 0.125"/>
  </joint>
</robot>
"#;
