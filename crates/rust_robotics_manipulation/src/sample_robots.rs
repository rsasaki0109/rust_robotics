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
