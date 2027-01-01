//! safe_drive does not link the libraries of rosgraph_msgs (`/clock`), tf2_msgs and lifecycle_msgs.

fn main() {
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    for prefix in std::env::var("AMENT_PREFIX_PATH")
        .unwrap_or_default()
        .split(':')
    {
        println!("cargo:rustc-link-search={prefix}/lib");
    }
    println!("cargo:rustc-link-lib=tf2_msgs__rosidl_typesupport_c");
    println!("cargo:rustc-link-lib=rosgraph_msgs__rosidl_typesupport_c");
    println!("cargo:rustc-link-lib=rosgraph_msgs__rosidl_generator_c");
    println!("cargo:rustc-link-lib=lifecycle_msgs__rosidl_typesupport_c");
    println!("cargo:rustc-link-lib=lifecycle_msgs__rosidl_generator_c");
}
