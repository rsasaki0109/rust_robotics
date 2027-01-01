//! Answers whether all is ready, as the nodes of Nav2 do, for programs that wait for that:
//! `waitUntilNav2Active()` of `nav2_simple_commander` asks `bt_navigator` and `amcl`.

use safe_drive::{
    error::DynError, msg::interfaces::lifecycle_msgs::srv::GetState, node::Node, selector::Selector,
};
use std::sync::Arc;

/// Answers in the place of `node_name`.
pub fn serve(
    node: &Arc<Node>,
    selector: &mut Selector,
    node_name: &str,
    ready: impl Fn() -> bool + 'static,
) -> Result<(), DynError> {
    let server = node.create_server::<GetState>(&format!("{node_name}/get_state"), None)?;
    selector.add_server(
        server,
        Box::new(move |_, _| {
            let mut answer = <GetState as safe_drive::msg::ServiceMsg>::Response::new()
                .expect("cannot allocate a state");
            // As numbered in lifecycle_msgs/msg/State.
            let (id, label) = match ready() {
                true => (3, "active"),
                false => (2, "inactive"),
            };
            answer.current_state.id = id;
            answer.current_state.label.assign(label);
            answer
        }),
    );
    Ok(())
}
