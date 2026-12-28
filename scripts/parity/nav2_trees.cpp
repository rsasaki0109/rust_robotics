// The nodes that a version of Nav2 has for behavior trees, asked of its libraries: nav2_trees.py builds
// and runs this. Prints a line for each node, and one for each of its ports.
#include <iostream>
#include <map>
#include <string>
#if __has_include(<behaviortree_cpp/bt_factory.h>)
#include <behaviortree_cpp/bt_factory.h>
#else
#include <behaviortree_cpp_v3/bt_factory.h>
#endif

static std::string flat(std::string text) {
  for (char & c : text) {
    if (c == '\n' || c == '\t' || c == '\r') {c = ' ';}
  }
  return text;
}

int main(int argc, char ** argv) {
  BT::BehaviorTreeFactory factory;
  const auto builtin = factory.builtinNodes();
  std::map<std::string, std::string> from;
  for (int i = 1; i < argc; ++i) {
    factory.registerFromPlugin(argv[i]);
    std::string name = argv[i];
    name = name.substr(name.rfind('/') + 4);
    name = name.substr(0, name.size() - 3);
    for (const auto & node : factory.manifests()) {
      from.emplace(node.first, builtin.count(node.first) ? "" : name);
    }
  }
  for (const auto & [id, node] : factory.manifests()) {
    std::cout << id << "\t\t" << BT::toStr(node.type) << "\t" << from[id] << "\n";
    for (const auto & [name, port] : node.ports) {
      const char * way = port.direction() == BT::PortDirection::INPUT ? "in" :
        port.direction() == BT::PortDirection::OUTPUT ? "out" : "both";
#if __has_include(<behaviortree_cpp/bt_factory.h>)
      const std::string type = port.typeName(), value = port.defaultValueString();
      const bool given = !port.defaultValue().empty();
#else
      const std::string type = port.type() ? BT::demangle(port.type()) : "", value = port.defaultValue();
      const bool given = !value.empty();
#endif
      std::cout << id << "\t" << name << "\t" << way << "\t" << flat(type) << "\t" << given << "\t" << flat(value) << "\t"
                << flat(port.description()) << "\n";
    }
  }
}
