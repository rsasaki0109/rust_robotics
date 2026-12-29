// Writes down which parameters a ROS 2 program asks for by name, to know which ones
// it takes no notice of. Built and loaded by moveit_config_check.py:
//
//     g++ -shared -fPIC ... parameters_read.cpp -o libparameters_read.so -ldl
//     PARAMETERS_READ=names.txt LD_PRELOAD=./libparameters_read.so move_group ...
//
// Each line has what was asked, `has`, `get`, `prefix` or `declare`, and the name.

#include <dlfcn.h>

#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/node_interfaces/node_parameters.hpp>

namespace {

void asked(const char* how, const std::string& name) {
  static std::mutex lock;
  static FILE* file = [] {
    const char* path = std::getenv("PARAMETERS_READ");
    return path ? std::fopen(path, "a") : nullptr;
  }();
  if (!file) return;
  std::lock_guard<std::mutex> guard(lock);
  std::fprintf(file, "%s %s\n", how, name.c_str());
  std::fflush(file);
}

template <typename F>
F next(const char* symbol) {
  return reinterpret_cast<F>(dlsym(RTLD_NEXT, symbol));
}

}  // namespace

#define NAME "RKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE"
#define NODE "_ZNK6rclcpp15node_interfaces14NodeParameters"

#define HAS NODE "13has_parameterE" NAME
bool has_parameter(const void* self, const std::string& name) asm(HAS);
bool has_parameter(const void* self, const std::string& name) {
  static auto real = next<bool (*)(const void*, const std::string&)>(HAS);
  asked("has", name);
  return real(self, name);
}

#define GET NODE "13get_parameterE" NAME
rclcpp::Parameter get_parameter(const void* self, const std::string& name) asm(GET);
rclcpp::Parameter get_parameter(const void* self, const std::string& name) {
  static auto real = next<rclcpp::Parameter (*)(const void*, const std::string&)>(GET);
  asked("get", name);
  return real(self, name);
}

#define TRY NODE "13get_parameterE" NAME "RNS_9ParameterE"
bool try_parameter(const void* self, const std::string& name, rclcpp::Parameter& into) asm(TRY);
bool try_parameter(const void* self, const std::string& name, rclcpp::Parameter& into) {
  static auto real = next<bool (*)(const void*, const std::string&, rclcpp::Parameter&)>(TRY);
  asked("get", name);
  return real(self, name, into);
}

#define PREFIX NODE "24get_parameters_by_prefixE" NAME "RSt3mapIS7_NS_9ParameterESt4lessIS7_ESaISt4pairIS8_SB_EEE"
using Found = std::map<std::string, rclcpp::Parameter>;
bool by_prefix(const void* self, const std::string& name, Found& into) asm(PREFIX);
bool by_prefix(const void* self, const std::string& name, Found& into) {
  static auto real = next<bool (*)(const void*, const std::string&, Found&)>(PREFIX);
  asked("prefix", name);
  return real(self, name, into);
}

#define LIST NODE "15list_parametersERKSt6vectorINSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEESaIS8_EEm"
rcl_interfaces::msg::ListParametersResult list(const void* self, const std::vector<std::string>& names, uint64_t depth) asm(LIST);
rcl_interfaces::msg::ListParametersResult list(const void* self, const std::vector<std::string>& names, uint64_t depth) {
  static auto real = next<rcl_interfaces::msg::ListParametersResult (*)(const void*, const std::vector<std::string>&, uint64_t)>(LIST);
  for (const auto& name : names) asked("list", name);
  return real(self, names, depth);
}
