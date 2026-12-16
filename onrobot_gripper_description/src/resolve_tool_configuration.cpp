#include "onrobot_gripper_description/tool_configuration.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#ifdef __linux__
#include <sys/auxv.h>
#endif

namespace {
namespace fs = std::filesystem;

fs::path installedConfigDir() {
  const fs::path resource = "share/onrobot_gripper_description/config";
  const auto real_bin = fs::canonical("/proc/self/exe").parent_path();
#ifdef __linux__
  // With colcon --symlink-install the executable lives in the build tree.
  // AT_EXECFN retains the path after PATH lookup but before following the
  // symlink. Keep ordinary installs anchored to the real bin directory.
  const auto *invoked = reinterpret_cast<const char *>(getauxval(AT_EXECFN));
  if (real_bin.filename() != "bin" && invoked && *invoked) {
    // Normalize directory components (including "./"), not the executable link.
    const auto bin = fs::canonical(fs::absolute(invoked).parent_path());
    if (bin.filename() == "bin") return bin.parent_path() / resource;
  }
#endif
  return real_bin.parent_path() / resource;
}
}  // namespace

int main(int argc, char **argv) {
  try {
    std::map<std::string, std::string> options;
    for (int i = 1; i < argc; ++i) {
      const std::string key = argv[i];
      if (key == "--help" || key == "-h") {
        std::cout << "Offline OnRobot tool configuration (no device I/O).\n"
          "Usage: resolve_tool_configuration [--config-dir DIR] [--model MODEL]\n"
          "  [--mounting inward|outward]\n"
          "  [--fingertip standard_silicone|standard_aluminum|standard_rubber|x_rubber]\n"
          "  [--extension none|50mm|100mm (RG only)]\n"
          "  OR --file CUSTOM.yaml [--model MODEL (equality assertion)]\n"
          "  OR --resolved-file SNAPSHOT.yaml (revalidate identity and consumer data)\n"
          "  [--operation resolve|validate|explain|export-custom|compare|list]\n"
          "  [--require settings|task_control|internal_span_mapping|custom_geometry|collision_planning|custom_dynamics]\n"
          "  [--readback settings.yaml (compare only)]\n"
          "Output is YAML on stdout; redirect it to save a manifest/custom file.\n"
          "A file owns all mechanical settings; selectors cannot override it.\n"
          "Default model is 2fg7; default assembly preserves the stock profile.\n"
          "Custom files support settings-only, mapped, box or self-contained STL fingers.\n"
          "Validation is offline data validation, not physical qualification.\n";
        return 0;
      }
      if (key != "--config-dir" && key != "--model" && key != "--mounting" &&
          key != "--fingertip" && key != "--file" && key != "--operation" &&
          key != "--require" && key != "--readback" && key != "--resolved-file" && key != "--extension")
        throw std::runtime_error("unknown argument " + key);
      if (i + 1 == argc || !options.emplace(key, argv[i + 1]).second)
        throw std::runtime_error("missing or repeated argument " + key);
      ++i;
    }
    const auto config_dir = options.count("--config-dir") ? options.at("--config-dir") :
      installedConfigDir().string();
    const auto op = options.count("--operation") ? options.at("--operation") : "resolve";
    if (op != "resolve" && op != "validate" && op != "explain" && op != "export-custom" &&
        op != "compare" && op != "list") throw std::runtime_error("unknown operation " + op);
    if (op == "list") {
      if (options.size() > (options.count("--config-dir") ? 2U : 1U))
        throw std::runtime_error("list accepts only --config-dir");
      std::cout << "presets:\n";
      std::map<std::string, bool> names;
      for (const auto &entry : fs::directory_iterator(fs::path(config_dir) / "tool_configurations"))
        if (entry.path().extension() == ".yaml") names.emplace(entry.path().stem().string(), true);
      for (const auto &entry : names) std::cout << "  - " << entry.first << "\n";
      return 0;
    }
    if (options.count("--file") && (options.count("--mounting") || options.count("--fingertip") || options.count("--extension")))
      throw std::runtime_error("--file cannot be combined with mechanical selectors");
    using onrobot_gripper_description::ToolConfiguration;
    if (options.count("--resolved-file") && (options.count("--file") || options.count("--model") ||
        options.count("--mounting") || options.count("--fingertip") || options.count("--extension")))
      throw std::runtime_error("--resolved-file cannot be combined with configuration selectors");
    auto result = options.count("--resolved-file") ? ToolConfiguration::loadResolved(options.at("--resolved-file")) :
      options.count("--file") ? ToolConfiguration::load(options.at("--file"),
        options.count("--model") ? options.at("--model") : "") :
      ToolConfiguration::standard(config_dir, options.count("--model") ? options.at("--model") : "2fg7",
        options.count("--mounting") ? options.at("--mounting") : "",
        options.count("--fingertip") ? options.at("--fingertip") : "",
        options.count("--extension") ? options.at("--extension") : "");
    if (options.count("--require")) result.require(options.at("--require"));
    if (op == "compare") {
      if (!options.count("--readback")) throw std::runtime_error("compare requires --readback");
      std::ifstream in(options.at("--readback"));
      if (!in) throw std::runtime_error("cannot read settings readback file");
      std::ostringstream data; data << in.rdbuf();
      std::cout << result.compareSettings(data.str());
    } else {
      if (options.count("--readback")) throw std::runtime_error("--readback requires compare");
      std::cout << (op == "export-custom" ? result.customYaml() : result.resolvedYaml());
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "configuration rejected: " << e.what() << '\n';
    return 1;
  }
}
