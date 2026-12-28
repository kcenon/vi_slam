#pragma once

#include <filesystem>
#include <fstream>
#include <iterator>
#include <opencv2/core.hpp>
#include <stdexcept>

namespace vi_slam::offline {

// Android and EuRoC write plain YAML. OpenCV also expects a format directive.
inline cv::FileStorage readYaml(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Cannot open " + path.string());
    }
    std::string text(std::istreambuf_iterator<char>{in}, {});
    if (text.rfind("%YAML", 0) != 0) {
        text.insert(0, text.rfind("---", 0) == 0 ? "%YAML:1.0\n" : "%YAML:1.0\n---\n");
    }
    const auto mode = cv::FileStorage::READ | cv::FileStorage::MEMORY | cv::FileStorage::FORMAT_YAML;
    cv::FileStorage yaml(text, mode);
    if (!yaml.isOpened() || !yaml.root().isMap()) {
        throw std::runtime_error("Invalid YAML in " + path.string());
    }
    return yaml;
}

}  // namespace vi_slam::offline
