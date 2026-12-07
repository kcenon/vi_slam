#include "ui/framework_panel.hpp"
#include <sstream>
#include <fstream>
#include <algorithm>
#include <cmath>
#include "imgui.h"

namespace vi_slam {
namespace ui {

FrameworkPanel::FrameworkPanel()
    : selectedFrameworkIndex_(0),
      configChanged_(false),
      statusMessageTime_(0.0f) {
    // Initialize with the 4 supported VI-SLAM frameworks
    Framework vinsMono;
    vinsMono.id = "vins_mono";
    vinsMono.displayName = "VINS-Mono";
    vinsMono.description = "Monocular visual-inertial SLAM with sliding window optimization";
    vinsMono.parameters = {
        {"Max Features", "maxCnt", Parameter::INT, "150", "150", {},
         "Maximum tracked features per frame", 50.0f, 500.0f},
        {"Min Feature Distance", "minDist", Parameter::INT, "30", "30", {},
         "Minimum pixel distance between features", 10.0f, 100.0f},
        {"Config Path", "configPath", Parameter::STRING, "config/vins_mono.yaml",
         "config/vins_mono.yaml", {}, "Path to VINS-Mono YAML config", 0.0f, 0.0f}
    };
    addFramework(vinsMono);

    Framework openvins;
    openvins.id = "openvins";
    openvins.displayName = "OpenVINS";
    openvins.description = "MSCKF-based visual-inertial odometry framework";
    openvins.parameters = {
        {"Num Features", "numFeatures", Parameter::INT, "200", "200", {},
         "Number of features to track", 50.0f, 1000.0f},
        {"Use KLT", "useKLT", Parameter::BOOL, "true", "true", {},
         "Use KLT optical flow tracker", 0.0f, 0.0f},
        {"Config Path", "configPath", Parameter::STRING, "config/openvins.yaml",
         "config/openvins.yaml", {}, "Path to OpenVINS YAML config", 0.0f, 0.0f}
    };
    addFramework(openvins);

    Framework orbslam3;
    orbslam3.id = "orbslam3";
    orbslam3.displayName = "ORB-SLAM3";
    orbslam3.description = "Feature-based monocular/stereo/inertial SLAM";
    orbslam3.parameters = {
        {"Features Per Image", "nFeatures", Parameter::INT, "1000", "1000", {},
         "Number of ORB features to extract per image", 100.0f, 5000.0f},
        {"Scale Factor", "scaleFactor", Parameter::FLOAT, "1.2", "1.2", {},
         "Scale factor between pyramid levels", 1.1f, 2.0f},
        {"Pyramid Levels", "nLevels", Parameter::INT, "8", "8", {},
         "Number of pyramid levels", 1.0f, 12.0f},
        {"Config Path", "configPath", Parameter::STRING, "config/orbslam3.yaml",
         "config/orbslam3.yaml", {}, "Path to ORB-SLAM3 YAML config", 0.0f, 0.0f}
    };
    addFramework(orbslam3);

    Framework basalt;
    basalt.id = "basalt";
    basalt.displayName = "Basalt";
    basalt.description = "Optical flow based visual-inertial odometry";
    basalt.parameters = {
        {"Max Flow Points", "maxFlowPoints", Parameter::INT, "300", "300", {},
         "Maximum optical flow keypoints", 50.0f, 1000.0f},
        {"Pyramid Levels", "pyramidLevels", Parameter::INT, "3", "3", {},
         "Optical flow pyramid levels", 1.0f, 6.0f},
        {"Config Path", "configPath", Parameter::STRING, "config/basalt.yaml",
         "config/basalt.yaml", {}, "Path to Basalt YAML config", 0.0f, 0.0f}
    };
    addFramework(basalt);
}

void FrameworkPanel::render() {
    ImGui::Begin("SLAM Framework Selection");

    if (frameworks_.empty()) {
        ImGui::TextDisabled("No frameworks available");
        ImGui::End();
        return;
    }

    // Framework selection dropdown
    ImGui::Text("Select Framework:");
    ImGui::Separator();

    const char* currentFramework = frameworks_[selectedFrameworkIndex_].displayName.c_str();
    if (ImGui::BeginCombo("##framework", currentFramework)) {
        for (size_t i = 0; i < frameworks_.size(); i++) {
            bool isSelected = (selectedFrameworkIndex_ == static_cast<int>(i));
            if (ImGui::Selectable(frameworks_[i].displayName.c_str(), isSelected)) {
                if (selectedFrameworkIndex_ != static_cast<int>(i)) {
                    selectedFrameworkIndex_ = static_cast<int>(i);
                    configChanged_ = true;
                    if (frameworkChangeCallback_) {
                        frameworkChangeCallback_(frameworks_[i].id);
                    }
                    showStatusMessage("Framework changed to " + frameworks_[i].displayName);
                }
            }
            if (isSelected) {
                ImGui::SetItemDefaultFocus();
            }
        }
        ImGui::EndCombo();
    }

    // Framework description
    ImGui::TextWrapped("%s", frameworks_[selectedFrameworkIndex_].description.c_str());
    ImGui::Separator();

    // Parameters section
    ImGui::Text("Configuration Parameters:");
    ImGui::Separator();

    // Render parameter widgets
    auto& params = frameworks_[selectedFrameworkIndex_].parameters;
    for (auto& param : params) {
        if (renderParameterWidget(param)) {
            configChanged_ = true;
        }
    }

    ImGui::Separator();

    // Action buttons
    ImGui::BeginDisabled(!configChanged_);
    if (ImGui::Button("Apply")) {
        applyConfiguration();
    }
    ImGui::EndDisabled();

    ImGui::SameLine();
    if (ImGui::Button("Reset to Defaults")) {
        resetConfiguration();
    }

    // Status message
    if (statusMessageTime_ > 0.0f) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "%s", statusMessage_.c_str());
    }

    ImGui::Separator();

    // Configuration persistence
    ImGui::Text("Configuration File:");
    if (ImGui::Button("Load Configuration")) {
        if (loadConfiguration("slam_config.json")) {
            showStatusMessage("Configuration loaded");
        } else {
            showStatusMessage("Failed to load configuration");
        }
    }
    ImGui::SameLine();
    if (ImGui::Button("Save Configuration")) {
        if (saveConfiguration("slam_config.json")) {
            showStatusMessage("Configuration saved");
        } else {
            showStatusMessage("Failed to save configuration");
        }
    }

    ImGui::End();
}

void FrameworkPanel::update() {
    // Update status message timer
    if (statusMessageTime_ > 0.0f) {
        statusMessageTime_ -= ImGui::GetIO().DeltaTime;
        if (statusMessageTime_ < 0.0f) {
            statusMessageTime_ = 0.0f;
        }
    }
}

void FrameworkPanel::addFramework(const Framework& framework) {
    frameworks_.push_back(framework);
}

void FrameworkPanel::setSelectedFramework(const std::string& frameworkId) {
    for (size_t i = 0; i < frameworks_.size(); i++) {
        if (frameworks_[i].id == frameworkId) {
            selectedFrameworkIndex_ = static_cast<int>(i);
            configChanged_ = false;
            break;
        }
    }
}

std::string FrameworkPanel::getSelectedFramework() const {
    if (selectedFrameworkIndex_ >= 0 &&
        selectedFrameworkIndex_ < static_cast<int>(frameworks_.size())) {
        return frameworks_[selectedFrameworkIndex_].id;
    }
    return "";
}

void FrameworkPanel::setFrameworkChangeCallback(FrameworkChangeCallback callback) {
    frameworkChangeCallback_ = callback;
}

void FrameworkPanel::setConfigApplyCallback(ConfigApplyCallback callback) {
    configApplyCallback_ = callback;
}

bool FrameworkPanel::renderParameterWidget(Parameter& param) {
    bool changed = false;
    ImGui::PushID(param.key.c_str());

    // Parameter label
    ImGui::Text("%s:", param.name.c_str());
    if (!param.description.empty() && ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", param.description.c_str());
    }
    ImGui::SameLine(200);

    // Render appropriate widget based on type
    switch (param.type) {
        case Parameter::INT: {
            int value = std::stoi(param.currentValue);
            if (ImGui::SliderInt("##value", &value,
                static_cast<int>(param.minValue),
                static_cast<int>(param.maxValue))) {
                param.currentValue = std::to_string(value);
                changed = true;
            }
            break;
        }
        case Parameter::FLOAT: {
            float value = std::stof(param.currentValue);
            if (ImGui::SliderFloat("##value", &value, param.minValue, param.maxValue, "%.2f")) {
                param.currentValue = std::to_string(value);
                changed = true;
            }
            break;
        }
        case Parameter::BOOL: {
            bool value = (param.currentValue == "true");
            if (ImGui::Checkbox("##value", &value)) {
                param.currentValue = value ? "true" : "false";
                changed = true;
            }
            break;
        }
        case Parameter::STRING: {
            char buffer[256];
            strncpy(buffer, param.currentValue.c_str(), sizeof(buffer) - 1);
            buffer[sizeof(buffer) - 1] = '\0';
            if (ImGui::InputText("##value", buffer, sizeof(buffer))) {
                param.currentValue = buffer;
                changed = true;
            }
            break;
        }
        case Parameter::ENUM: {
            const char* currentOption = param.currentValue.c_str();
            if (ImGui::BeginCombo("##value", currentOption)) {
                for (const auto& option : param.enumOptions) {
                    bool isSelected = (param.currentValue == option);
                    if (ImGui::Selectable(option.c_str(), isSelected)) {
                        param.currentValue = option;
                        changed = true;
                    }
                    if (isSelected) {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }
            break;
        }
    }

    ImGui::PopID();
    return changed;
}

void FrameworkPanel::applyConfiguration() {
    if (!configChanged_) {
        return;
    }

    // Validate all parameters
    auto& params = frameworks_[selectedFrameworkIndex_].parameters;
    for (const auto& param : params) {
        if (!validateParameter(param)) {
            showStatusMessage("Invalid parameter: " + param.name);
            return;
        }
    }

    // Get current configuration
    auto config = getCurrentConfiguration();

    // Apply configuration through callback
    if (configApplyCallback_) {
        configApplyCallback_(frameworks_[selectedFrameworkIndex_].id, config);
    }

    configChanged_ = false;
    showStatusMessage("Configuration applied successfully");
}

void FrameworkPanel::resetConfiguration() {
    auto& params = frameworks_[selectedFrameworkIndex_].parameters;
    for (auto& param : params) {
        param.currentValue = param.defaultValue;
    }
    configChanged_ = true;
    showStatusMessage("Configuration reset to defaults");
}

std::map<std::string, std::string> FrameworkPanel::getCurrentConfiguration() const {
    std::map<std::string, std::string> config;
    const auto& params = frameworks_[selectedFrameworkIndex_].parameters;
    for (const auto& param : params) {
        config[param.key] = param.currentValue;
    }
    return config;
}

bool FrameworkPanel::validateParameter(const Parameter& param) const {
    try {
        switch (param.type) {
            case Parameter::INT: {
                int value = std::stoi(param.currentValue);
                return value >= param.minValue && value <= param.maxValue;
            }
            case Parameter::FLOAT: {
                float value = std::stof(param.currentValue);
                return value >= param.minValue && value <= param.maxValue;
            }
            case Parameter::BOOL:
                return param.currentValue == "true" || param.currentValue == "false";
            case Parameter::STRING:
                return !param.currentValue.empty();
            case Parameter::ENUM:
                return std::find(param.enumOptions.begin(), param.enumOptions.end(),
                                param.currentValue) != param.enumOptions.end();
        }
    } catch (...) {
        return false;
    }
    return true;
}

void FrameworkPanel::showStatusMessage(const std::string& message, float duration) {
    statusMessage_ = message;
    statusMessageTime_ = duration;
}

bool FrameworkPanel::loadConfiguration(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    auto extractQuoted = [](const std::string& line, size_t startPos,
                            std::string& out, size_t& nextPos) -> bool {
        size_t firstQuote = line.find('"', startPos);
        if (firstQuote == std::string::npos) return false;
        size_t secondQuote = line.find('"', firstQuote + 1);
        if (secondQuote == std::string::npos) return false;
        out = line.substr(firstQuote + 1, secondQuote - firstQuote - 1);
        nextPos = secondQuote + 1;
        return true;
    };

    std::string line;
    std::string loadedFrameworkId;
    std::map<std::string, std::string> loadedParams;
    bool inParameters = false;

    while (std::getline(file, line)) {
        if (line.find("\"parameters\"") != std::string::npos) {
            inParameters = true;
            continue;
        }
        if (inParameters && line.find('}') != std::string::npos) {
            inParameters = false;
            continue;
        }

        std::string key;
        std::string value;
        size_t pos = 0;
        if (!extractQuoted(line, 0, key, pos)) {
            continue;
        }
        size_t colonPos = line.find(':', pos);
        if (colonPos == std::string::npos) {
            continue;
        }
        if (!extractQuoted(line, colonPos + 1, value, pos)) {
            continue;
        }

        if (!inParameters && key == "framework") {
            loadedFrameworkId = value;
        } else if (inParameters) {
            loadedParams[key] = value;
        }
    }

    file.close();

    if (!loadedFrameworkId.empty()) {
        for (size_t i = 0; i < frameworks_.size(); ++i) {
            if (frameworks_[i].id == loadedFrameworkId) {
                selectedFrameworkIndex_ = static_cast<int>(i);
                break;
            }
        }
    }

    auto& params = frameworks_[selectedFrameworkIndex_].parameters;
    for (auto& param : params) {
        auto it = loadedParams.find(param.key);
        if (it != loadedParams.end()) {
            param.currentValue = it->second;
            configChanged_ = true;
        }
    }

    return true;
}

bool FrameworkPanel::saveConfiguration(const std::string& filepath) {
    // Placeholder implementation
    // In a real system, this would write a JSON configuration file
    std::ofstream file(filepath);
    if (!file.is_open()) {
        return false;
    }

    // Simple implementation - would use a JSON library in production
    auto config = getCurrentConfiguration();
    file << "{\n";
    file << "  \"framework\": \"" << frameworks_[selectedFrameworkIndex_].id << "\",\n";
    file << "  \"parameters\": {\n";

    bool first = true;
    for (const auto& [key, value] : config) {
        if (!first) file << ",\n";
        file << "    \"" << key << "\": \"" << value << "\"";
        first = false;
    }

    file << "\n  }\n";
    file << "}\n";

    file.close();
    return true;
}

}  // namespace ui
}  // namespace vi_slam
