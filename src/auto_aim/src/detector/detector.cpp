#include "detector/detector.hpp"
#include "detector/neural_detector.hpp"

#include <filesystem>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace auto_aim {
    DetectorConfig load_detector_config(const std::string &path) {
        const auto yaml = YAML::LoadFile(path);
        DetectorConfig config;
        config.backend = yaml["backend"].as<std::string>();
        if (config.backend == "traditional") return config;
        auto model = yaml;
        auto model_directory = std::filesystem::absolute(path).parent_path();
        if (yaml["model_config"]) {
            const auto model_config = model_directory / yaml["model_config"].as<std::string>();
            model.reset(YAML::LoadFile(model_config.string()));
            model_directory = model_config.parent_path();
        }
        config.model_path = (model_directory / model["model_path"].as<std::string>())
                .lexically_normal().string();
        config.device = yaml["device"].as<std::string>(config.device);
        config.input_rgb = model["input_rgb"].as<bool>(true);
        config.input_scale = model["input_scale"].as<float>(1.0F / 255.0F);
        config.padding_value = model["padding_value"].as<int>(0);
        config.center_padding = model["center_padding"].as<bool>(false);
        if (const auto output = model["output"]) {
            const auto layout = output["layout"].as<std::string>("candidates_first");
            if (layout != "candidates_first" && layout != "channels_first")
                throw std::invalid_argument("Unknown output layout: " + layout);
            config.output.channels_first = layout == "channels_first";
            config.output.keypoint_offset = output["keypoint_offset"].as<int>(0);
            config.output.keypoint_order = output["keypoint_order"].as<std::array<int, 4> >(
                config.output.keypoint_order);
            config.output.class_offset = output["class_offset"].as<int>(config.output.class_offset);
            config.output.color_offset = output["color_offset"].as<int>(config.output.color_offset);
            config.output.score_offset = output["score_offset"].as<int>(config.output.score_offset);
            config.output.score_sigmoid = output["score_sigmoid"].as<bool>(config.output.score_sigmoid);
        }
        config.confidence_threshold = yaml["confidence_threshold"].as<float>(0.8F);
        config.nms_threshold = yaml["nms_threshold"].as<float>(0.3F);
        config.colors = model["colors"].as<std::vector<std::string> >(std::vector<std::string>{});
        for (const auto &item: model["classes"]) {
            ArmorClass entry;
            entry.label = item["label"].as<std::string>();
            const auto type = item["type"].as<std::string>("unknown");
            if (type == "small") entry.type = ArmorType::small;
            else if (type == "big") entry.type = ArmorType::big;
            else if (type != "unknown") throw std::invalid_argument("Unknown armor type: " + type);
            entry.enabled = item["enabled"].as<bool>(true);
            entry.color = item["color"].as<std::string>("unknown");
            config.classes.push_back(std::move(entry));
        }
        return config;
    }

    std::unique_ptr<Detector> make_detector(const DetectorConfig &config) {
        if (config.backend == "neural") return std::make_unique<NeuralDetector>(config);
        if (config.backend == "traditional")
            throw std::runtime_error("Traditional detector is reserved and not implemented");
        throw std::invalid_argument("Unknown detector backend: " + config.backend);
    }
}
