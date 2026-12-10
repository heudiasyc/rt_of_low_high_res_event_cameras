#pragma once
#include <opencv2/core/utility.hpp>
#include <stdexcept>
#include <string>

inline const std::string pipeline_keys =
    "{help h||Show usage}"
    "{queue|2|Number of frames per bounded queue}"
    "{headless|false|Disable visualization}";
