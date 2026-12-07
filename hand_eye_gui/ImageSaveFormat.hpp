#pragma once

#include <optional>
#include <string_view>

namespace collection {

enum class ImageSaveFormat { Jpg, Png };

inline const char* imageFileExtension(ImageSaveFormat format) {
    return format == ImageSaveFormat::Png ? "png" : "jpg";
}

inline std::optional<ImageSaveFormat> parseImageSaveFormat(std::string_view value) {
    if (value == "jpg") return ImageSaveFormat::Jpg;
    if (value == "png") return ImageSaveFormat::Png;
    return std::nullopt;
}

} // namespace collection
