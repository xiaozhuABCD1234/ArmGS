#pragma once
#include "armgs/hand_eye.hpp"
#include <filesystem>
#include <istream>
#include <ostream>
#include <string>
#include <vector>
namespace armgs::hand_eye {
struct ViewMetadata {
    Pose base_from_ee;
    int width, height;
    double fx, fy, cx, cy, mm_per_unit;
};
ViewMetadata read_metadata(const std::filesystem::path &dir);

// Provenance recorded next to the matrix: where the views came from.
struct Source {
    std::string root;                  // capture root as passed on the command line
    std::vector<std::string> sessions; // batch directory names, empty for flat layouts
};

std::vector<Observation> dataset(const std::filesystem::path &dir);
// Same, and records the root and the batch directories that were actually read.
std::vector<Observation> dataset(const std::filesystem::path &dir, Source *source);
Pose parse_initial(const std::string &value);
double parse_number(const std::string &value);

// The armgs.handeye/1 document. created_utc and tool are written by this library
// and only reported back when reading an existing file.
struct CalibrationFile {
    Calibration calibration;
    Source source;
    std::string created_utc;
    std::string tool_name;
    std::string tool_version;
};

// Frame names recorded for a mount: wrist -> ee, fixed -> base. The child is
// always camera, so the pair spells out the transform the matrix encodes.
const char *parent_frame(Mount mount);
// Writes the versioned schema with frame names, units and provenance, so the
// matrix cannot be separated from the transform it describes.
void write_calibration(std::ostream &out, const Calibration &r, const Source &source);
// Strictly validates schema, frame names, units and the rigid transform.
CalibrationFile read_calibration(std::istream &in);
CalibrationFile load_calibration(const std::filesystem::path &path);
} // namespace armgs::hand_eye
