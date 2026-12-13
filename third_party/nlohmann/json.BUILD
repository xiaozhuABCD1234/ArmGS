load("@rules_cc//cc:defs.bzl", "cc_library")

# Header-only JSON for the versioned calibration file. The BCR module still
# relies on removed native cc rules, so the headers are fetched with a pinned
# http_archive and wrapped by this BUILD file.
cc_library(
    name = "json",
    hdrs = glob(["include/**/*.hpp"]),
    strip_include_prefix = "include",
    visibility = ["//visibility:public"],
)

exports_files(["LICENSE.MIT"])
