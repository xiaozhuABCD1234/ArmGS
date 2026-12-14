load("@rules_cc//cc:defs.bzl", "cc_library", "cc_import")

package(default_visibility = ["//visibility:public"])

cc_import(
    name = "mujoco_shared",
    shared_library = "mujoco-4.1.0/lib/libmujoco.so.4.1.0",
)

cc_library(
    name = "mujoco",
    hdrs = glob(["mujoco-4.1.0/include/mujoco/*.h"]),
    includes = ["mujoco-4.1.0/include"],
    deps = [":mujoco_shared"],
    linkopts = ["-ldl", "-lpthread", "-lm"],
)
