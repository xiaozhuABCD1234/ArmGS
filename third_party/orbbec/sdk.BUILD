load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_cc//cc:defs.bzl", "cc_import", "cc_library")

package(default_visibility = ["//visibility:public"])

cc_import(name = "runtime", shared_library = "lib/libOrbbecSDK.so.2")
cc_library(
    name = "sdk",
    hdrs = glob(["include/libobsensor/**"]),
    includes = ["include"],
    deps = [":runtime"],
)

filegroup(
    name = "files",
    srcs = glob([
        "lib/libOrbbecSDK.so.2",
        "lib/OrbbecSDKConfig.xml",
        "lib/extensions/**",
        "shared/99-obsensor-libusb.rules",
        "tools/licenses/OpenOrbbecSDK/**",
    ]),
)

pkg_tar(
    name = "runtime_tar",
    srcs = [":files"],
    strip_prefix = "/",
    remap_paths = {"external/" + repo_name() + "/": ""},
)
