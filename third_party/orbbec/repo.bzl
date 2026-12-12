"""Fetch a pinned Orbbec runtime, or use a local SDK prefix."""
def _sdk(ctx):
    arch = ctx.attr.arch
    prefix = ctx.getenv("ARMGS_ORBBEC_" + arch.upper())
    if not prefix:
        ctx.download(
            "https://github.com/orbbec/OrbbecSDK_v2/releases/download/v2.10.6/OrbbecSDK_v2.10.6_" + arch + ".deb",
            output = "sdk.deb",
            sha256 = ctx.attr.sha256,
        )
        result = ctx.execute(["dpkg-deb", "-x", "sdk.deb", "unpack"])
        if result.return_code:
            fail(result.stderr)
        prefix = "unpack/opt/OrbbecSDK_v2.10.6"
    for folder in ["include", "lib", "shared", "tools/licenses/OpenOrbbecSDK"]:
        path = ctx.path(prefix + "/" + folder)
        if path.exists:
            ctx.symlink(path, folder)
    ctx.symlink(ctx.attr.build_file, "BUILD.bazel")

orbbec = repository_rule(
    implementation = _sdk,
    attrs = {"arch": attr.string(), "sha256": attr.string(), "build_file": attr.label()},
)
