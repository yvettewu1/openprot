# Licensed under the Apache-2.0 license
# SPDX-License-Identifier: Apache-2.0

"""Fetch the AST1080 PAC generated for the Caliptra subsystem address map."""

load("@bazel_tools//tools/build_defs/repo:git.bzl", "git_repository")

def _ast1080_cptra_ss_pac_impl(module_ctx):
    git_repository(
        name = "ast1080_cptra_ss_pac",
        remote = "https://github.com/AspeedTech-BMC/ast1080-pac.git",
        # cptra-ss: Update for caliptra subsystem.
        commit = "14ce26571acfeea8f37398dcc2920ba83b9364ae",
        build_file = "@@//third_party:ast1080_cptra_ss_pac.BUILD.bazel",
    )
    return module_ctx.extension_metadata(
        reproducible = True,
        root_module_direct_deps = ["ast1080_cptra_ss_pac"],
        root_module_direct_dev_deps = [],
    )

ast1080_cptra_ss_pac_ext = module_extension(
    implementation = _ast1080_cptra_ss_pac_impl,
)
