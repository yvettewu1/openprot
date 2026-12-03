# Licensed under the Apache-2.0 license
# SPDX-License-Identifier: Apache-2.0

"""External MCTP images share startup, linker, kernel config and test entry."""

load("@pigweed//pw_kernel/tooling:system_image.bzl", "system_image")
load("@pigweed//pw_kernel/tooling:target_codegen.bzl", "target_codegen")
load("@pigweed//pw_kernel/tooling:target_linker_script.bzl", "target_linker_script")
load("@rules_rust//rust:defs.bzl", "rust_binary")
load("//target/veer/ast1040:defs.bzl", "TARGET_COMPATIBLE_WITH")

def mctp_image(name, role, io):
    if role not in ["controller", "target"] or io not in ["dma", "pio"]:
        fail("MCTP image requires controller/target and dma/pio")

    system_image(
        name = name,
        kernel = ":target",
        platform = "//target/veer/ast1040",
        userspace = False,
        tags = ["hardware", "kernel", "manual"],
    )

    target_codegen(
        name = "codegen",
        arch = "@pigweed//pw_kernel/arch/riscv:arch_riscv",
        system_config = Label("//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp:system_config"),
        target_compatible_with = TARGET_COMPATIBLE_WITH,
    )

    target_linker_script(
        name = "linker_script",
        system_config = Label("//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp:system_config"),
        template = "//target/veer/ast1040:runtime.ld.jinja",
        target_compatible_with = TARGET_COMPATIBLE_WITH,
    )

    rust_binary(
        name = "target",
        srcs = [Label("//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp:target.rs")],
        crate_root = Label("//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp:target.rs"),
        crate_features = [role, io],
        edition = "2024",
        tags = ["hardware", "kernel", "manual"],
        target_compatible_with = TARGET_COMPATIBLE_WITH,
        deps = [
            ":codegen",
            ":linker_script",
            "//target/veer/ast1040:console",
            "//target/veer/ast1040:critical_section",
            "//target/veer/ast1040:entry",
            "//target/veer/ast1040/peripherals:i3c_hci",
            "//target/veer/ast1040/tests/i3c_hci/kernel/external/mctp",
            "@pigweed//pw_kernel/target:target_common",
        ],
    )
